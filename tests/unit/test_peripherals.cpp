// SPDX-License-Identifier: MIT
// On-chip peripherals: ASC0, the CAPCOM timers, the GPT2 timers and the A/D converter.
#include "doctest.h"
#include "helpers.hpp"

#include "sim/debug.hpp"
#include "sim/peripherals.hpp"

#include <memory>

using namespace oc166::sim;

namespace {

std::unique_ptr<Machine> load(const std::string& body) {
    std::string src = "$MOD167\n$SEGMENTED\n$INCLUDE(REG167.INC)\nCODE0 SECTION CODE AT 0\nDISWDT\nEINIT\n" + body +
                      "\nDONE: JMPR cc_UC, DONE\nCODE0 ENDS\n END\n";
    auto r = test::run(src);
    if (!r.ok())
        for (const auto& d : r.diagnostics) MESSAGE(oc166::format_diagnostic(d));
    REQUIRE(r.ok());
    auto img = oc166::flat_image(r, 0);
    img.bytes.resize(0x10000, 0xFF);
    Board b = simple_board(img.bytes);
    add_c167_peripherals(b);
    return std::make_unique<Machine>(std::move(b));
}

// 10416 baud at 25 MHz: S0BG = 74, 8N1.
const char* kAscInit = "MOV S0BG, #74\nMOV S0CON, #8011H\n";

}  // namespace

TEST_CASE("ASC0: transmit timing and output") {
    auto m = load(std::string(kAscInit) +
                  "MOV S0TBUF, #'O'\n"
                  "W1: EXTR #1\nJNB S0TBIR, W1\nEXTR #1\nBCLR S0TBIR\n"  // S0TBIC is an ESFR
                  "MOV S0TBUF, #'K'\n"
                  "W2: JNB S0TIR, W2\nBCLR S0TIR\n"
                  "W3: JNB S0TIR, W3\n");
    auto* asc = m->find_device<Asc0>();
    REQUIRE(asc);
    // Run until both frames are out: two frames of 10 bits at 32 * 75
    // cycles each, sent back to back.
    std::vector<std::uint8_t> out;
    while (out.size() < 2 && m->cycles() < 100000) {
        m->step();
        for (auto b : asc->take_output()) out.push_back(b);
    }
    CHECK(out == std::vector<std::uint8_t>{'O', 'K'});
    CHECK(asc->frame_cycles(*m) == 10 * 32 * 75);
    CHECK(m->cycles() >= 2 * 24000);
    CHECK(m->cycles() < 2 * 24000 + 100);
}

TEST_CASE("ASC0: receive, overrun and framing error") {
    auto m = load(std::string(kAscInit) + "MOV S0CON, #80D1H\n"  // FEN and OEN too
                  "L: JMPR cc_UC, L\n");
    auto* asc = m->find_device<Asc0>();
    m->run(10);
    asc->receive(*m, 0x81);
    m->run(10000);  // 24000 cycles: one frame
    CHECK(m->sfr_get(0xFEB2) == 0x81);
    CHECK((m->sfr_get(0xFF6E) & 0x80) != 0);  // S0RIR
    asc->receive(*m, 0x55);  // RIR still set: overrun
    m->run(10000);
    CHECK(m->sfr_get(0xFEB2) == 0x81);
    CHECK((m->sfr_get(0xFFB0) & 0x0400) != 0);  // OE
    CHECK((m->sfr_get(0xFF70) & 0x80) != 0);    // S0EIR
    m->sfr_set(0xFF6E, 0);
    asc->receive(*m, 0x00, true);  // a break: framing error
    m->run(10000);
    CHECK((m->sfr_get(0xFFB0) & 0x0200) != 0);  // FE
}

TEST_CASE("ASC0: loopback and K-line echo") {
    auto m = load(std::string(kAscInit) + "MOV S0CON, #0C011H\n"  // LB
                  "MOV S0TBUF, #5AH\nW: JNB S0RIR, W\nMOV R4, S0RBUF\n");
    m->run(20000);
    CHECK(m->gpr(4) == 0x5A);
}

TEST_CASE("ASC0: host input is replayed by reverse execution") {
    auto m = load(std::string(kAscInit) +
                  "MOV R4, #0\n"
                  "L: JNB S0RIR, L\nBCLR S0RIR\nMOV R5, S0RBUF\nADD R4, R5\nJMPR cc_UC, L\n");
    auto* asc = m->find_device<Asc0>();
    Debugger d(*m);
    d.set_checkpoint_interval(500);
    d.cont(1000);
    asc->receive(*m, 1);
    d.cont(20000);
    const std::uint64_t after_first = m->instructions();
    REQUIRE(m->gpr(4) == 1);
    asc->receive(*m, 2);
    d.cont(20000);
    asc->receive(*m, 4);
    d.cont(20000);
    CHECK(m->gpr(4) == 7);
    const std::uint64_t end = m->instructions();
    d.goto_instruction(after_first);  // before the second byte arrived
    CHECK(m->gpr(4) == 1);
    d.goto_instruction(500);  // before the first
    CHECK(m->gpr(4) == 0);
    d.goto_instruction(end);
    CHECK(m->gpr(4) == 7);
    CHECK(asc->take_output().empty());
}

TEST_CASE("GPT2: T6 counts down and reloads from CAPREL") {
    // T6 at fCPU / 2^(3 + 2) = fCPU / 32, counting down, T6SR: reloads 499
    // from CAPREL on every underflow, one period = 500 * 32 cycles (the OS
    // clock of the Bosch boot ROMs). The loop counts T6IR in R4.
    auto m = load("MOV CAPREL, #499\nMOV T6, #100\nMOV T6CON, #80C3H\n"
                  "L: JNB T6IR, L\nBCLR T6IR\nADD R4, #1\nJMPR cc_UC, L\n");
    auto* g = m->find_device<Gpt2>();
    REQUIRE(g);
    m->run(4);
    const std::uint64_t c1 = m->cycles();
    const std::uint16_t v1 = g->value(*m, 1);
    CHECK(v1 <= 100);
    m->run(200);
    const std::uint64_t c2 = m->cycles();
    const std::uint16_t v2 = g->value(*m, 1);
    const auto ticks = static_cast<std::int64_t>((c2 - c1) / 32);
    CHECK(static_cast<std::int64_t>(v1) - static_cast<std::int64_t>(v2) >= ticks - 1);
    CHECK(static_cast<std::int64_t>(v1) - static_cast<std::int64_t>(v2) <= ticks + 1);
    // About 101 ticks to the first underflow, then one every 500 ticks.
    while (m->cycles() < c1 + 101 * 32 + 10 * 500 * 32 + 1000) m->run(100);
    CHECK(m->gpr(4) >= 10);
    CHECK(m->gpr(4) <= 11);
    CHECK(g->value(*m, 1) <= 499);
}

TEST_CASE("GPT2: T5 counts up and overflows to 0000H; T6 stops and holds") {
    // T5 at fCPU / 4 from 0FFF0H: overflow after 16 * 4 cycles, no reload.
    auto m = load("MOV T5, #0FFF0H\nMOV T5CON, #0040H\nMOV T6, #1234H\nMOV T6CON, #0040H\n"
                  "W: JNB T5IR, W\nBCLR T6R\nMOV R5, T6\nL: JMPR cc_UC, L\n");
    auto* g = m->find_device<Gpt2>();
    m->run(200);
    CHECK((m->sfr_get(0xFF66) & 0x80) != 0);  // T5IR
    CHECK(g->value(*m, 0) < 0x1000);           // wrapped, counting on from 0000H
    const std::uint16_t held = g->value(*m, 1);
    CHECK(held > 0x1234);
    CHECK(m->gpr(5) == held);
    m->run(100);
    CHECK(g->value(*m, 1) == held);            // stopped
    CHECK((m->sfr_get(0xFF68) & 0x80) == 0);   // no T6IR
}

TEST_CASE("GPT2: the debugger sees and sets T6 as the CPU does") {
    // sfr_peek gives the running count an instruction reads; sfr_poke of
    // T6CON stops the timer and of T6 sets a count that is held.
    auto m = load("MOV T6, #1000H\nMOV T6CON, #0040H\nL: JMPR cc_UC, L\n");
    auto* g = m->find_device<Gpt2>();
    REQUIRE(g);
    m->run(100);
    const std::uint16_t t = m->sfr_peek(0xFE48);
    CHECK(t > 0x1000);
    CHECK(t == g->value(*m, 1));
    m->sfr_poke(0xFF48, 0x0000);  // T6CON: T6R = 0
    const std::uint16_t held = m->sfr_peek(0xFE48);
    m->run(100);
    CHECK(m->sfr_peek(0xFE48) == held);
    m->sfr_poke(0xFE48, 0x1234);
    CHECK(m->sfr_peek(0xFE48) == 0x1234);
    CHECK(g->value(*m, 1) == 0x1234);
    m->sfr_poke(0xFF48, 0x0040);  // running again, from 1234H
    m->run(100);
    CHECK(m->sfr_peek(0xFE48) > 0x1234);
}

TEST_CASE("CAPCOM timers: T1 counts and overflows with reload") {
    // T1 at fCPU / 2^(4 + 3) = fCPU / 128, reload 0FF00H: overflows every
    // 256 * 128 cycles.
    auto m = load("MOV T1REL, #0FF00H\nMOV T1, #0FF00H\nOR T01CON, #4400H\nL: JMPR cc_UC, L\n");
    m->run(5);
    const std::uint64_t start = m->cycles();
    m->run(4000);  // 16000 cycles
    const std::uint16_t t1 = m->sfr_get(0xFE52);
    (void)t1;
    auto* tm = m->find_device<Capcom>();
    CHECK(tm->value(*m, 1) == 0xFF00 + (m->cycles() - start) / 128);
    CHECK((m->sfr_get(0xFF9E) & 0x80) == 0);
    m->run(5000);  // past 32768 cycles
    CHECK((m->sfr_get(0xFF9E) & 0x80) != 0);  // T1IR
    CHECK(tm->value(*m, 1) >= 0xFF00);
}

TEST_CASE("ADC: single conversion and scan") {
    auto m = load(
        "MOV ADCON, #0081H\nW1: JB ADBSY, W1\nBCLR ADCIR\nMOV R4, ADDAT\n"
        "MOV ADCON, #00A2H\n"  // auto scan from channel 2
        "W2: JNB ADCIR, W2\nBCLR ADCIR\nMOV R5, ADDAT\n"
        "W3: JNB ADCIR, W3\nBCLR ADCIR\nMOV R6, ADDAT\n"
        "W4: JNB ADCIR, W4\nBCLR ADCIR\nMOV R7, ADDAT\n");
    auto* adc = m->find_device<Adc>();
    adc->set_input(0, 0x100);
    adc->set_input(1, 0x2A0);
    adc->set_input(2, 0x3FF);
    m->run(5000);
    CHECK(m->gpr(4) == 0x12A0);
    CHECK(m->gpr(5) == 0x23FF);
    CHECK(m->gpr(6) == 0x12A0);
    CHECK(m->gpr(7) == 0x0100);
    CHECK((m->sfr_get(0xFFA0) & 0x0180) == 0);  // ADST and ADBSY clear
}

TEST_CASE("ADC: setting ADST while busy aborts and restarts") {
    // C167CR UM: "Setting bit ADST while a conversion is running, will abort
    // this conversion and start a new conversion with the parameters
    // specified in ADCON" (on ADST 0 -> 1). The scan from channel 3 is
    // aborted; the only result is the single conversion of channel 1.
    auto m = load(
        "MOV ADCON, #00A3H\n"  // auto scan from channel 3
        "BCLR ADST\n"
        "MOV ADCON, #0081H\n"  // single conversion of channel 1
        "W1: JNB ADCIR, W1\nBCLR ADCIR\nMOV R4, ADDAT\n"
        "W2: JB ADBSY, W2\nMOV R5, ADDAT\n"
        "MOV R6, #0\nW3: CMPI1 R6, #400\nJMPR cc_ULT, W3\n"  // a while longer
        "MOV R7, ADDAT\n");
    auto* adc = m->find_device<Adc>();
    adc->set_input(1, 0x2A0);
    adc->set_input(3, 0x3FF);
    m->run(5000);
    CHECK(m->gpr(4) == 0x12A0);
    CHECK(m->gpr(5) == 0x12A0);
    CHECK(m->gpr(7) == 0x12A0);  // no scan results after the restart
    CHECK((m->sfr_get(0xFF98) & 0x0080) == 0);  // ADCIR: no further conversion
    CHECK((m->sfr_get(0xFFA0) & 0x0180) == 0);
}

TEST_CASE("ASC0: a low pulse is framed at the current baud rate") {
    // 25 ms low. At 250 baud (25 MHz, S0BG = 3124) that is the start bit and
    // five data bits: 0E0H. At 10416 baud it covers the whole frame: 00H
    // with a framing error.
    auto m = load("MOV S0BG, #3124\nMOV S0CON, #8051H\nL: JMPR cc_UC, L\n");
    auto* asc = m->find_device<Asc0>();
    m->run(10);
    asc->receive_low(*m, 625000);
    m->run(10);
    CHECK((m->sfr_get(0xFF6E) & 0x80) == 0);  // the stop bit is 15 ms ahead
    m->run(100000);
    CHECK(m->sfr_get(0xFEB2) == 0xE0);
    CHECK((m->sfr_get(0xFFB0) & 0x0200) == 0);
    m->sfr_set(0xFF6E, 0);
    m->sfr_set(0xFEB4, 74);
    asc->receive_low(*m, 625000);
    m->run(10);
    CHECK(m->sfr_get(0xFEB2) == 0x00);
    CHECK((m->sfr_get(0xFFB0) & 0x0200) != 0);
}

namespace {

// A machine looping on itself with the CAPCOM unit, set up by direct
// register writes (as the CPU would make them).
std::unique_ptr<Machine> idle_machine(const std::string& tail = "") {
    std::string src = "$MOD167\n$SEGMENTED\n$INCLUDE(REG167.INC)\nCODE0 SECTION CODE AT 0\nDISWDT\nEINIT\n"
                      "L: JMPR cc_UC, L\nCODE0 ENDS\n" + tail + " END\n";
    auto r = test::run(src);
    REQUIRE(r.ok());
    auto img = oc166::flat_image(r, 0);
    img.bytes.resize(0x10000, 0xFF);
    Board b = simple_board(img.bytes);
    add_c167_peripherals(b);
    auto m = std::make_unique<Machine>(std::move(b));
    m->run(2);
    return m;
}

}  // namespace

TEST_CASE("CAPCOM: a periodic compare interrupt re-armed by its handler") {
    // The 5WY19 scheduler's pattern: CC26 in compare mode 1 on T8, the
    // handler moves CC26 on by one period.
    auto m = idle_machine(
        "VEC26 SECTION CODE AT 0E8H\nJMPA cc_UC, H\nVEC26 ENDS\n"
        "HND SECTION CODE AT 200H\nH: ADD CC26, #100\nADD R4, #1\nRETI\nHND ENDS\n");
    m->write16(0xFE74, 100);     // CC26
    m->write16(0xFF26, 0x0D00);  // CCM6: CC26 compare mode 1, T8
    m->write16(0xF174, 0x0058);  // CC26IC: IE, ILVL 6
    m->write16(0xFF20, 0x4400);  // T78CON: T8 runs at fCPU / 128
    m->set_psw(0x0800);          // IEN
    const std::uint64_t start = m->cycles();
    m->run(100000);
    const std::uint64_t elapsed = m->cycles() - start;
    auto* cc = m->find_device<Capcom>();
    const std::uint64_t expected = elapsed / (100 * 128);
    CHECK(m->gpr(4) >= expected - 1);
    CHECK(m->gpr(4) <= expected + 1);
    CHECK(cc->matches(26) == m->gpr(4));
    CHECK(cc->output(26) == (cc->matches(26) % 2 == 1));
}

TEST_CASE("CAPCOM: compare mode 2 matches once per period, mode 3 drives the output") {
    auto m = idle_machine();
    auto* cc = m->find_device<Capcom>();
    m->write16(0xFE56, 0xFF00);  // T1REL: period of 256 counts
    m->write16(0xFE52, 0xFF00);  // T1
    m->write16(0xFE84, 0xFF80);  // CC2
    m->write16(0xFE86, 0xFF40);  // CC3
    m->write16(0xFF52, 0xFE00);  // CCM0: CC2 mode 2 (T1), CC3 mode 3 (T1)
    m->write16(0xFF50, 0x0000);  // T01CON: T1 stopped
    m->write16(0xFF50, 0x4000);  // T1 runs at fCPU / 8
    m->run(256 * 8 / 4 * 3 / 2);  // about 1.5 periods of 2048 cycles
    CHECK(cc->matches(2) == 2);
    CHECK(cc->matches(3) == 2);
    // CC3: set at FF40H, cleared at the overflow: 0FF00H..0FF3FH low.
    const std::uint16_t t1 = cc->value(*m, 1);
    CHECK(cc->output(3) == (t1 >= 0xFF40));
    // Rewriting CC2 within the period does not give a second match.
    m->write16(0xFE84, static_cast<std::uint16_t>(cc->value(*m, 1) + 4));
    const std::uint64_t before = cc->matches(2);
    m->run(30);
    CHECK(cc->matches(2) <= before + 1);
}

TEST_CASE("CAPCOM: double-register compare mode") {
    // CC4 mode 1 and CC12 mode 0 (T1): both toggle CC4's output; CC12's own output stays.
    auto m = idle_machine();
    auto* cc = m->find_device<Capcom>();
    m->write16(0xFE52, 0);       // T1
    m->write16(0xFE88, 100);     // CC4
    m->write16(0xFE98, 200);     // CC12
    m->write16(0xFF54, 0x000D);  // CCM1: CC4 mode 1, T1
    m->write16(0xFF58, 0x000C);  // CCM3: CC12 mode 0, T1
    m->write16(0xFF50, 0x4000);  // T1 runs at fCPU / 8
    while (cc->value(*m, 1) < 150) m->run(1);
    CHECK(cc->output(4));
    while (cc->value(*m, 1) < 250) m->run(1);
    CHECK(cc->matches(12) == 1);
    CHECK(!cc->output(4));
    CHECK(!cc->output(12));
    // Both registers matching at once toggle the pin once.
    m->write16(0xFE88, 300);
    m->write16(0xFE98, 300);
    while (cc->value(*m, 1) < 350) m->run(1);
    CHECK(cc->matches(4) == 2);
    CHECK(cc->matches(12) == 2);
    CHECK(cc->output(4));
    // With CC12 in mode 1 the pair is off: each register drives its own output.
    m->write16(0xFF58, 0x000D);
    m->write16(0xFE98, 400);
    while (cc->value(*m, 1) < 450) m->run(1);
    CHECK(cc->output(4));
    CHECK(cc->output(12));
    // CAPCOM2: CC16 mode 1 and CC24 mode 0 (T8).
    m->write16(0xF052, 0);       // T8
    m->write16(0xFE60, 100);     // CC16
    m->write16(0xFE70, 200);     // CC24
    m->write16(0xFF22, 0x000D);  // CCM4: CC16 mode 1, T8
    m->write16(0xFF26, 0x000C);  // CCM6: CC24 mode 0, T8
    m->write16(0xFF20, 0x4000);  // T8 runs at fCPU / 8
    while (cc->value(*m, 3) < 150) m->run(1);
    CHECK(cc->output(16));
    while (cc->value(*m, 3) < 250) m->run(1);
    CHECK(!cc->output(16));
    CHECK(cc->matches(24) == 1);
}

TEST_CASE("CAPCOM: capture latches the timer on an input edge") {
    auto m = idle_machine();
    auto* cc = m->find_device<Capcom>();
    m->write16(0xFF56, 0x0A00);  // CCM2: CC10 captures falling edges, T1
    m->write16(0xFF50, 0x4000);
    m->run(1000);
    cc->input_edge(*m, 10, true);  // a rising edge: ignored
    CHECK((m->sfr_get(0xFF8C) & 0x80) == 0);
    cc->input_edge(*m, 10, false);
    CHECK(m->sfr_get(0xFE94) == cc->value(*m, 1));
    CHECK((m->sfr_get(0xFF8C) & 0x80) != 0);  // CC10IR
}

TEST_CASE("SSC: master transfers with a scripted device") {
    auto m = idle_machine();
    auto* ssc = m->find_device<Ssc>();
    ssc->reply = [](std::uint16_t sent, std::uint16_t) { return static_cast<std::uint16_t>(~sent); };
    m->write16(0xF0B4, 4);         // SSCBR: a bit every 10 cycles
    m->write16(0xFFB2, 0xC007);    // SSCCON: enabled, master, 8 bits
    m->write16(0xF0B0, 0x005A);
    CHECK((m->sfr_get(0xFF72) & 0x80) != 0);  // SSCTIR at once
    CHECK((m->sfr_get(0xFF74) & 0x80) == 0);
    m->run(30);  // 80 cycles
    CHECK((m->sfr_get(0xFF74) & 0x80) != 0);  // SSCRIR
    CHECK(m->sfr_get(0xF0B2) == 0x00A5);
    CHECK(ssc->transfers() == 1);
}

TEST_CASE("ADC: the inputs are outside the chip and survive a reset") {
    auto m = load("L: JMPR cc_UC, L\n");
    auto* adc = m->find_device<Adc>();
    CHECK(adc->input(5) == 0x200);  // the default from the first power-on
    adc->set_input(5, 0x2FF);
    for (auto kind : {Machine::ResetKind::Software, Machine::ResetKind::Hardware, Machine::ResetKind::PowerOn}) {
        m->reset(kind);
        CHECK(adc->input(5) == 0x2FF);
    }
}

TEST_CASE("Ports: a CPU reset logs the output latches' reset; driven inputs keep their level") {
    auto m = load("MOV DP2, #0040H\nMOV P2, #0040H\n");
    auto* ports = m->find_device<Ports>();
    REQUIRE(ports->drive(*m, 2, 15, true));
    m->run(10);
    auto before = ports->drain();
    REQUIRE(!before.empty());
    CHECK(before.back().port == 2);
    CHECK(before.back().value == 0x0040);
    m->reset(Machine::ResetKind::Watchdog);
    auto after = ports->drain();
    REQUIRE(after.size() == 1);
    CHECK(after[0].port == 2);
    CHECK(after[0].value == 0);
    CHECK((m->read16(0xFFC0) & 0x8000) != 0);  // P2.15 driven high: read back while DP2.15 = 0
    m->reset(Machine::ResetKind::Software);
    CHECK(ports->drain().empty());              // nothing set since
}

namespace {

// Sets up T1 at fCPU / 8 from 0FFF0H (reload 0FF00H, overflow after 16 * 8
// cycles), T1IE and CC10IE (captures falling edges on T1) and a level 1
// request on T2IE, with IEN off, then IDLE; after it reads T1 into R5 and
// the request flags into R6.
std::unique_ptr<Machine> idle_load(bool t1) {
    return load(std::string("MOV T1REL, #0FF00H\nMOV T1, #0FFF0H\nMOV CCM2, #0A00H\n") +
                "MOV T1IC, #44H\nMOV CC10IC, #44H\nMOV T2IC, #44H\n" + (t1 ? "BSET T1R\n" : "") +
                "IDLE\nMOV R5, T1\nMOV R6, T1IC\n");
}

}  // namespace

TEST_CASE("IDLE: the clock runs to the next event; the request wakes the CPU at its cycle") {
    auto m = idle_load(true);
    for (int i = 0; i < 100 && !m->idle(); ++i) m->step();
    REQUIRE(m->idle());
    const std::uint64_t n = m->instructions(), c0 = m->cycles();
    m->run_to(c0 + 1000000, n + 2);
    CHECK(m->gpr(5) == 0xFF00);  // read in the cycle T1 overflowed
    CHECK((m->gpr(6) & 0x80) != 0);
    CHECK(m->cycles() - c0 < 16 * 8 + 16);
}

TEST_CASE("IDLE: a run to a cycle stops there; host timers and input edges wake the CPU at their cycle") {
    {
        auto m = idle_load(false);
        Debugger d(*m);
        for (int i = 0; i < 100 && !m->idle(); ++i) m->step();
        REQUIRE(m->idle());
        const std::uint64_t c0 = m->cycles(), n = m->instructions();
        d.run_until_cycle(c0 + 5000);
        CHECK(m->cycles() == c0 + 5000);
        CHECK(m->idle());
        CHECK(m->instructions() == n);
        // A host timer at c0 + 10000: applied when the clock is there, the CPU wakes in that cycle.
        const std::uint64_t due = c0 + 10000;
        d.add_host_timer(due, [](Machine& mm, std::uint64_t) -> std::uint64_t {
            mm.request_interrupt(0xFF60);  // T2IC
            return 0;
        });
        d.run_until_cycle(due);
        CHECK(m->cycles() == due);
        CHECK(m->instructions() == n);
        CHECK((m->sfr_get(0xFF60) & 0x80) != 0);
        m->step();
        CHECK(!m->idle());
        CHECK(m->cycles() == due);
        m->step();
        CHECK(m->cycles() == due + 4);
        CHECK(m->instructions() == n + 1);
    }
    // An input edge the host gives at a cycle reached by a run.
    auto m = idle_load(false);
    Debugger d(*m);
    for (int i = 0; i < 100 && !m->idle(); ++i) m->step();
    const std::uint64_t c1 = m->cycles() + 7777;
    d.run_until_cycle(c1);
    REQUIRE(m->idle());
    m->find_device<Capcom>()->input_edge(*m, 10, false);
    m->step();
    CHECK(!m->idle());
    CHECK(m->cycles() == c1);
    m->step();
    CHECK(m->cycles() == c1 + 4);
    CHECK(m->gpr(5) == m->sfr_get(0xFE94));  // T1 (stopped) as captured
}
