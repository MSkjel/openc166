// SPDX-License-Identifier: MIT
// The C166/C167 machine: CPU core, bus with chip selects, SFR dispatch,
// interrupts and traps, watchdog and a virtual clock. See
// docs/debugger-design.md, sections 3.3 to 3.7.
#pragma once

#include "disasm.hpp"
#include "isa/isa_types.hpp"

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <type_traits>
#include <typeindex>
#include <typeinfo>
#include <unordered_map>
#include <unordered_set>
#include <vector>

namespace oc166::sim {

using Addr = std::uint32_t;  // physical 24-bit address

// ---- Paged images ----------------------------------------------------------

// The contents of a ROM or flash in 4 KB pages. Devices keep it behind a
// shared_ptr that snapshots share: the first change after a save or a load
// copies the table of pages, then only the pages it changes, not the image
// (copying a 1 MB flash image per snapshot load was most of what a
// calibration write cost).
class PagedImage {
public:
    static constexpr std::size_t kPage = 4096;
    explicit PagedImage(const std::vector<std::uint8_t>& v, std::size_t size = 0);
    std::size_t size() const { return size_; }
    std::uint8_t operator[](std::size_t i) const { return (*pages_[i / kPage])[i % kPage]; }
    // Byte i in its page: the rest of the page follows it.
    const std::uint8_t* at(std::size_t i) const { return pages_[i / kPage]->data() + i % kPage; }
    // Changes byte i, copying its page first if a snapshot shares it.
    void set(std::size_t i, std::uint8_t v) { page(i / kPage)[i % kPage] = v; }
    void fill(std::size_t start, std::size_t end, std::uint8_t v);
    std::vector<std::uint8_t> flat() const;

    // Copy on write: the image behind 'p', unshared from snapshots.
    static PagedImage& writable(std::shared_ptr<PagedImage>& p) {
        if (p.use_count() > 1) p = std::make_shared<PagedImage>(*p);
        return *p;
    }

private:
    using Page = std::array<std::uint8_t, kPage>;
    Page& page(std::size_t n) {
        if (pages_[n].use_count() > 1) pages_[n] = std::make_shared<Page>(*pages_[n]);
        return *pages_[n];
    }
    std::vector<std::shared_ptr<Page>> pages_;
    std::size_t size_ = 0;
};

// ---- Serialization for snapshots ------------------------------------------

class StateWriter {
public:
    template <class T>
    void put(const T& v) {
        static_assert(std::is_trivially_copyable_v<T>);
        const auto* p = reinterpret_cast<const std::uint8_t*>(&v);
        data.insert(data.end(), p, p + sizeof(T));
    }
    void bytes(const std::vector<std::uint8_t>& v) {
        put<std::uint64_t>(v.size());
        data.insert(data.end(), v.begin(), v.end());
    }
    // A large buffer that may be shared with the live machine (flash
    // contents): the snapshot keeps a reference instead of a copy.
    void shared(std::shared_ptr<PagedImage> p) {
        put<std::uint64_t>(shared_.size());
        shared_.push_back(std::move(p));
    }
    std::vector<std::uint8_t> data;
    std::vector<std::shared_ptr<PagedImage>> shared_;
};

class StateReader {
public:
    StateReader(const std::vector<std::uint8_t>& d, const std::vector<std::shared_ptr<PagedImage>>& s)
        : data_(d), shared_(s) {}
    template <class T>
    T get() {
        static_assert(std::is_trivially_copyable_v<T>);
        T v;
        std::memcpy(&v, take(sizeof(T)), sizeof(T));
        return v;
    }
    template <class T>
    void get(T& v) {
        v = get<T>();
    }
    void bytes(std::vector<std::uint8_t>& v) {
        const auto n = get<std::uint64_t>();
        const std::uint8_t* p = take(n);
        v.assign(p, p + n);
    }
    std::shared_ptr<PagedImage> shared() { return shared_.at(get<std::uint64_t>()); }

private:
    const std::uint8_t* take(std::size_t n);
    const std::vector<std::uint8_t>& data_;
    const std::vector<std::shared_ptr<PagedImage>>& shared_;
    std::size_t pos_ = 0;
};

// The full machine state at one point in time.
struct Snapshot {
    std::uint64_t cycles = 0;
    std::uint64_t instructions = 0;
    std::vector<std::uint8_t> data;
    std::vector<std::shared_ptr<PagedImage>> shared;
};

class Machine;

// ---- Devices ---------------------------------------------------------------

// Something on the bus: memory, a flash chip, a latch, an on-chip peripheral.
// Addresses passed in are full physical addresses. A device that keeps state
// saves and restores it for snapshots, and may schedule events on the clock.
class Device {
public:
    virtual ~Device() = default;
    virtual std::string name() const = 0;
    virtual std::uint8_t read8(Addr a) = 0;
    virtual void write8(Addr a, std::uint8_t v) = 0;
    virtual std::uint16_t read16(Addr a) { return static_cast<std::uint16_t>(read8(a) | (read8(a + 1) << 8)); }
    virtual void write16(Addr a, std::uint16_t v) {
        write8(a, static_cast<std::uint8_t>(v));
        write8(a + 1, static_cast<std::uint8_t>(v >> 8));
    }
    // Reads without side effects, for the debugger's memory view.
    virtual std::uint8_t peek8(Addr a) { return read8(a); }
    // Loads bytes without side effects (a debugger or loader write).
    virtual void poke8(Addr a, std::uint8_t v) { write8(a, v); }
    // The 256-byte block at 'a' (a multiple of 256) where CPU reads are
    // plain loads from it, and with *writable set CPU writes plain stores,
    // else nullptr. Valid until the device calls Machine::map_changed().
    virtual std::uint8_t* direct_block(Addr a, bool* writable) {
        (void)a;
        (void)writable;
        return nullptr;
    }
    // peek8/poke8 over n bytes from 'a', all on this device.
    virtual void peek_block(Addr a, std::uint8_t* out, std::size_t n) {
        for (std::size_t i = 0; i < n; ++i) out[i] = peek8(a + static_cast<Addr>(i));
    }
    virtual void poke_block(Addr a, const std::uint8_t* data, std::size_t n) {
        for (std::size_t i = 0; i < n; ++i) poke8(a + static_cast<Addr>(i), data[i]);
    }
    virtual void reset(bool power_on) { (void)power_on; }
    virtual void save(StateWriter&) const {}
    virtual void load(StateReader&) {}
    // A scheduled event of this device has come due.
    virtual void event(Machine&, std::uint32_t tag) { (void)tag; }
    // Called once when the device joins a machine, after the core's SFR
    // hooks exist: on-chip peripherals install their SFR hooks here.
    virtual void attach(Machine&) {}
    // Called after a snapshot is loaded, for state that lives outside
    // snapshots: input logged from the host is scheduled again when
    // 'replay' is set (reverse execution), and dropped when not (a new
    // timeline from an older state).
    virtual void after_load(Machine&, bool replay) { (void)replay; }

    int id = -1;  // set by Machine::add_device
};

// RAM: 'mask' selects the address bits the chip sees, so a 64 KB RAM
// mirrors through its whole chip-select window.
class Ram final : public Device {
public:
    Ram(std::string name, std::size_t size, Addr mask) : name_(std::move(name)), mem_(size, 0), mask_(mask) {}
    std::string name() const override { return name_; }
    std::uint8_t read8(Addr a) override { return mem_[index(a)]; }
    void write8(Addr a, std::uint8_t v) override { mem_[index(a)] = v; }
    // As two byte accesses, without two virtual calls.
    std::uint16_t read16(Addr a) override { return static_cast<std::uint16_t>(mem_[index(a)] | (mem_[index(a + 1)] << 8)); }
    void write16(Addr a, std::uint16_t v) override {
        mem_[index(a)] = static_cast<std::uint8_t>(v);
        mem_[index(a + 1)] = static_cast<std::uint8_t>(v >> 8);
    }
    void peek_block(Addr a, std::uint8_t* out, std::size_t n) override {
        block(a, n, [&](std::size_t i, std::size_t off, std::size_t len) { std::memcpy(out + i, &mem_[off], len); });
    }
    void poke_block(Addr a, const std::uint8_t* data, std::size_t n) override {
        block(a, n, [&](std::size_t i, std::size_t off, std::size_t len) { std::memcpy(&mem_[off], data + i, len); });
    }
    std::uint8_t* direct_block(Addr a, bool* writable) override {
        if (mask_ < 0xFF || mem_.size() % 256) return nullptr;  // a block would not be contiguous
        *writable = true;
        return &mem_[index(a)];
    }
    void save(StateWriter& w) const override { w.bytes(mem_); }
    void load(StateReader& r) override { r.bytes(mem_); }
    std::vector<std::uint8_t>& memory() { return mem_; }

private:
    std::size_t index(Addr a) const {
        const std::size_t n = mem_.size();
        return (n & (n - 1)) == 0 ? (a & mask_) & (n - 1) : (a & mask_) % n;
    }
    // Calls f(index, offset in mem_, length) for the stretches of [a, a + n)
    // that are contiguous in mem_.
    template <class F>
    void block(Addr a, std::size_t n, F f) {
        const bool low_bits = ((static_cast<std::size_t>(mask_) + 1) & mask_) == 0;
        for (std::size_t i = 0; i < n;) {
            const Addr x = a + static_cast<Addr>(i);
            const std::size_t off = index(x);
            std::size_t len = 1;
            if (low_bits)
                len = std::min({n - i, mem_.size() - off, static_cast<std::size_t>(mask_) + 1 - (x & mask_)});
            f(i, off, len);
            i += len;
        }
    }
    std::string name_;
    std::vector<std::uint8_t> mem_;
    Addr mask_;
};

// ROM or flash read as an image. Writes are ignored and reported as
// unmodelled. The contents are shared with snapshots and copied only when
// changed (poke8), so snapshots of large images cost nothing.
class Rom : public Device {
public:
    Rom(std::string name, std::vector<std::uint8_t> image, Addr mask)
        : name_(std::move(name)), image_(std::make_shared<PagedImage>(image)), mask_(mask) {}
    std::string name() const override { return name_; }
    std::uint8_t read8(Addr a) override {
        const std::size_t i = a & mask_;
        return i < image_->size() ? (*image_)[i] : 0xFF;
    }
    void write8(Addr a, std::uint8_t v) override;
    void poke8(Addr a, std::uint8_t v) override;
    void peek_block(Addr a, std::uint8_t* out, std::size_t n) override {
        const PagedImage& img = *image_;
        for (std::size_t k = 0; k < n; ++k) {
            const std::size_t i = (a + static_cast<Addr>(k)) & mask_;
            out[k] = i < img.size() ? img[i] : 0xFF;
        }
    }
    // Read-only: a poke copies the page first (the machine maps it again).
    std::uint8_t* direct_block(Addr a, bool* writable) override {
        const std::size_t i = a & mask_;
        if (mask_ < 0xFF || i + 256 > image_->size()) return nullptr;
        *writable = false;
        return const_cast<std::uint8_t*>(image_->at(i));
    }
    void save(StateWriter& w) const override { w.shared(image_); }
    void load(StateReader& r) override { image_ = r.shared(); }
    std::vector<std::uint8_t> image() const { return image_->flat(); }

    Machine* machine = nullptr;  // for reporting writes

protected:
    std::string name_;
    std::shared_ptr<PagedImage> image_;
    Addr mask_;
};

// A device whose behaviour comes from callbacks (the Python binding uses it
// for board devices written in Python). It keeps no snapshot state.
// on_read/on_write are the bus accesses of the CPU and PEC. on_peek/on_poke
// are the accesses without side effects: instruction fetch, PEC pointers and
// the debugger's memory reads and writes. Without on_peek they read 0FFH,
// without on_poke they are ignored, so a device whose reads have side
// effects (a FIFO, a status register cleared by reading) stays safe.
class CallbackDevice final : public Device {
public:
    std::string device_name;
    std::function<std::uint8_t(Addr)> on_read;
    std::function<void(Addr, std::uint8_t)> on_write;
    std::function<std::uint8_t(Addr)> on_peek;
    std::function<void(Addr, std::uint8_t)> on_poke;
    std::string name() const override { return device_name; }
    std::uint8_t read8(Addr a) override { return on_read ? on_read(a) : 0xFF; }
    void write8(Addr a, std::uint8_t v) override {
        if (on_write) on_write(a, v);
    }
    std::uint8_t peek8(Addr a) override { return on_peek ? on_peek(a) : 0xFF; }
    void poke8(Addr a, std::uint8_t v) override {
        if (on_poke) on_poke(a, v);
    }
};

// ---- SFR hooks -------------------------------------------------------------

// Behaviour of one SFR or ESFR word. Without a hook a register is plain
// storage, and the first accesses to it are logged as unmodelled.
struct SfrHook {
    // Value read by the CPU; default: the stored value.
    std::function<std::uint16_t(Machine&, Addr, std::uint16_t stored)> read;
    // Called after a write: 'old' is the value before, 'value' the one stored
    // (already merged for byte writes). It may change the stored value.
    std::function<void(Machine&, Addr, std::uint16_t old, std::uint16_t value)> write;
    // The debugger's view, without side effects: the value an instruction
    // would read now (a running timer's count); default: the stored value.
    std::function<std::uint16_t(Machine&, Addr)> peek;
    // Called after a debugger write (Simulator.sfr[...] = v, write()) with
    // the value stored, so that a peripheral follows its register as it would
    // a CPU write (a timer stopped by T01CON = 0), without a CPU write's side
    // effects otherwise.
    std::function<void(Machine&, Addr, std::uint16_t value)> poke;
    // Bits the CPU cannot change (read-only bits keep their value).
    std::uint16_t readonly_mask = 0;
    bool modelled = true;
};

// ---- Board -----------------------------------------------------------------

struct InterruptSource {
    std::string name;
    Addr ic = 0;          // address of the xxIC register
    std::uint8_t trap = 0;  // trap number: the vector is at trap * 4
};

struct Region {
    static constexpr int kAlways = -1, kXpenOnly = -2, kRomen = -3;
    Addr start = 0;
    Addr size = 0;
    // Enabled by this XPERCON bit (and SYSCON.XPEN); kXpenOnly: by SYSCON.XPEN
    // alone (C167CR); kAlways: always; kRomen: the on-chip mask ROM, mapped
    // while SYSCON.ROMEN (bit 10) is set, in segment 0 or, with SYSCON.ROMS1
    // (bit 12), in segment 1 ('start' is its segment-0 address).
    int xpercon_bit = kAlways;
    std::shared_ptr<Device> device;
};

struct Board {
    std::string name = "C167";
    isa::Cpu cpu = isa::Cpu::C167;
    std::uint32_t clock_hz = 25'000'000;
    Addr iram_start = 0xF600;  // internal RAM ends at 0FDFFH
    // On-chip XRAM and X-peripherals, in segment 0.
    std::vector<Region> internal;
    // Devices on the external bus by chip select CS0..CS4. A missing one
    // reads 0FFh and logs the access as unmodelled.
    std::array<std::shared_ptr<Device>, 5> chip_selects;
    // Register values after reset that depend on configuration pins.
    std::uint16_t syscon_reset = 0x0000;
    std::uint16_t buscon0_reset = 0x0000;
    std::uint16_t rp0h_reset = 0x00FF;
    // XPERCON at 0F024H (C167CS). Without it the address reads 0 and a write
    // is reported as unmodelled.
    bool xpercon = false;
    std::uint16_t xpercon_reset = 0x0005;
    std::vector<InterruptSource> interrupts;
    // Other devices that need resets, snapshots or events (peripherals).
    std::vector<std::shared_ptr<Device>> devices;
};

// A bare C167CR-like board: 'image' as ROM on CS0 from address 0, mirrored
// every image size, and 64 KB of RAM nowhere. For tests.
Board simple_board(std::vector<std::uint8_t> image, isa::Cpu cpu = isa::Cpu::C167);

// The standard C167 interrupt sources (CAPCOM, GPT, ASC0, SSC, ADC, ...).
std::vector<InterruptSource> c167_interrupts();

// ---- Machine ---------------------------------------------------------------

// Why run() or step() returned.
enum class Stop : std::uint8_t {
    None,         // the requested number of instructions ran
    Breakpoint,   // an address breakpoint was reached (before executing it)
    Watchpoint,   // a data watchpoint matched (after the instruction)
    Unmodelled,   // an unmodelled register or address was accessed (stop_on_unmodelled)
    PowerDown,    // PWRDN: only a reset continues
    Idle,         // IDLE with no event that could wake the CPU
    Halted,       // a client asked to stop (request_stop)
    Undefined,    // an undefined opcode with stop_on_undefined set
};

enum class AccessKind : std::uint8_t { Read = 1, Write = 2 };

struct Access {
    AccessKind kind;
    Addr address;
    std::uint8_t size;  // 1 or 2
    std::uint16_t value;
    std::uint16_t old;  // for writes: the value before
};

struct UnmodelledAccess {
    std::uint64_t instruction;  // count at the access
    Addr pc;                    // CSP:IP of the instruction
    Addr address;
    bool write;
    std::uint16_t value;
    std::string what;  // e.g. "SFR 0FEB0H" or "CS3"
};

enum class Psw : std::uint16_t {
    N = 1 << 0, C = 1 << 1, V = 1 << 2, Z = 1 << 3, E = 1 << 4, MULIP = 1 << 5, USR0 = 1 << 6,
    HLDEN = 1 << 10, IEN = 1 << 11,
};

// SFR addresses used by the core.
namespace reg {
constexpr Addr DPP0 = 0xFE00, CSP = 0xFE08, MDH = 0xFE0C, MDL = 0xFE0E, CP = 0xFE10, SP = 0xFE12,
               STKOV = 0xFE14, STKUN = 0xFE16, ADDRSEL1 = 0xFE18, WDT = 0xFEAE, PECC0 = 0xFEC0,
               BUSCON0 = 0xFF0C, MDC = 0xFF0E, PSW = 0xFF10, SYSCON = 0xFF12, BUSCON1 = 0xFF14,
               RP0H = 0xF108, ZEROS = 0xFF1C, ONES = 0xFF1E, TFR = 0xFFAC, WDTCON = 0xFFAE,
               XPERCON = 0xF024;
}

class Machine {
public:
    explicit Machine(Board board);
    ~Machine();
    Machine(const Machine&) = delete;
    Machine& operator=(const Machine&) = delete;

    const Board& board() const { return board_; }

    // ---- Running
    // Power-on reset (all reset flags) or the reset that SRST and the
    // watchdog cause.
    enum class ResetKind : std::uint8_t { PowerOn, Software, Watchdog, Hardware };
    void reset(ResetKind kind = ResetKind::PowerOn);
    // Executes one instruction (or takes one interrupt or trap, or idles to
    // the next event, no later than cycle 'until'). An EXT or ATOMIC sequence
    // is not split by interrupts, but each of its instructions is a step.
    Stop step(std::uint64_t until = ~std::uint64_t{0});
    // Runs up to 'max_instructions' (0: no limit) until a stop.
    Stop run(std::uint64_t max_instructions);
    // Runs instructions while each one would be a whole step() on its own
    // (no interrupt, trap or stop before it, no possible breakpoint at it, a
    // defined opcode), and idles where step() would, until the clock reaches
    // 'cycle' or the count 'instructions'. Returns a stop raised by one of
    // them (a watchpoint), else Stop::None; step() takes over where it ends.
    Stop run_to(std::uint64_t cycle, std::uint64_t instructions);
    void request_stop() {
        stop_requested_ = true;
        attention_ = true;
    }

    // ---- State
    Addr pc() const { return (static_cast<Addr>(csp()) << 16) | ip_; }
    std::uint16_t ip() const { return ip_; }
    void set_ip(std::uint16_t v) { ip_ = v; }
    std::uint16_t csp() const { return sfr_get(reg::CSP); }
    void set_csp(std::uint16_t v) { sfr_set(reg::CSP, v & 0xFF); }
    std::uint16_t psw() const { return sfr_get(reg::PSW); }
    void set_psw(std::uint16_t v) { sfr_set(reg::PSW, v); }
    std::uint16_t gpr(int n) const;
    void set_gpr(int n, std::uint16_t v);
    std::uint64_t cycles() const { return cycles_; }
    std::uint64_t instructions() const { return instructions_; }
    double seconds() const { return static_cast<double>(cycles_) / board_.clock_hz; }
    bool einit_done() const { return einit_; }
    bool idle() const { return idle_; }
    bool powered_down() const { return pwrdn_; }
    const dis::ExtState& ext() const { return ext_; }

    // SFR words as stored (no side effects), by address 0F000H..0F1FFH or
    // 0FE00H..0FFFFH.
    std::uint16_t sfr_get(Addr a) const {
        const std::uint16_t* p = sfr_slot(a & ~1u);
        return p ? *p : 0;
    }
    void sfr_set(Addr a, std::uint16_t v) {
        a &= ~1u;
        const int i = sfr_index(a);
        if (i < 0) return;
        (a >= 0xFE00 ? sfr_[static_cast<std::size_t>(i - 256)] : esfr_[static_cast<std::size_t>(i)]) = v;
        // Only the interrupt control registers decide the pending request
        // (check_irq); PSW, written by most instructions, is read when taken.
        if (const std::uint8_t f = sfr_flags_[static_cast<std::size_t>(i)]) {
            if (f & kSfrIc) irq_changed();
            if (f & kSfrRoute) route_changed();
            if (f & kSfrCp) bank_dirty_ = true;
        }
    }
    // The debugger's read and write of an SFR (SfrHook::peek and ::poke).
    std::uint16_t sfr_peek(Addr a);
    void sfr_poke(Addr a, std::uint16_t v);
    void set_hook(Addr sfr, SfrHook hook);

    // ---- Memory
    // Accesses as the CPU makes them (side effects, watchpoints, logging).
    // IRAM without a watchpoint is served inline.
    std::uint8_t read8(Addr a) {
        a &= 0xFFFFFF;
        if (in_iram(a, 1) && !access_hook(a, 1)) return iram_[a - 0xF000];
        return read8_full(a);
    }
    std::uint16_t read16(Addr a) {
        a &= 0xFFFFFF;
        if (in_iram(a, 2) && !access_hook(a, 2))
            return static_cast<std::uint16_t>(iram_[a - 0xF000] | (iram_[a - 0xF000 + 1] << 8));
        return read16_full(a);
    }
    void write8(Addr a, std::uint8_t v) {
        a &= 0xFFFFFF;
        if (in_iram(a, 1) && !access_hook(a, 1)) {
            iram_[a - 0xF000] = v;
            return;
        }
        write8_full(a, v);
    }
    void write16(Addr a, std::uint16_t v) {
        a &= 0xFFFFFF;
        if (in_iram(a, 2) && !access_hook(a, 2)) {
            iram_[a - 0xF000] = static_cast<std::uint8_t>(v);
            iram_[a - 0xF000 + 1] = static_cast<std::uint8_t>(v >> 8);
            return;
        }
        write16_full(a, v);
    }
    // Debugger access without side effects or watchpoints.
    std::uint8_t peek8(Addr a);
    std::uint16_t peek16(Addr a) { return static_cast<std::uint16_t>(peek8(a) | (peek8(a + 1) << 8)); }
    void poke8(Addr a, std::uint8_t v);
    // Writes a block without side effects.
    void poke(Addr a, const std::uint8_t* data, std::size_t size);
    // peek8 over 'size' bytes.
    void peek(Addr a, std::uint8_t* out, std::size_t size);
    // Name of what answers at 'a': "IRAM", "SFR", "CS0:flash", ...
    std::string describe(Addr a);
    // The 16-bit data address 'a' as the CPU would map it now (DPPs, or the
    // page or segment of an active EXTP/EXTS).
    Addr data_address(std::uint16_t a) const {
        switch (ext_.kind) {
        case dis::ExtState::Kind::Page: return ((ext_.value & 0x3FF) << 14) | (a & 0x3FFFu);
        case dis::ExtState::Kind::Seg: return ((ext_.value & 0xFF) << 16) | a;
        case dis::ExtState::Kind::None: break;
        }
        const std::uint16_t dpp = sfr_get(reg::DPP0 + 2 * (a >> 14));
        return (static_cast<Addr>(dpp & 0x3FF) << 14) | (a & 0x3FFFu);
    }

    // ---- Clock and events
    // Schedules 'tag' on 'device' 'delay' cycles from now.
    void schedule(Device& device, std::uint64_t delay, std::uint32_t tag);
    void cancel(Device& device, std::uint32_t tag);

    // ---- Interrupts
    // Sets the request flag (IR) of the interrupt with this IC register.
    void request_interrupt(Addr ic);
    // Requests the NMI trap.
    void nmi();

    // ---- Watchdog
    bool watchdog_frozen = false;  // the debugger can stop it from resetting the CPU
    bool watchdog_enabled() const { return wdt_enabled_; }

    // ---- Debug support
    // 'hook' is called for data accesses (watchpoints, tracing): every one,
    // or with 'filtered' only those in the ranges given by watch_access().
    // An empty 'hook' removes it.
    void set_access_hook(std::function<void(const Access&)> hook, bool filtered);
    void clear_watch_access();
    void watch_access(Addr start, Addr end);
    // 'hook' is called before an instruction (breakpoints) and returns true
    // to stop: before every one, or with 'filter' only where
    // filter[(pc >> 1) & 0xFFFF] is not 0, or while fetch_skip is set. Call
    // filter_changed() after changing the filter's contents. An empty 'hook'
    // removes it.
    void set_fetch_hook(std::function<bool(Addr pc)> hook, const std::uint8_t* filter);
    void filter_changed() { forget_all_code(); }  // Decoded::bp
    bool fetch_skip = false;
    // The fetch hook is to be called at 'pc'.
    bool fetch_hook(Addr pc) const {
        if (!on_fetch_) return false;
        return fetch_skip || !fetch_filter_ || fetch_filter_[(pc >> 1) & 0xFFFF];
    }
    bool stop_on_unmodelled = false;
    // Data accesses take bus cycles (XBUS, BUSCONx); off: every access is free.
    bool bus_waits = false;
    // Execution profile of the code in [start, start + size) (start even):
    // per instruction word, the instructions started there and the cycles
    // they took (bus wait states and a taken branch's extra cycles
    // included, interrupt and trap entries not; the time idle at the IDLE
    // instruction). Starts from zero; size 0
    // turns it off. Not in snapshots: a load or a replay adds to it.
    struct ExecCount {
        std::uint64_t count = 0;
        std::uint64_t cycles = 0;
    };
    void set_exec_profile(Addr start, Addr size);
    Addr exec_profile_start() const { return prof_start_; }
    // By (address - start) / 2; empty while off.
    const std::vector<ExecCount>& exec_profile() const { return prof_; }
    // The direct implementations of the common forms (off: all through the
    // general execution; for tests, which compare the two).
    void set_fast_paths(bool on);
    bool fast_paths() const { return fast_paths_; }
    bool stop_on_undefined = false;
    // Unmodelled accesses, each address reported once.
    const std::vector<UnmodelledAccess>& unmodelled() const { return unmodelled_; }
    void clear_unmodelled() {
        unmodelled_.clear();
        unmodelled_seen_.clear();
    }
    void report_unmodelled(Addr a, bool write, std::uint16_t value, std::string what);
    // Set by a watchpoint callback to stop after the current instruction.
    void stop_after_instruction() { stop_pending_ = Stop::Watchpoint; }

    // ---- Snapshots
    Snapshot save() const;
    // 'replay': host input logged after the snapshot happens again, as when
    // the debugger re-runs history; otherwise it is dropped.
    void load(const Snapshot& s, bool replay = true);

    // ---- Devices
    void add_device(std::shared_ptr<Device> d);
    const std::vector<std::shared_ptr<Device>>& devices() const { return devices_; }
    // The first device of type T, or nullptr.
    template <class T>
    T* find_device() const {
        auto it = device_cache_.find(std::type_index(typeid(T)));
        if (it != device_cache_.end()) return static_cast<T*>(it->second);
        T* found = nullptr;
        for (const auto& d : devices_)
            if (auto* p = dynamic_cast<T*>(d.get())) {
                found = p;
                break;
            }
        device_cache_.emplace(std::type_index(typeid(T)), found);
        return found;
    }
    // Puts 'd' on chip select 'cs' (0..4), replacing what was there.
    void set_chip_select(int cs, std::shared_ptr<Device> d);

    // Forgets decoded instructions: a device whose contents change without
    // CPU writes (flash erase) calls it.
    void invalidate_code();
    // A device's direct blocks (Device::direct_block) changed: the routing
    // cache asks again.
    void map_changed() {
        if (++route_gen_ == 0) {  // wrapped: entries of generation 0 would be current
            for (Route& r : routes_) r.gen = 0;
            route_gen_ = 1;
        }
    }
    // Forgets the decoded instructions that overlap [a, a + size).
    void invalidate_range(Addr a, std::size_t size);

    // Decoded instruction at a physical address (cached).
    std::optional<dis::Insn> decode_at(Addr a);
    // As decode_at, without the copy: valid until the next decode; nullptr if undefined.
    const dis::Insn* decode_ref(Addr a);

    // A decoded instruction with what the core needs to run it.
    // A decoded instruction as the core runs it; the full decoding
    // (dis::Insn, for the general execution) is kept beside it (insn_of()).
    struct Decoded {
        // In the decode cache: the address and, in bits 24..31, the stamp it
        // was checked in (code_stamp_); kNoCode: empty.
        Addr key = 0xFFFFFFFF;
        std::uint8_t handler = 0;  // index of its handler (cpu.cpp, Dispatch); 0: the general execution
        std::uint8_t op = 0;       // the core's operation (cpu.cpp)
        std::uint8_t size = 0;     // bytes
        std::uint8_t flags = 0;    // kByte, kBp, kRw1
        static constexpr std::uint8_t kByte = 1;  // operates on bytes
        static constexpr std::uint8_t kBp = 2;    // the fetch filter is set at its address (a possible breakpoint)
        static constexpr std::uint8_t kRw1 = 4;   // the second operand is Rw
        // The first two operands' values (low 16 bits) and aux fields, for
        // the direct forms (classify(): JMPR's condition is v0, always cc_UC
        // without one, and its displacement v1).
        std::uint16_t v0 = 0, v1 = 0;
        std::uint8_t x0 = 0, x1 = 0;
    };
    static_assert(sizeof(Decoded) == 16);
    using Handler = void (*)(Machine&, const Decoded&);

private:
    friend class Cpu;
    friend struct Exec;

    std::uint8_t read8_full(Addr a);
    std::uint16_t read16_full(Addr a);
    void write8_full(Addr a, std::uint8_t v);
    void write16_full(Addr a, std::uint16_t v);
    friend struct Dispatch;
    // Runs the decoded instruction at the PC: the direct implementation of
    // form K, width B, with the register bank 'bank'; false (nothing done)
    // where only the general execution can (a misaligned word).
    template <bool B, int K>
    bool run_form(const Decoded& d, std::uint8_t* bank);
    void run_general(const Decoded& d);
    // The register bank for run_form: in IRAM, no watchpoint over it; else
    // nullptr. Looked up again when CP, the access hook or the watchpoints
    // change (bank_dirty_), as is psw_watched_.
    std::uint8_t* bank() { return bank_dirty_ ? refresh_bank() : bank_; }
    std::uint8_t* refresh_bank();
    std::uint8_t* bank_ = nullptr;
    bool bank_dirty_ = true;
    bool psw_watched_ = false;  // psw_hook(), while !bank_dirty_
    bool fast_paths_ = true;

    // Bus routing.
    Device* external_device(Addr a, int* cs);
    bool internal(Addr a, Region** region);
    std::uint8_t bus_read8(Addr a);
    void bus_write8(Addr a, std::uint8_t v);
    std::uint16_t bus_read16(Addr a);
    void bus_write16(Addr a, std::uint16_t v);
    std::uint16_t sfr_read(Addr a);
    void sfr_write(Addr a, std::uint16_t v, std::uint16_t mask);
    std::uint16_t* sfr_slot(Addr a) {
        if (a >= 0xFE00 && a <= 0xFFFF) return &sfr_[(a - 0xFE00) / 2];
        if (a >= 0xF000 && a < 0xF200) return &esfr_[(a - 0xF000) / 2];
        return nullptr;
    }
    const std::uint16_t* sfr_slot(Addr a) const { return const_cast<Machine*>(this)->sfr_slot(a); }
    // Index of the SFR word at even 'a' (ESFRs 0..255, SFRs 256..511), or -1.
    static int sfr_index(Addr a) {
        if (a >= 0xFE00 && a <= 0xFFFF) return 256 + static_cast<int>((a - 0xFE00) / 2);
        if (a >= 0xF000 && a < 0xF200) return static_cast<int>((a - 0xF000) / 2);
        return -1;
    }
    SfrHook* hook(Addr a);
    // The device behind a bus address outside the SFRs and IRAM (cs: its
    // chip select, -1 for an on-chip region), cached per 256-byte page.
    Device* route(Addr a, int* cs);
    Device* route_slow(Addr a, int* cs);
    // The bus routing changed (SYSCON, XPERCON, BUSCONx, ADDRSELx, a chip
    // select, a snapshot): other devices may answer where code was decoded.
    void route_changed() {
        map_changed();
        drop_decode_cache();
    }
    // The device answering at 'a' (outside 0F000H-0FFFFH) and how many bytes
    // from 'a' it surely keeps answering: to the end of its 4 KB block (chip
    // select windows are 4 KB aligned), cut at any internal region's edge.
    Device* block_device(Addr a, std::size_t* run);
    bool watched(Addr a, unsigned size) const {
        return watch_pages_[a >> 8] || watch_pages_[((a + size - 1) & 0xFFFFFF) >> 8];
    }
    bool access_hook(Addr a, unsigned size) const { return access_hooked_ && (!filter_access_ || watched(a, size)); }
    bool psw_hook() const { return access_hooked_ && (!filter_access_ || watch_pages_[reg::PSW >> 8]); }
    std::function<void(const Access&)> on_access_;
    // Calls on_access_ (out of line: the hot paths keep no Access on their stack).
    [[gnu::noinline]] void notify_access(AccessKind kind, Addr a, std::uint8_t size, std::uint16_t v, std::uint16_t old);
    bool access_hooked_ = false;  // on_access_ is set
    bool filter_access_ = false;
    std::function<bool(Addr pc)> on_fetch_;
    const std::uint8_t* fetch_filter_ = nullptr;
    bool in_iram(Addr a, unsigned size) const { return a >= iram_lo_ && a + size <= 0xFE00; }

    void install_core_hooks();
    void enter_trap(std::uint8_t trap, bool hardware);
    bool take_interrupt();
    void raise_trap(std::uint16_t tfr_bit);
    void push(std::uint16_t v);
    std::uint16_t pop();
    void check_irq();
    // take_interrupt() would take the pending request now (IEN, its level
    // above ILVL, no EXT or ATOMIC sequence), after check_irq().
    bool irq_takes() const {
        const std::uint16_t p = psw();
        return irq_best_ >= 0 && (p & static_cast<std::uint16_t>(Psw::IEN)) && ext_.left == 0 &&
               (irq_best_level_ >> 2) > (p >> 12);
    }
    // In IDLE with no request that ends it: the clock runs to the next event,
    // no later than 'until'; false if there is none and no limit.
    bool sleep(std::uint64_t until);
    void watchdog_reload();
    void watchdog_schedule();

    Board board_;
    std::vector<std::shared_ptr<Device>> devices_;
    mutable std::unordered_map<std::type_index, void*> device_cache_;  // find_device()
    bool attached_ = false;  // devices added from now on are attached at once
    std::vector<std::uint8_t> iram_;  // 0F000H..0FFFFH (only iram_start..0FDFFH is RAM)
    std::array<std::uint16_t, 256> sfr_{};   // 0FE00H..0FFFFH
    std::array<std::uint16_t, 256> esfr_{};  // 0F000H..0F1FFH
    std::array<std::unique_ptr<SfrHook>, 256> sfr_hooks_;
    std::array<std::unique_ptr<SfrHook>, 256> esfr_hooks_;

    std::uint16_t ip_ = 0;
    std::uint64_t cycles_ = 0;
    std::uint64_t instructions_ = 0;
    dis::ExtState ext_;
    bool einit_ = false;
    bool idle_ = false;
    bool pwrdn_ = false;
    bool in_trap_entry_ = false;
    std::uint16_t pending_traps_ = 0;  // TFR bits raised by the current instruction
    Stop stop_pending_ = Stop::None;
    bool stop_requested_ = false;
    Addr cur_pc_ = 0;

    // Execution profile (set_exec_profile); prof_bytes_ 0 while off.
    std::vector<ExecCount> prof_;
    Addr prof_start_ = 0;
    Addr prof_bytes_ = 0;
    void count_exec(Addr pc, std::uint64_t cycles_before) {
        const Addr off = pc - prof_start_;
        if (off < prof_bytes_) {
            ExecCount& e = prof_[off >> 1];
            ++e.count;
            e.cycles += cycles_ - cycles_before;
        }
    }

    // Interrupts.
    bool irq_dirty_ = true;
    // Set with irq_dirty_, a pending trap, IDLE, PWRDN or a stop request:
    // run_to() looks at them only then.
    bool attention_ = true;
    void irq_changed() {
        irq_dirty_ = true;
        attention_ = true;
    }
    int irq_best_ = -1;  // index into board_.interrupts of the best pending request
    int irq_best_level_ = 0;
    bool irq_wake_ = false;  // a request is pending and enabled (IR, IE), on any level: it ends IDLE
    Addr idle_pc_ = 0;       // the IDLE instruction (the execution profile counts the time idle there)
    std::vector<int> ic_index_;  // per SFR/ESFR word: interrupt source, or -1 (512 entries)
    // Per SFR/ESFR word (sfr_index): an IC register; a register that moves
    // the bus routing (SYSCON, XPERCON, BUSCONx, ADDRSELx).
    static constexpr std::uint8_t kSfrIc = 1, kSfrRoute = 2, kSfrCp = 4;
    std::array<std::uint8_t, 512> sfr_flags_{};
    Addr iram_lo_ = 0xF600;  // first IRAM byte that is not reserved or an ESFR

    struct Route {
        std::uint32_t gen = 0;
        Device* device = nullptr;
        int cs = 0;  // -1: on-chip region
        std::uint8_t* direct = nullptr;  // the device's direct_block()
        bool writable = false;           // direct takes writes too
        std::uint8_t wait8 = 0, wait16 = 0;  // bus cycles of a byte, a word access (bus_waits)
    };
    std::vector<Route> routes_;  // by address >> 8
    Route route_scratch_;        // route_entry() where routes_ cannot hold it
    const Route& route_entry(Addr a);
    void fill_route(Route& r, Addr a);
    // Per 256-byte block: an instruction from it has been in the decode
    // cache (never cleared), so writes there forget decoded code.
    std::vector<std::uint8_t> code_pages_;
    void code_written(Addr a, std::size_t size);
    std::uint32_t route_gen_ = 1;
    bool route_cacheable_ = true;  // every on-chip region covers whole pages
    std::vector<std::uint8_t> watch_pages_;  // by address >> 8: a watchpoint covers part of it

    // Watchdog: the counter is computed from the cycle count.
    bool wdt_enabled_ = true;
    std::uint16_t wdt_start_ = 0;
    std::uint64_t wdt_start_cycle_ = 0;
    struct WatchdogDevice;
    std::shared_ptr<WatchdogDevice> wdt_device_;
    std::uint16_t wdt_value() const;

    // Event queue: (time, sequence, device, tag), kept as a heap.
    struct Event {
        std::uint64_t time;
        std::uint64_t seq;
        int device;
        std::uint32_t tag;
    };
    std::vector<Event> events_;
    std::uint64_t event_seq_ = 0;
    std::uint64_t next_event_ = ~std::uint64_t{0};  // the time of events_.front(), or never
    void events_changed() { next_event_ = events_.empty() ? ~std::uint64_t{0} : events_.front().time; }
    void run_events();
    void run_due_events() {
        if (next_event_ <= cycles_) run_events();
    }

    // Decode cache by physical address, with the full decodings beside it
    // (decode_insns_). CPU writes and pokes forget the instructions they
    // overlap. Anything that may change code without that (a flash erase, a
    // remap, a snapshot load) moves code_stamp_ on: an entry of an older
    // stamp is used again once its bytes are found unchanged.
    static constexpr Addr kNoCode = 0xFFFFFFFF;  // an odd address: never a hit
    static constexpr std::size_t kDecodeCache = 1 << 17;
    std::vector<Decoded> decode_cache_ = std::vector<Decoded>(kDecodeCache);
    std::vector<dis::Insn> decode_insns_ = std::vector<dis::Insn>(kDecodeCache);
    Addr code_stamp_ = 0;  // in bits 24..31
    void drop_decode_cache() {
        code_stamp_ += 1u << 24;
        // Wrapped: entries of this stamp from 256 drops ago would be hits.
        // Only the keys go: the instruction running now may be one of them.
        if (code_stamp_ == 0)
            for (Decoded& d : decode_cache_) d.key = kNoCode;
    }
    // Code in IRAM, by word from 0F000H: kept with the four bytes it was
    // decoded from (iram_raw_), used while they are unchanged.
    std::vector<Decoded> iram_code_ = std::vector<Decoded>(0x800);
    std::vector<dis::Insn> iram_insns_ = std::vector<dis::Insn>(0x800);
    std::vector<std::uint32_t> iram_raw_ = std::vector<std::uint32_t>(0x800);
    Decoded uncached_;  // decode_fast() of code in the SFRs
    dis::Insn uncached_insn_;
    const Decoded* decode_fast(Addr a) {
        a &= 0xFFFFFF;
        const Decoded& d = decode_cache_[(a >> 1) % kDecodeCache];
        if (d.key == (a | code_stamp_)) return &d;
        return decode_miss(a);
    }
    void forget_code(Addr a) {
        Decoded& d = decode_cache_[(a >> 1) % kDecodeCache];
        if ((d.key & 0xFFFFFF) == a) d.key = kNoCode;
    }
    // The full decoding of a decoded instruction from decode_fast().
    const dis::Insn& insn_of(const Decoded& d) const {
        if (&d >= decode_cache_.data() && &d < decode_cache_.data() + kDecodeCache)
            return decode_insns_[static_cast<std::size_t>(&d - decode_cache_.data())];
        if (&d >= iram_code_.data() && &d < iram_code_.data() + iram_code_.size())
            return iram_insns_[static_cast<std::size_t>(&d - iram_code_.data())];
        return uncached_insn_;
    }
    const Decoded* decode_miss(Addr a);
    void classify(Decoded& d, const dis::Insn& in) const;  // cpu.cpp
    // Forgets every decoded instruction (also those a stamp check would keep).
    void forget_all_code();
    void poke8_raw(Addr a, std::uint8_t v);

    std::vector<UnmodelledAccess> unmodelled_;
    std::unordered_set<std::uint32_t> unmodelled_seen_;
};

const char* stop_name(Stop s);

}  // namespace oc166::sim
