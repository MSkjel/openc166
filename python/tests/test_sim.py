# SPDX-License-Identifier: MIT
"""Debug information, the disassembler and the simulator from Python."""

import glob
import os
import tempfile
import time
import unittest

import openc166
from openc166 import sim

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
EXAMPLES = os.path.join(ROOT, "examples")

PROGRAM = """$MOD167
$SEGMENTED
$INCLUDE(REG167.INC)
TWICE   MACRO   R
        ADD     R, #1
        ADD     R, #1
        ENDM
CODE0   SECTION CODE AT 0
START:  DISWDT
        EINIT
        MOV     R4, #0
LOOP:   TWICE   R4
        MOV     0FC40H, R4
        CALLR   SUB1
AFTER:  CMP     R4, #20
        JMPR    cc_NE, LOOP
DONE:   JMPR    cc_UC, DONE
SUB1:   MOV     R5, 0A000H
        RET
CODE0   ENDS
        END
"""


class DebugInfoTest(unittest.TestCase):
    def test_every_byte_of_the_examples_has_a_line(self):
        sources = sorted(glob.glob(os.path.join(EXAMPLES, "**", "*.a66"), recursive=True))
        self.assertTrue(sources)
        for path in sources:
            with self.subTest(path=os.path.relpath(path, ROOT)):
                r = openc166.assemble_file(path, include_dirs=[os.path.dirname(path)])
                if not r.ok:
                    continue
                info = r.debug_info()
                covered = {}
                for l in info["lines"]:
                    self.assertGreater(l["line"], 0)
                    for a in range(l["address"], l["address"] + l["size"]):
                        covered[a] = l
                for c in r.chunks:
                    for a in range(c.address, c.end):
                        self.assertIn(a, covered, "byte at {:X} has no line".format(a))

    def test_macro_lines_and_symbols(self):
        r = openc166.assemble(PROGRAM, file_name="prog.a66")
        self.assertTrue(r.ok, r.errors)
        info = r.debug_info()
        self.assertEqual(info["format"], "openc166-debug")
        loop = next(s for s in info["symbols"] if s["name"] == "LOOP")
        first = next(l for l in info["lines"] if l["address"] == loop["value"])
        self.assertEqual(first["line"], 12)  # the call site
        self.assertEqual(first["macro"]["line"], 5)  # the body line

    def test_include_chain(self):
        with tempfile.TemporaryDirectory() as d:
            with open(os.path.join(d, "inner.inc"), "w") as f:
                f.write("        NOP\n")
            src = "PROG SECTION CODE AT 100H\n        NOP\n$INCLUDE(inner.inc)\nPROG ENDS\n END\n"
            r = openc166.assemble(src, file_name=os.path.join(d, "main.a66"))
            self.assertTrue(r.ok, r.errors)
            info = r.debug_info()
            inc = [l for l in info["lines"] if "include" in l]
            self.assertEqual(len(inc), 1)
            self.assertEqual(info["files"][inc[0]["file"]].lower()[-9:], "inner.inc")
            self.assertEqual(inc[0]["include"][0][1], 3)


    def test_line_markers(self):
        src = (
            "$MOD167\nPROG SECTION CODE AT 100H\n"
            "        NOP\n"
            "# 42 \"main.c\"\n"
            "        NOP\n"
            "        NOP\n"
            "PROG ENDS\n END\n"
        )
        r = openc166.assemble(src, file_name="prog.a66")
        self.assertTrue(r.ok, r.errors)
        info = r.debug_info()
        marked = [l for l in info["lines"] if "source" in l]
        self.assertEqual([(l["line"], info["files"][l["source"]["file"]], l["source"]["line"]) for l in marked],
                         [(5, "main.c", 42), (6, "main.c", 42)])
        syms = sim.Symbols()
        syms.load_debug_info(info)
        first, second = syms.line_at(0x100), syms.line_at(0x102)
        self.assertEqual((first.file, first.line, first.asm), ("prog.a66", 3, ("prog.a66", 3)))
        self.assertEqual((second.file, second.line, second.asm), ("main.c", 42, ("prog.a66", 5)))
        # Breakpoints by C line or by assembly line.
        self.assertEqual(syms.address_of_line("main.c", 42), 0x102)
        self.assertEqual(syms.address_of_line("prog.a66", 6), 0x104)


class DisassemblerTest(unittest.TestCase):
    def test_names_and_targets(self):
        out = sim.disassemble(bytes.fromhex("e60806f2" "0dff" "da084680" "1a89e3ff"), 0x88046)
        self.assertEqual([i.text for i in out], [
            "MOV     CP, #0F206H",
            "JMPR    8804AH",
            "CALLS   8, 8046H",
            "BFLDH   SYSCON, #0FFH, #0E3H",
        ])
        self.assertEqual(out[1].target, 0x8804A)
        self.assertEqual(out[2].target, 0x88046)

    def test_examples_round_trip(self):
        for path in sorted(glob.glob(os.path.join(EXAMPLES, "**", "*.a66"), recursive=True)):
            with self.subTest(path=os.path.relpath(path, ROOT)):
                r = openc166.assemble_file(path, include_dirs=[os.path.dirname(path)])
                if not r.ok:
                    continue
                img = r.image()
                text, fallbacks = sim.disassemble_module(img.data, img.base)
                self.assertEqual(fallbacks, 0)
                again = openc166.assemble(text)
                self.assertTrue(again.ok, again.errors[:3])
                self.assertEqual(again.image(base=img.base).data[: len(img.data)], img.data)


C_PROGRAM = """$MOD167
CODE0   SECTION CODE AT 0
# 1 "main.c"
START:  MOV     R4, #0
# 2
LOOP:   ADD     R4, #1
        CALLR   SUBR
        CMP     R4, #3
# 3
        JMPR    cc_NE, LOOP
# 4
DONE:   JMPR    cc_UC, DONE
# 10
SUBR:   MOV     R5, #1
        MOV     R6, #2
# 11
        RET
# 0
NOLINE: NOP
CODE0   ENDS
        END
"""


class LineStepTest(unittest.TestCase):
    def setUp(self):
        r = openc166.assemble(C_PROGRAM, file_name="prog.a66")
        self.assertTrue(r.ok, r.errors)
        self.s = sim.Simulator.from_result(r)
        self.addr = {n: r.symbol(n).value for n in ("START", "LOOP", "SUBR", "DONE", "NOLINE")}

    def tearDown(self):
        self.s.close()

    def where(self):
        line = self.s.symbols.line_at(self.s.pc)
        return (line.file, line.line)

    def test_next_steps_over_calls_and_lines(self):
        s = self.s
        self.assertEqual(self.where(), ("main.c", 1))
        self.assertEqual(s.step_line(over=True).reason, "none")
        self.assertEqual((self.where(), s.pc), (("main.c", 2), self.addr["LOOP"]))
        s.step_line(over=True)  # ADD, CALLR (over SUBR), CMP
        self.assertEqual(self.where(), ("main.c", 3))
        self.assertEqual(s.r[5], 1)
        s.step_line(over=True)  # the jump back
        self.assertEqual(s.pc, self.addr["LOOP"])

    def test_step_in_and_return_to_the_next_line(self):
        s = self.s
        s.step_line()
        s.step_line()  # ADD, then into SUBR
        self.assertEqual((self.where(), s.pc), (("main.c", 10), self.addr["SUBR"]))
        s.step_line()
        self.assertEqual(self.where(), ("main.c", 11))
        # RET lands on CMP, in the middle of line 2: the rest of it runs.
        s.step_line()
        self.assertEqual(self.where(), ("main.c", 3))

    def test_a_breakpoint_inside_the_line_stops_it(self):
        s = self.s
        s.step_line(over=True)
        cmp = self.addr["LOOP"] + 4  # ADD R4, #1 (2), CALLR (2)
        s.break_at(cmp)
        stop = s.step_line(over=True)
        self.assertEqual((stop.reason, s.pc), ("breakpoint", cmp))
        # So does one in the routine that a step over runs.
        s.break_at("SUBR")
        s.r[4] = 0
        s.pc = self.addr["LOOP"]
        self.assertEqual(s.step_line(over=True).reason, "breakpoint")
        self.assertEqual(s.pc, self.addr["SUBR"])

    def test_lines_of_assembly_and_no_lines(self):
        s = self.s
        s.pc = self.addr["NOLINE"]
        self.assertEqual(self.where(), ("prog.a66", 19))  # after # 0: the assembly line
        s.step_line()
        self.assertEqual(s.pc, self.addr["NOLINE"] + 2)
        # Past the last line: one instruction.
        s.step_line()
        self.assertEqual(s.pc, self.addr["NOLINE"] + 4)


class SimulatorTest(unittest.TestCase):
    def setUp(self):
        r = openc166.assemble(PROGRAM, file_name="prog.a66")
        self.assertTrue(r.ok, r.errors)
        self.s = sim.Simulator.from_result(r)

    def tearDown(self):
        self.s.close()

    def test_breakpoint_by_symbol_and_line(self):
        s = self.s
        s.break_at("AFTER", condition=lambda m: m.r[4] == 10)
        self.assertEqual(s.cont(10000).reason, "breakpoint")
        self.assertEqual(s.r[4], 10)
        self.assertEqual(s.pc, s.symbols.by_name["AFTER"])
        s.break_at("prog.a66:13")
        s.cont(10000)
        self.assertEqual(s.symbols.line_at(s.pc).line, 13)
        self.assertIn("prog.a66:13", s.where())

    def test_profile(self):
        s = self.s
        s.profile(0, 0x100)
        c0 = s.cycles
        s.break_at("DONE")
        s.cont(10000)
        count, cycles = s.profile_counts()
        self.assertEqual(len(count), 0x80)
        at = s.symbols.by_name
        self.assertEqual(count[at["START"] >> 1], 1)
        self.assertEqual(count[at["AFTER"] >> 1], 10)
        self.assertEqual(count[at["SUB1"] >> 1], 10)
        self.assertEqual(count[at["DONE"] >> 1], 0)
        self.assertEqual(sum(cycles), s.cycles - c0)
        s.profile(0, 0)
        self.assertEqual(len(s.profile_counts()[0]), 0)
        with self.assertRaises(sim.SimulatorError):
            s.profile(1, 2)

    def test_watch_and_reverse(self):
        s = self.s
        s.break_at("AFTER", condition=lambda m: m.r[4] == 16)
        s.cont(10000)
        n = s.instructions
        s.step_over()
        s.step()
        s.reverse_step()
        s.reverse_step()
        self.assertEqual(s.instructions, n)
        s.cont(5)
        s.delete(1)  # the breakpoint at AFTER would be hit first
        s.watch(0xFC40, "write")
        stop = s.reverse_continue()
        self.assertEqual(stop.reason, "watchpoint")
        self.assertEqual(stop.access[0], "write")
        self.assertEqual(stop.access[3], s.read16(0xFC40))

    def test_bit_watch(self):
        s = self.s
        s.watch("PSW.Z", "change")
        stop = s.cont(10000)
        self.assertEqual(stop.reason, "watchpoint")

    def test_snapshots_and_memory(self):
        s = self.s
        s.cont(50)
        snap = s.save()
        r4 = s.r[4]
        s.cont(50)
        s.load(snap)
        self.assertEqual(s.r[4], r4)
        self.assertEqual(s.instructions, snap.instructions)
        s.write(0xFC60, b"\x12\x34")
        self.assertEqual(s.read16(0xFC60), 0x3412)
        self.assertEqual(s.describe(0xFC60), "IRAM")
        self.assertEqual(s.sfr["CP"], 0xFC00)

    def test_block_writes(self):
        s = self.s
        s.cont(10)
        snap = s.save()
        rom = s.read(0x0000, 0x40)
        # blocks into the ROM image and RAM are fast: the decode cache is
        # cleared once per block, the image copied once per snapshot
        t = time.perf_counter()
        for _ in range(64):
            s.write(0x0000, bytes(range(0x40)))
        s.write(0xF600, bytes(0x800))
        self.assertLess(time.perf_counter() - t, 0.5)
        self.assertEqual(s.read(0x0010, 4), b"\x10\x11\x12\x13")
        s.load(snap)
        self.assertEqual(s.read(0x0000, 0x40), rom)
        # code written in a block runs as written, not from the decode cache
        s.pc = 0
        s.step()
        s.pc = 0
        s.write(0x0000, bytes.fromhex("e6f43412"))  # MOV R4, #1234H
        s.step()
        self.assertEqual(s.r[4], 0x1234)
        # and after a snapshot is loaded, as the snapshot has it
        s.pc = 0
        s.step()
        s.load(snap)
        s.pc = 0
        s.r[4] = 0
        s.step()
        self.assertNotEqual(s.r[4], 0x1234)
        # a small write or a load costs about what it copies: dropping the
        # decode cache is not a pass over it (it was about 0.4 ms each)
        t = time.perf_counter()
        for _ in range(2000):
            s.write(0xFC60, b"\0\0")
            s.load(snap)
        self.assertLess(time.perf_counter() - t, 0.4)

    def test_writes_keep_other_code_decoded(self):
        s = self.s
        s.pc = 0
        s.step()
        # a write that only overlaps the second word of the cached 4-byte
        # instruction at 0 still drops it
        s.pc = 0
        s.write(0x0000, bytes.fromhex("e6f40000"))  # MOV R4, #0
        s.step()
        s.pc = 0
        s.write(0x0002, b"\x78\x56")
        s.step()
        self.assertEqual(s.r[4], 0x5678)
        # a data write elsewhere leaves it cached and correct
        s.pc = 0
        s.write(0xF600, bytes(0x100))
        s.write(0x8000, bytes(0x10))
        s.step()
        self.assertEqual(s.r[4], 0x5678)

    def test_block_access_matches_bytes(self):
        # reads and writes of blocks resolve the device once per run; they
        # must see what byte accesses see, across every region's edges
        import random
        rng = random.Random(1)
        for board in ("5wy19", "c167cs"):
            s = sim.Simulator(bytes(rng.getrandbits(8) for _ in range(0x2000)), board=board)
            try:
                s.cont(20)
                for lo in (0x0000, 0x7F00, 0xBF00, 0xDF00, 0xE700, 0xEF00, 0xF100, 0xF5F0, 0xFDF0, 0xFFF0,
                           0x8000, 0x9FFC0, 0x1FF00, 0xFFFF00):
                    n = 0x300
                    block = s.read(lo, n)
                    self.assertEqual(block, bytes(s.read(lo + i, 1)[0] for i in range(n)), hex(lo))
                    data = bytes(rng.getrandbits(8) for _ in range(n))
                    t = sim.Simulator(bytes(0x2000), board=board)
                    t.load(s.save())
                    s.write(lo, data)
                    for i in range(n):
                        t.write(lo + i, data[i:i + 1])
                    self.assertEqual(s.read(lo - 0x10, n + 0x20), t.read(lo - 0x10, n + 0x20), hex(lo))
                    t.close()
            finally:
                s.close()

    def test_registers_in_one_call(self):
        s = self.s
        s.cont(30)
        self.assertEqual(s.r.all(), [s.r[i] for i in range(16)])
        self.assertEqual(list(s.r), s.r.all())
        self.assertEqual(s.sfr.many(["CP", "PSW", 0xFE10]), [s.sfr["CP"], s.sfr["PSW"], s.sfr[0xFE10]])
        self.assertEqual(s.sfr.many([]), [])
        self.assertEqual(s.read(0xFC00, 0), b"")
        s.write(0xFC60, b"")

    def test_timer_from_the_debugger(self):
        # T01CON set from the debugger starts and stops T0/T1 as a CPU write
        # does, and sfr["T1"] / read(0FE52H) show the count an instruction
        # reads (opengk-custom-firmware compiler issue 40).
        s = self.s
        s.cont(10)
        s.sfr["T01CON"] = 0x4000          # T1R: T1 runs, prescaler 8
        s.cont(400)
        t = s.sfr["T1"]
        self.assertGreater(t, 0)
        self.assertEqual(s.read16(0xFE52), t)
        s.sfr["T01CON"] = 0               # stopped
        held = s.sfr["T1"]
        s.cont(400)
        self.assertEqual(s.sfr["T1"], held)
        pc = s.pc
        s.write(0xF600, bytes.fromhex("F2F052FE"))  # MOV R0, T1
        s.pc = 0xF600
        s.step()
        self.assertEqual(s.r[0], held)
        s.pc = pc
        s.sfr["T1"] = 0x1234              # a count written is held
        self.assertEqual(s.sfr["T1"], 0x1234)

    def test_gpt2_timer_from_the_debugger(self):
        # The same for GPT2: sfr["T6"] is the count MOV R0, T6 reads, and
        # T6CON set from the debugger starts and stops T6.
        s = self.s
        s.cont(10)
        s.sfr["T6CON"] = 0x0040           # T6R: T6 counts up, fCPU / 4
        s.cont(400)
        t = s.sfr["T6"]
        self.assertGreater(t, 0)
        self.assertEqual(s.read16(0xFE48), t)
        s.sfr["T6CON"] = 0                # stopped
        held = s.sfr["T6"]
        s.cont(400)
        self.assertEqual(s.sfr["T6"], held)
        pc = s.pc
        s.write(0xF600, bytes.fromhex("F2F048FE"))  # MOV R0, T6
        s.pc = 0xF600
        s.step()
        self.assertEqual(s.r[0], held)
        s.pc = pc
        s.sfr["T6"] = 0x1234              # a count written is held
        self.assertEqual(s.sfr["T6"], 0x1234)

    def test_python_device(self):
        s = self.s
        writes = []
        s.attach(1, read=lambda a: 0x5A if a == 0xA000 else 0xA5, write=lambda a, v: writes.append((a, v)), name="probe")
        s.sfr["ADDRSEL1"] = 0x00A0  # 4 KB at 0A000H
        s.sfr["BUSCON1"] = 0x0400  # BUSACT1
        self.assertEqual(s.describe(0xA000), "CS1:probe")
        s.break_at("SUB1")
        s.cont(1000)
        s.step()
        self.assertEqual(s.r[5], 0xA55A)

    def test_python_device_without_peek(self):
        # Debugger accesses must not reach read/write (they may have side
        # effects): reads give 0FFH, writes are dropped.
        s = self.s
        calls = []
        s.attach(1, read=lambda a: calls.append(("r", a)) or 0x5A,
                 write=lambda a, v: calls.append(("w", a, v)), name="fifo")
        s.sfr["ADDRSEL1"] = 0x00A0  # 4 KB at 0A000H
        s.sfr["BUSCON1"] = 0x0400  # BUSACT1
        self.assertEqual(s.read(0xA000, 2), b"\xff\xff")
        s.write(0xA000, b"\x12")
        self.assertEqual(calls, [])

    def test_python_device_peek_poke(self):
        # A RAM in Python: debugger reads and writes reach it, and code runs
        # from it (instruction fetch is a peek).
        s = self.s
        mem = bytearray(0x1000)
        rd = lambda a: mem[a & 0xFFF]
        wr = lambda a, v: mem.__setitem__(a & 0xFFF, v)
        s.attach(1, read=rd, write=wr, peek=rd, poke=wr, name="ram")
        s.sfr["ADDRSEL1"] = 0x00A0  # 4 KB at 0A000H
        s.sfr["BUSCON1"] = 0x0400  # BUSACT1
        s.write(0xA000, bytes.fromhex("e6f43412"))  # MOV R4, #1234H
        self.assertEqual(mem[:4], bytes.fromhex("e6f43412"))
        self.assertEqual(s.read(0xA000, 4), bytes.fromhex("e6f43412"))
        s.pc = 0xA000
        s.step()
        self.assertEqual(s.r[4], 0x1234)
        self.assertEqual(s.pc, 0xA004)
        # A changed instruction is fetched again after a debugger write.
        s.write(0xA000, bytes.fromhex("e6f47856"))  # MOV R4, #5678H
        s.pc = 0xA000
        s.step()
        self.assertEqual(s.r[4], 0x5678)

    def test_unmodelled(self):
        s = self.s
        s.cont(100)
        # 0A000H is in the CS0 window, which holds the ROM: reads are fine.
        self.assertEqual(s.unmodelled, [])
        s.write16(0xFC70, 0)
        s.pc = 0  # rerun from the start with a peripheral access patched in
        s.write(0x0000, bytes.fromhex("f2f440fe"))  # MOV R4, T2 (GPT1: not modelled)
        s.step()
        self.assertEqual([u.what for u in s.unmodelled], ["SFR T2 (00FE40H)"])

    def test_disassemble_at_pc(self):
        s = self.s
        out = s.disassemble(0, 3)
        self.assertEqual(out[0].text, "DISWDT")
        self.assertEqual(out[1].text, "EINIT")



if __name__ == "__main__":
    unittest.main()
