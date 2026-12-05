# SPDX-License-Identifier: MIT
"""C compiled by the C166 LLVM back end, run in the simulator.

Needs clang from the openc166-llvm fork: the OPENC166_CLANG environment
variable, or ../openc166-llvm/build/bin/clang next to this repository.
The tests are skipped when it is not there.

Each test compiles C to A166 assembly, links it with openc166 and calls
functions in the simulator with the TASKING calling convention: arguments
in R12-R15 (then the user stack), the result in R4 (R4:R5 for 32 bits),
the user stack in R0, the return address on the system stack.
"""

import math
import os
import random
import re
import struct
import subprocess
import tempfile
import unittest

import openc166
from openc166 import sim

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
RUNTIME = os.path.join(ROOT, "runtime")


def _find_clang():
    path = os.environ.get("OPENC166_CLANG")
    if path:
        return path
    path = os.path.join(os.path.dirname(ROOT), "openc166-llvm", "build", "bin", "clang")
    return path if os.path.exists(path) else None


CLANG = _find_clang()

# Code and constants in the ROM image; data, the user stack and the system
# stack in the C167's internal RAM (0F600H..0FDFFH, register bank at 0FC00H).
ROM = (0x1000, 0x7FFF)
RAM = (0xF600, 0xF9FF)
USER_STACK = 0xFB00
HALT = 0x0100

HARNESS = """$CASE
HALT_PR SECTION CODE AT 0100H
        PUBLIC  __halt
__halt: NOP
        JMP     cc_UC, __halt
HALT_PR ENDS
        END
"""


def compile_c(source, opt="-O2", name="test.c"):
    with tempfile.TemporaryDirectory() as tmp:
        c_path = os.path.join(tmp, name)
        with open(c_path, "w") as f:
            f.write(source)
        out = subprocess.run(
            [CLANG, "--target=c166", *opt.split(), "-S", "-o", "-", name],
            capture_output=True,
            text=True,
            cwd=tmp,
            # The C library's headers, from this tree's runtime.
            env={**os.environ, "OPENC166_RUNTIME": RUNTIME},
        )
        if out.returncode != 0:
            raise AssertionError("clang failed:\n" + out.stderr)
        return out.stdout


class Program:
    """C modules linked with openc166 and loaded into a simulated C167."""

    def __init__(self, sources, opt="-O2", startup=False, classes=None, image=None, board="c167",
                 sections=None, tiny=False, model="small", reserve=(), asm=(), dpps=None):
        if tiny:
            model = "tiny"
        # The harness module matches the model: $SEGMENTED but in tiny.
        harness = HARNESS if model == "tiny" else HARNESS.replace("$CASE\n", "$CASE\n$SEGMENTED\n", 1)
        modules = [("harness.a66", harness)]
        # The runtime of the model (as the driver picks it): <model>/lib and
        # <model>/cstart.a66, or small's.
        runtime = RUNTIME if model == "small" else os.path.join(RUNTIME, model)
        if startup:
            start = os.path.join(runtime, "cstart.a66")
            if not os.path.exists(start):
                start = os.path.join(RUNTIME, "cstart.a66")
            with open(start) as f:
                modules.append(("cstart.a66", f.read()))
        self.tiny = model == "tiny"
        self.far_code = model in ("small", "large", "huge")
        if model != "small":
            opt += " -mabi=" + model
        for i, src in enumerate(sources):
            modules.append((f"m{i}.a66", compile_c(src, opt, name=f"m{i}.c")))
        # Hand-written modules, linked with the C ones.
        for i, src in enumerate(asm):
            modules.append((f"a{i}.a66", src))
        self.asm = modules
        self.board = board
        self.result = openc166.assemble_many(
            modules,
            classes=classes or {"CPROGRAM": [ROM], "CNEARROM": [ROM], "CNEAR": [RAM]},
            sections=sections,
            reserve=reserve,
            libraries=[os.path.join(runtime, "lib")],
            dpps=dpps,
        )
        self.dpps = dpps
        if not self.result.ok:
            listing = "\n".join(str(e) for e in self.result.errors)
            raise AssertionError("openc166 failed:\n" + listing + "\n" + modules[-1][1])
        # Without an image, the program is the ROM. With one (a flash image),
        # what lies in the internal RAM is loaded as a loader would, the
        # rest goes into the image as if flashed.
        rom = bytearray(image if image is not None else b"\xff" * 0x8000)
        self.loaded = []
        for chunk in self.result.chunks:
            if image is not None and 0xF000 <= chunk.address < 0x10000:
                self.loaded.append(chunk)
            else:
                assert chunk.end <= len(rom), "outside the image"
                rom[chunk.address : chunk.end] = chunk.data
        self.rom = bytes(rom)
        self.sections = self.result.sections

    def simulator(self):
        s = sim.Simulator(self.rom, board=self.board)
        # The DPPs the program was linked for, as its startup would set them.
        for n, page in enumerate(self.dpps or ()):
            s.sfr["DPP%d" % n] = page
        for chunk in self.loaded:
            s.write(chunk.address, chunk.data)
        return s

    def address(self, name):
        return self.result.symbol(name).value

    def init_variables(self, s):
        """What cstart.a66 does before main: initial values from ROM to RAM,
        zero for the rest."""
        data = self.sections.get("C166_DATA")
        init = self.sections.get("C166_DATA_INIT")
        if data and data.size:
            s.write(data.address, self.rom[init.address : init.address + data.size])
        for name in ("C166_BSS", "C166_BITWORD"):
            sec = self.sections.get(name)
            if sec and sec.size:
                s.write(sec.address, bytes(sec.size))

    def call(self, name, *args, max_instructions=200000):
        """Calls a C function with 16-bit arguments, placed as TASKING
        places them (see place()); returns R4, R5 and the simulator."""
        regs, stack = place([[a] for a in args])
        return self.call_placed(name, regs, stack, max_instructions)

    def call_placed(self, name, regs, stack, max_instructions=200000):
        s = self.simulator()
        self.init_variables(s)
        for reg, v in zip((12, 13, 14, 15), regs):
            s.r[reg] = v & 0xFFFF
        r0 = USER_STACK - 2 * len(stack)
        for i, v in enumerate(stack):
            s.write16(r0 + 2 * i, v & 0xFFFF)
        s.r[0] = r0
        push_return(s, far=self.far_code)
        s.break_at(HALT)
        s.pc = self.address(name if name.startswith("_") else "_" + name)
        stop = s.cont(max_instructions)
        if s.pc != HALT:
            raise AssertionError(f"{name} did not return: {stop}, pc={s.pc:06X}")
        if s.r[0] != r0:
            raise AssertionError(f"{name} left R0 at {s.r[0]:04X}, not {r0:04X}")
        return s.r[4], s.r[5], s


def push_return(s, far=True):
    """The return address a CALLS (far, the small model) or CALLA (near,
    the tiny model) would leave on the system stack: back to HALT."""
    if far:
        sp = s.sfr["SP"] - 4
        s.write16(sp, HALT)  # IP, popped first by RETS
        s.write16(sp + 2, 0)  # CSP
    else:
        sp = s.sfr["SP"] - 2
        s.write16(sp, HALT)
    s.sfr["SP"] = sp


def place(args):
    """TASKING C166 Classic: arguments (lists of words, low word first) go
    in R12-R15 while they fit; one that does not fit goes on the stack, and
    so does everything after it."""
    regs, stack = [], []
    for words in args:
        if stack or len(regs) + len(words) > 4:
            stack += words
        else:
            regs += words
    return regs, stack


def signed16(v):
    return v - 0x10000 if v & 0x8000 else v


def signed32(v):
    return v - 0x100000000 if v & 0x80000000 else v


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class CompiledCodeTest(unittest.TestCase):
    """The same programs at -O0 (everything through the stack) and -O2."""

    SOURCE = r"""
int g;
int table[5] = {3, 1, 4, 1, 5};
unsigned char bytes[4] = {0x80, 0x7f, 0x01, 0xff};
static int counter;

int add(int a, int b) { return a + b; }
int sub(int a, int b) { return a - b; }
int max(int a, int b) { return a > b ? a : b; }
unsigned umax(unsigned a, unsigned b) { return a > b ? a : b; }
int five(int a, int b, int c, int d, int e) { return a * 10000 + e; }
int six(int a, int b, int c, int d, int e, int f) { return e - f; }
int call_five(void) { return five(1, 2, 3, 4, 5) + six(0, 0, 0, 0, 9, 4); }
int sum_table(void) { int s = 0; for (int i = 0; i < 5; i++) s += table[i]; return s; }
int byte_u(int i) { return bytes[i]; }
int byte_s(int i) { return (signed char)bytes[i]; }
void set_byte(int i, int v) { bytes[i] = v; }
int bump(void) { g += 2; return ++counter; }
int mul(int a, int b) { return a * b; }
int sdiv(int a, int b) { return a / b; }
int smod(int a, int b) { return a % b; }
unsigned udiv(unsigned a, unsigned b) { return a / b; }
unsigned umod(unsigned a, unsigned b) { return a % b; }
int shl(int a, int n) { return a << n; }
int sar(int a, int n) { return a >> n; }
unsigned shr(unsigned a, int n) { return a >> n; }
int fib(int n) { return n < 2 ? n : fib(n - 1) + fib(n - 2); }
int local_array(int n) {
  int a[8];
  for (int i = 0; i < 8; i++) a[i] = i * n;
  int s = 0;
  for (int i = 0; i < 8; i++) s += a[i];
  return s;
}
int classify(int x) {
  switch (x) {
  case 0: return 100; case 1: return 200; case 2: return 300;
  case 3: return 400; case 4: return 500; case 5: return 600;
  default: return -1;
  }
}
int pressure(int a, int b, int c, int d) {
  int x = mul(a, b), y = mul(c, d), z = mul(x, y);
  return x + y + z + a + b + c + d;
}
"""

    def check(self, opt):
        p = Program([self.SOURCE], opt)
        r = lambda name, *args: p.call(name, *args)[0]
        self.assertEqual(r("add", 3, 4), 7)
        self.assertEqual(r("add", 0xFFFF, 1), 0)
        self.assertEqual(signed16(r("sub", 3, 5)), -2)
        self.assertEqual(signed16(r("max", -5, 3)), 3)
        self.assertEqual(signed16(r("max", 7, -3)), 7)
        self.assertEqual(r("umax", 0xFFFF, 3), 0xFFFF)
        self.assertEqual(r("five", 1, 2, 3, 4, 5), 10005)
        self.assertEqual(r("six", 0, 0, 0, 0, 9, 4), 5)
        self.assertEqual(r("call_five"), 10010)
        self.assertEqual(r("sum_table"), 14)
        self.assertEqual(r("byte_u", 0), 0x80)
        self.assertEqual(signed16(r("byte_s", 0)), -128)
        self.assertEqual(r("byte_s", 1), 0x7F)
        _, _, s = p.call("set_byte", 2, 0x1234)
        self.assertEqual(s.read(p.address("_bytes") + 2, 2), b"\x34\xff")
        _, _, s = p.call("bump")
        self.assertEqual(s.read16(p.address("_g")), 2)
        self.assertEqual(r("mul", 300, 7), 2100)
        self.assertEqual(signed16(r("mul", -3, 7)), -21)
        self.assertEqual(signed16(r("sdiv", -100, 7)), -14)
        self.assertEqual(signed16(r("smod", -100, 7)), -2)
        self.assertEqual(r("udiv", 60000, 7), 8571)
        self.assertEqual(r("umod", 60000, 7), 3)
        self.assertEqual(r("shl", 3, 4), 48)
        self.assertEqual(signed16(r("sar", -64, 3)), -8)
        self.assertEqual(r("shr", 0x8000, 15), 1)
        self.assertEqual(r("fib", 10), 55)
        self.assertEqual(r("local_array", 3), 84)
        self.assertEqual(r("classify", 4), 500)
        self.assertEqual(signed16(r("classify", 9)), -1)
        self.assertEqual(r("pressure", 1, 2, 3, 4), 2 + 12 + 24 + 10)

    def test_O0(self):
        self.check("-O0")

    def test_O2(self):
        self.check("-O2")

    def test_two_modules(self):
        p = Program(
            [
                "extern int scale; int twice(int x); int api(int x) { return twice(x) * scale; }",
                "int scale = 3; int twice(int x) { return x + x; }",
            ]
        )
        self.assertEqual(p.call("api", 7)[0], 42)

    def test_callee_saved_registers_survive(self):
        # R6-R9 belong to the caller: a function that uses them must give
        # them back.
        p = Program([CompiledCodeTest.SOURCE])
        s = p.simulator()
        p.init_variables(s)
        for reg, v in ((6, 0x6666), (7, 0x7777), (8, 0x8888), (9, 0x9999)):
            s.r[reg] = v
        s.r[0] = USER_STACK
        s.r[12], s.r[13], s.r[14], s.r[15] = 1, 2, 3, 4
        push_return(s)
        s.break_at(HALT)
        s.pc = p.address("_pressure")
        s.cont(100000)
        self.assertEqual(s.pc, HALT)
        self.assertEqual([s.r[i] for i in (6, 7, 8, 9)], [0x6666, 0x7777, 0x8888, 0x9999])
        self.assertEqual(s.r[0], USER_STACK)

    def test_line_markers_map_code_to_c(self):
        asm = compile_c("int f(int a)\n{\n  return a * 3;\n}\n", "-g")
        self.assertIn('# 3 "test.c"', asm)
        result = openc166.assemble_many([("t.a66", asm)])
        self.assertTrue(result.ok, result.errors)
        info = result.debug_info()
        sources = {
            (info["files"][l["source"]["file"]], l["source"]["line"])
            for l in info["lines"]
            if "source" in l
        }
        self.assertEqual(sources, {("test.c", 3)})


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class LongTest(unittest.TestCase):
    """32-bit arithmetic: inline ADD/ADDC and MUL, runtime division and
    shifts. A long argument takes two registers, low word first; the
    result is in R4 (low) and R5 (high)."""

    SOURCE = r"""
long add(long a, long b) { return a + b; }
long sub(long a, long b) { return a - b; }
long mul(long a, long b) { return a * b; }
long sdiv(long a, long b) { return a / b; }
long smod(long a, long b) { return a % b; }
unsigned long udiv(unsigned long a, unsigned long b) { return a / b; }
unsigned long umod(unsigned long a, unsigned long b) { return a % b; }
long shl(long a, int n) { return a << n; }
long sar(long a, int n) { return a >> n; }
unsigned long shr(unsigned long a, int n) { return a >> n; }
int lt(long a, long b) { return a < b; }
int ult(unsigned long a, unsigned long b) { return a < b; }
long widen(int a, unsigned b) { return (long)a * 1000 + b; }
long after_three(int a, int b, int c, long l) { return l + c; }
unsigned long sum(const unsigned long *p, int n) {
  unsigned long s = 0;
  while (n--) s += *p++;
  return s;
}
const unsigned long table[3] = {100000, 200000, 4000000000u};
unsigned long sum_table(void) { return sum(table, 3); }
"""

    def check(self, opt):
        p = Program([self.SOURCE], opt)

        def r(name, *args):
            words = []
            for a in args:
                if isinstance(a, tuple):  # a long: (value,)
                    v = a[0] & 0xFFFFFFFF
                    words.append([v & 0xFFFF, v >> 16])
                else:
                    words.append([a])
            lo, hi, _ = p.call_placed(name, *place(words))
            return signed32(lo | hi << 16)

        L = lambda v: (v,)
        self.assertEqual(r("add", L(70000), L(70000)), 140000)
        self.assertEqual(r("add", L(0xFFFF), L(1)), 0x10000)
        self.assertEqual(r("sub", L(0x10000), L(1)), 0xFFFF)
        self.assertEqual(r("sub", L(5), L(7)), -2)
        self.assertEqual(r("mul", L(1234), L(5678)), 1234 * 5678)
        self.assertEqual(r("mul", L(-300000), L(7)), -2100000)
        self.assertEqual(r("sdiv", L(-1000000), L(7)), -142857)
        self.assertEqual(r("smod", L(-1000000), L(7)), -1)
        self.assertEqual(r("udiv", L(4000000000), L(3)) & 0xFFFFFFFF, 1333333333)
        self.assertEqual(r("umod", L(4000000000), L(7)), 4000000000 % 7)
        self.assertEqual(r("shl", L(3), 20), 3 << 20)
        self.assertEqual(r("sar", L(-1000000), 9), -1000000 >> 9)
        self.assertEqual(r("shr", L(0x80000000), 31), 1)
        self.assertEqual(r("lt", L(-1), L(1)) & 0xFFFF, 1)
        self.assertEqual(r("lt", L(0x10000), L(0xFFFF)) & 0xFFFF, 0)
        self.assertEqual(r("ult", L(-1), L(1)) & 0xFFFF, 0)
        self.assertEqual(r("widen", 0xFFFF, 7), -993)
        # TASKING: a long that would start in R15 goes on the stack.
        self.assertEqual(r("after_three", 1, 2, 3, L(100000)), 100003)
        self.assertEqual(r("sum_table") & 0xFFFFFFFF, 4000300000)

    def test_O0(self):
        self.check("-O0")

    def test_O2(self):
        self.check("-O2")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class RuntimeDivisionTest(unittest.TestCase):
    """32-bit division and remainder in the runtime (__udivsi3, __umodsi3,
    __divsi3, __modsi3): a divisor below 10000H takes the hardware divider
    (DIVU, then DIVLU), any other divisor and 0 the shift and subtract
    loop. Results as C's: truncated toward zero, the remainder with the
    dividend's sign; x / 0 gives 0FFFFFFFFH and x % 0 gives x, as before."""

    SOURCE = r"""
long sdiv(long a, long b) { return a / b; }
long smod(long a, long b) { return a % b; }
unsigned long udiv(unsigned long a, unsigned long b) { return a / b; }
unsigned long umod(unsigned long a, unsigned long b) { return a % b; }
"""

    UNSIGNED = [
        (0, 1), (1, 1), (0xFFFFFFFF, 1), (0xFFFFFFFF, 0xFFFF), (0xFFFFFFFF, 0x10000),
        (0xFFFFFFFF, 0x10001), (0xFFFFFFFF, 0xFFFFFFFF), (5, 7), (0x1234, 0x5678),
        (0x0000FFFF, 0xFFFF), (0x00012345, 0x2), (0x0001FFFF, 0xFFFF),
        (0x7FFF0000, 0x8000), (0x8000_0000, 3), (4000000000, 3), (4000000000, 7),
        (123456789, 1000), (0xFFFE0001, 0xFFFF), (0x00010000, 0x10000),
        (0xDEADBEEF, 0x00ABCDEF), (0xDEADBEEF, 0x0000BEEF),
    ]
    SIGNED = [
        (-1000000, 7), (1000000, -7), (-1000000, -7), (-7, 2), (7, -2), (-1, 0x10000),
        (-0x80000000, 1), (-0x80000000, 2), (-0x80000000, -2), (0x7FFFFFFF, -1),
        (-123456789, 1000), (-123456789, -100000), (0x12345678, -0x1234),
    ]

    @staticmethod
    def c_div(a, b):
        q = abs(a) // abs(b)
        return q if (a < 0) == (b < 0) else -q

    def check(self, opt):
        p = Program([self.SOURCE], opt)

        def r(name, a, b):
            words = [[a & 0xFFFF, (a >> 16) & 0xFFFF], [b & 0xFFFF, (b >> 16) & 0xFFFF]]
            lo, hi, s = p.call_placed(name, *place(words))
            return (lo | hi << 16), s.instructions

        rng = random.Random(166)
        unsigned = list(self.UNSIGNED)
        for _ in range(200):  # the hardware path, then the loop
            unsigned.append((rng.getrandbits(32), rng.randrange(1, 0x10000)))
            unsigned.append((rng.getrandbits(32), rng.randrange(0x10000, 1 << 32)))
        for a, b in unsigned:
            with self.subTest(a=hex(a), b=hex(b)):
                self.assertEqual(r("udiv", a, b)[0], a // b)
                self.assertEqual(r("umod", a, b)[0], a % b)
        for a, b in self.SIGNED:
            with self.subTest(a=a, b=b):
                q = self.c_div(a, b)
                self.assertEqual(signed32(r("sdiv", a, b)[0]), signed32(q & 0xFFFFFFFF))
                self.assertEqual(signed32(r("smod", a, b)[0]), signed32((a - q * b) & 0xFFFFFFFF))
        # Division by zero keeps the loop's results.
        self.assertEqual(r("udiv", 0x12345678, 0)[0], 0xFFFFFFFF)
        self.assertEqual(r("umod", 0x12345678, 0)[0], 0x12345678)
        # The hardware divider takes a few instructions, the loop hundreds.
        fast = r("udiv", 4000000000, 3)[1]
        slow = r("udiv", 4000000000, 0x10003)[1]
        self.assertLess(fast, 60)
        self.assertGreater(slow, 5 * fast)

    def test_O0(self):
        self.check("-O0")

    def test_O2(self):
        self.check("-O2")

    def test_interrupt_saves_md(self):
        """The fast path uses MDL and MDH: an interrupt function that divides
        (and so calls the runtime) saves them and MDC around its work."""
        asm = compile_c(
            "unsigned long t, d, q;\n"
            "_interrupt(0x22) void isr(void) { q = t / d; }\n"
        )
        self.assertIn("CALLS\tSEG ___udivsi3", asm)
        self.assertIn("SCXT\tMDC, #0010H", asm)
        for reg in ("MDH", "MDL"):
            self.assertRegex(asm, r"PUSH\s+" + reg + r"|SCXT\s+" + reg)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class LongLongTest(unittest.TestCase):
    """64-bit integers: word arithmetic inline, multiplication and division
    in the runtime. The C code checks itself (inputs are volatile, so the
    compiler cannot work the answers out) and returns a bit per failure."""

    SOURCE = r"""
typedef long long s64;
typedef unsigned long long u64;
volatile s64 a = 123456789012345LL, b = -987654321LL, c = 7;
volatile u64 ua = 0xFEDCBA9876543210ULL, ub = 0x12345ULL;
volatile int n = 37;
s64 add(s64 x, s64 y) { return x + y; }
int test(void) {
  int fail = 0;
  if (add(a, b) != 123455801358024LL) fail |= 1 << 0;
  if (a - b != 123457776666666LL) fail |= 1 << 1;
  if (a * c != 864197523086415LL) fail |= 1 << 2;
  if (b * b != 975461057789971041LL) fail |= 1 << 3;
  if (a / b != -124999LL) fail |= 1 << 4;
  if (a % b != 986541666LL) fail |= 1 << 5;
  if (ua / ub != 0xE0004FA01C4DULL) fail |= 1 << 6;
  if (ua % ub != 0x10A4FULL) fail |= 1 << 7;
  if ((ua >> n) != 0x7F6E5D4ULL) fail |= 1 << 8;
  if ((a << n) != (s64)0xC1BBEF2000000000ULL) fail |= 1 << 9;
  if ((b >> 3) != -123456791LL) fail |= 1 << 10;
  if (!(b < a) || a < b) fail |= 1 << 11;
  if (!(ub < ua)) fail |= 1 << 12;
  if ((s64)(long)b * 3 != -2962962963LL) fail |= 1 << 13;
  return fail;
}
"""

    def check(self, opt):
        p = Program([self.SOURCE], opt)
        self.assertEqual(p.call("test", max_instructions=2000000)[0], 0)

    def test_O0(self):
        self.check("-O0")

    def test_Os(self):
        self.check("-Os")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class FloatTest(unittest.TestCase):
    """Soft float and soft double, from LLVM compiler-rt compiled for the
    C166 (runtime/lib). double is 64 bits, or 32 with -mdouble=32."""

    SOURCE = r"""
volatile float fa = 1.5f, fb = -2.25f, fq = 0.25f;
volatile double da = 1e10, db = 3.0, tiny = 1e-10;
volatile int i = -37;
volatile long l = 100000;
float fmul(float x, float y) { return x * y; }
int test(void) {
  int fail = 0;
  if (fmul(fa, fb) != -3.375f) fail |= 1 << 0;
  if (fa + fb != -0.75f) fail |= 1 << 1;
  if (fa / fq != 6.0f) fail |= 1 << 2;
  if (fa - fb != 3.75f) fail |= 1 << 3;
  if ((int)(fb * 10) != -22) fail |= 1 << 4;
  if ((long)(fa * 100000) != 150000) fail |= 1 << 5;
  if ((float)i != -37.0f) fail |= 1 << 6;
  if ((float)l / 4 != 25000.0f) fail |= 1 << 7;
  if (!(fb < fa) || fa < fb || fa == fb) fail |= 1 << 8;
  if (da * db != 3e10) fail |= 1 << 9;
  if ((long)(da / 1e5) != 100000) fail |= 1 << 10;
  if ((double)fa != 1.5) fail |= 1 << 11;
  if ((float)(db / 4) != 0.75f) fail |= 1 << 12;
#ifdef _DOUBLE_FP
  if (sizeof(double) != 8 || 1.0 + tiny == 1.0) fail |= 1 << 13;
  if ((long long)(da * db) != 30000000000LL) fail |= 1 << 14;
#else
  if (sizeof(double) != 4 || 1.0 + tiny != 1.0) fail |= 1 << 13;
#endif
  return fail;
}
"""

    def check(self, opt):
        p = Program([self.SOURCE], opt)
        self.assertEqual(p.call("test", max_instructions=5000000)[0], 0)

    def test_double_O0(self):
        self.check("-O0")

    def test_double_Os(self):
        self.check("-Os")

    def test_single_Os(self):
        self.check("-Os -mdouble=32")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class StartupTest(unittest.TestCase):
    """runtime/cstart.a66: initialised variables get their values, the
    others are cleared, main's result comes back in R4, and the caller's
    R0 is kept."""

    def test_variables_are_set_up_before_main(self):
        p = Program(
            [
                "int a = 1234; long big = 100000; char text[] = \"C166\";\n"
                "int zero; int zeros[4];\n"
                "int other(void);\n"
                "int main(void) {\n"
                "  if (zero || zeros[3]) return -1;\n"
                "  return a + (int)(big / 1000) + text[3] + other();\n"
                "}\n",
                "static int b = 7; int other(void) { return b; }\n",
            ],
            startup=True,
        )
        # RAM starts out as garbage; __cstart must set up every variable.
        s = p.simulator()
        s.write(RAM[0], b"\xA5" * (RAM[1] - RAM[0] + 1))
        push_return(s)
        s.r[0] = 0x1234
        s.break_at(HALT)
        s.pc = p.address("__cstart")
        s.cont(200000)
        self.assertEqual(s.pc, HALT)
        self.assertEqual(s.r[4], 1234 + 100 + ord("6") + 7)
        self.assertEqual(s.r[0], 0x1234)

    def test_struct_copy_uses_memcpy(self):
        p = Program(
            [
                "struct s { int v[20]; };\n"
                "int f(struct s *a, const struct s *b) { *a = *b; return a->v[19]; }\n"
                "struct s x, y = {{1, 2, 3, [19] = 77}};\n"
                "int main(void) { return f(&x, &y); }\n"
            ],
            startup=True,
        )
        self.assertIn("_memcpy", p.result.symbols)
        self.assertEqual(p.call("__cstart")[0], 77)


def crc16(data):
    """CRC-16 with polynomial 0A001H, as the 5WY19 boot block computes it."""
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class TaskingExtensionsTest(unittest.TestCase):
    """The TASKING keywords and intrinsics: SFRs and their bits by name,
    _bitword and _atbit, _at(), _interrupt() with its vector and frame."""

    def test_sfrs_bits_and_fixed_addresses(self):
        p = Program(
            [
                r"""
#include <reg167.h>
#include <c166.h>
_bitword flags;
_bit ready _atbit(flags, 2);
_sfrbit P2_13 _atbit(P2, 13);
const int magic[2] _at(0x6000) = {0x1234, 0x5678};
int fixedvar _at(0xFA80);

int test(int v) {
  DP2 = 0x00FF;
  P2 = v;
  _putbit(1, P2, 12);
  P2_13 = 1;
  _bfld(P2, 0x0F00, 0x0500);
  ready = 1;
  fixedvar = magic[1];
  int r = _getbit(P2, 12) + 2 * P2_13 + 4 * ready;
  if (_testset(ready))
    r += 1000;
  if (!_testclear(ready))
    r += 2000;
  return r + 8 * _getbit(flags, 2);
}
"""
            ]
        )
        lo, _, s = p.call("test", 0x0003)
        self.assertEqual(lo, 1 + 2 + 4 + 1000)  # _testclear saw it set; now clear
        self.assertEqual(s.sfr["DP2"], 0x00FF)
        self.assertEqual(s.sfr["P2"], 0x3503)  # bits 12, 13 set; 8..11 = 5
        self.assertEqual(s.read16(0xFA80), 0x5678)
        self.assertEqual(p.address("_magic"), 0x6000)
        self.assertTrue(0xFD00 <= p.address("_flags") < 0xFE00)
        self.assertEqual(s.read16(p.address("_flags")), 0)

    def test_bits_of_fixed_addresses(self):
        # Bytes and words of the bit-addressable RAM, tested and changed in
        # place (JB/JNB, BSET/BCLR/BMOVN on the word's bits).
        p = Program(
            [
                r"""
#include <c166.h>
#define B7A (*(volatile unsigned char *)0xFD7AU)
#define B7B (*(volatile unsigned char *)0xFD7BU)
#define W7A (*(volatile unsigned int *)0xFD7AU)
int test(int v) {
  int r = 0;
  W7A = v;
  if (B7A & 0x04) r |= 1;
  if (B7A & 0x02) r |= 2;
  if (B7B & 0x04) r |= 4;
  if (!(B7B & 0x01)) r |= 8;
  B7A &= ~0x01;
  B7A |= 0x80;
  B7B &= ~0x04;
  B7B |= 0x40;
  B7B ^= 0x01;
  if (_getbit(W7A, 14)) r |= 16;
  if (_getbit(W7A, 13)) r |= 32;
  _putbit(1, W7A, 3);
  return r;
}
"""
            ]
        )
        lo, _, s = p.call("test", 0x0405)
        self.assertEqual(lo, 1 + 4 + 8 + 16)
        self.assertEqual(s.read16(0xFD7A), 0x418C)
        asm = p.asm[-1][1]
        for text in ("JB\t0FD7AH.8", "BCLR\t0FD7AH.0", "BSET\t0FD7AH.14",
                     "BMOVN\t0FD7AH.8", "BSET\t0FD7AH.3"):
            self.assertIn(text, asm)

    def test_interrupt_function(self):
        p = Program(
            [
                r"""
#include <c166.h>
volatile int ticks;
int seen;
void _interrupt(0x22) isr(void) {
  ticks += 3;
  seen = ticks * 7 / 5;
}
int test(int a, int b) {
  int x = a * b;
  _int166(0x22);
  _int166(0x22);
  return x + a + b + ticks + seen;
}
"""
            ]
        )
        # The vector: JMPS to the function at 4 * 22H.
        vector = p.rom[0x88:0x8C]
        self.assertEqual(vector[0], 0xFA)
        self.assertEqual(vector[2] | vector[3] << 8, p.address("_isr"))
        lo, _, s = p.call("test", 3, 4)
        self.assertEqual(lo, 12 + 3 + 4 + 6 + 8)
        asm = p.asm[-1][1]
        self.assertIn("RETI", asm)
        self.assertIn("SCXT\tMDC, #0010H", asm)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class CarryOverflowTest(unittest.TestCase):
    """Carry, borrow and overflow tests and saturating arithmetic, which
    the compiler turns into a jump on C or V after the ADD or SUB (no 0/1
    value, no CMP), run on edge and random values against Python."""

    SRC = r"""
extern void g(void);
volatile int hits;
void g(void) { hits++; }
unsigned usat(unsigned a, unsigned b) { unsigned s = a + b; if (s < a) return 0xFFFF; return s; }
unsigned usubs(unsigned a, unsigned b) { return a > b ? a - b : 0; }
int ssat(int a, int b) { int r; if (__builtin_add_overflow(a, b, &r)) return r < 0 ? 32767 : -32768; return r; }
int ssubs(int a, int b) { int r; if (__builtin_sub_overflow(a, b, &r)) return r < 0 ? 32767 : -32768; return r; }
int sovf(int a, int b) { int r; if (__builtin_add_overflow(a, b, &r)) return 99; return r; }
int sovf_value(int a, int b) { int r; return __builtin_add_overflow(a, b, &r) * 2 + (r & 1); }
unsigned uo(unsigned a, unsigned b) { unsigned r; if (__builtin_sub_overflow(a, b, &r)) return 7; return r; }
int uaddbr(unsigned a, unsigned b) { unsigned r; if (__builtin_add_overflow(a, b, &r)) return 1; return 2; }
unsigned cp(unsigned a, unsigned b) { unsigned s = a + b; unsigned t = b; if (s < a) return t; return s; }
int call_unless_carry(unsigned flow, unsigned ofs) { hits = 0; unsigned sum = flow + ofs; if (sum < flow) return hits; g(); return hits; }
unsigned char usat8(unsigned char a, unsigned char b) { unsigned char s = a + b; return s < a ? 255 : s; }
unsigned long add32(unsigned long a, unsigned b) { return a + b; }
unsigned long sub32(unsigned long a, unsigned b) { return a - b; }
unsigned long usat32(unsigned long a, unsigned long b) { unsigned long s = a + b; return s < a ? 0xFFFFFFFFUL : s; }
unsigned long usub32(unsigned long a, unsigned long b) { return a > b ? a - b : 0; }
int ssat16b(int a, int b) { int s; if (__builtin_add_overflow(a, b, &s)) s = a < 0 ? -32768 : 32767; return s; }
long ssat32(long a, long b) { long s; if (__builtin_add_overflow(a, b, &s)) s = a < 0 ? (long)0x80000000UL : 0x7FFFFFFFL; return s; }
long ssub32(long a, long b) { long s; if (__builtin_sub_overflow(a, b, &s)) s = a < 0 ? (long)0x80000000UL : 0x7FFFFFFFL; return s; }
"""

    @staticmethod
    def s16(v):
        v &= 0xFFFF
        return v - 0x10000 if v & 0x8000 else v

    def values(self):
        import random
        rnd = random.Random(166)
        edge = [0, 1, 2, 0x7FFE, 0x7FFF, 0x8000, 0x8001, 0xFFFE, 0xFFFF, 0x1234]
        pairs = [(a, b) for a in edge for b in edge]
        pairs += [(rnd.randrange(0x10000), rnd.randrange(0x10000)) for _ in range(40)]
        return pairs

    def test_sixteen_bits(self):
        p = Program([self.SRC], opt="-Os")
        s16 = self.s16
        def clamp(v):
            return max(-32768, min(32767, v)) & 0xFFFF
        models = {
            "usat": lambda a, b: min(a + b, 0xFFFF),
            "usubs": lambda a, b: a - b if a > b else 0,
            "ssat": lambda a, b: clamp(s16(a) + s16(b)),
            "ssubs": lambda a, b: clamp(s16(a) - s16(b)),
            "sovf": lambda a, b: 99 if not -32768 <= s16(a) + s16(b) <= 32767 else (a + b) & 0xFFFF,
            "sovf_value": lambda a, b: (2 if not -32768 <= s16(a) + s16(b) <= 32767 else 0) + ((a + b) & 1),
            "uo": lambda a, b: 7 if a < b else a - b,
            "uaddbr": lambda a, b: 1 if a + b > 0xFFFF else 2,
            "cp": lambda a, b: b if a + b > 0xFFFF else a + b,
            "call_unless_carry": lambda a, b: 0 if a + b > 0xFFFF else 1,
            "usat8": lambda a, b: min((a & 0xFF) + (b & 0xFF), 255),
            "ssat16b": lambda a, b: clamp(s16(a) + s16(b)),
        }
        for name, model in models.items():
            for a, b in self.values():
                if name == "usat8":  # the caller extends char arguments
                    a, b = a & 0xFF, b & 0xFF
                lo, _, _ = p.call(name, a, b)
                if name == "usat8":
                    lo &= 0xFF
                self.assertEqual(lo, model(a, b) & 0xFFFF, f"{name}({a:#x}, {b:#x})")
        asm = p.asm[-1][1]
        # No compare left after the ADD of usat, and V for the signed ones.
        body = asm.split("_usat?F")[1].split("ENDP")[0]
        self.assertNotIn("CMP", body)
        self.assertIn("cc_NC", body)
        self.assertRegex(asm.split("_sovf?F")[1].split("ENDP")[0], r"JMP\tcc_N?V")

    def test_thirty_two_bits(self):
        import random
        rnd = random.Random(32)
        p = Program([self.SRC], opt="-Os")
        edge = [0, 1, 0xFFFF, 0x10000, 0x7FFFFFFF, 0x80000000, 0xFFFFFFFE, 0xFFFFFFFF]
        pairs = [(a, b) for a in edge for b in edge]
        pairs += [(rnd.randrange(1 << 32), rnd.randrange(1 << 32)) for _ in range(20)]
        M = 0xFFFFFFFF
        def s32(v):
            return v - (1 << 32) if v & 0x80000000 else v
        def clamp32(v):
            return max(-(1 << 31), min((1 << 31) - 1, v)) & M
        models = {
            "usat32": lambda a, b: min(a + b, M),
            "usub32": lambda a, b: a - b if a > b else 0,
            "ssat32": lambda a, b: clamp32(s32(a) + s32(b)),
            "ssub32": lambda a, b: clamp32(s32(a) - s32(b)),
        }
        for name, model in models.items():
            for a, b in pairs:
                regs, stack = place([[a & 0xFFFF, a >> 16], [b & 0xFFFF, b >> 16]])
                lo, hi, _ = p.call_placed(name, regs, stack)
                self.assertEqual(lo | hi << 16, model(a, b), f"{name}({a:#x}, {b:#x})")
        for a, b in pairs:
            b16 = b & 0xFFFF
            regs, stack = place([[a & 0xFFFF, a >> 16], [b16]])
            lo, hi, _ = p.call_placed("add32", regs, stack)
            self.assertEqual(lo | hi << 16, (a + b16) & M)
            lo, hi, _ = p.call_placed("sub32", regs, stack)
            self.assertEqual(lo | hi << 16, (a - b16) & M)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class MultiplyFlagsTest(unittest.TestCase):
    """A 16x16->32 multiply is one MUL/MULU, a zero test of the product
    jumps on the Z flag MULU sets (the halves read from MDH:MDL after the
    jump, or 0 where the product was zero), the 32-bit signed overflow is
    the V flag after ADDC/SUBC, and whether two bits differ is BCMP."""

    SRC = r"""
unsigned g;
unsigned long mul(unsigned a, unsigned b) { return (unsigned long)a * b; }
long smul(int a, int b) { return (long)a * b; }
unsigned mulhi_nz(unsigned a, unsigned b) { unsigned long p = (unsigned long)a * b; return p == 0 ? 7 : (unsigned)(p >> 16); }
unsigned interp(unsigned a, unsigned b, unsigned c) { unsigned long p = (unsigned long)a * b; g = 0; if (p) g = p / c; return (unsigned)(p >> 16) + g; }
unsigned mul_lo(unsigned a, unsigned b) { unsigned long p = (unsigned long)a * b; if (p) return (unsigned)p ^ (unsigned)(p >> 16); return (unsigned)p + 5; }
long smul_nz(int a, int b) { long p = (long)a * b; return p ? p : -1L; }
long sadd32(long a, long b) { long r; if (__builtin_add_overflow(a, b, &r)) return r < 0 ? 0x7FFFFFFFL : (long)0x80000000UL; return r; }
long ssub32(long a, long b) { long r; if (__builtin_sub_overflow(a, b, &r)) return r < 0 ? 0x7FFFFFFFL : (long)0x80000000UL; return r; }
int ovf32(long a, long b) { long r; return __builtin_add_overflow(a, b, &r); }
int bits87(int s) { return (s ^ (s >> 1)) & 0x80 ? 3 : 5; }
int bits107(unsigned s) { if ((s ^ (s << 3)) & 0x400) return 9; return 4; }
"""

    def test_multiply(self):
        import random
        rnd = random.Random(8)
        p = Program([self.SRC], opt="-O2")
        edge = [0, 1, 2, 3, 0x7FFF, 0x8000, 0xFFFF, 0x1234]
        pairs = [(a, b) for a in edge for b in edge]
        pairs += [(rnd.randrange(0x10000), rnd.randrange(0x10000)) for _ in range(30)]
        def s16(v):
            return v - 0x10000 if v & 0x8000 else v
        M = 0xFFFFFFFF
        for a, b in pairs:
            prod = a * b
            lo, hi, _ = p.call("mul", a, b)
            self.assertEqual(lo | hi << 16, prod, f"mul({a:#x}, {b:#x})")
            sp = (s16(a) * s16(b)) & M
            lo, hi, _ = p.call("smul", a, b)
            self.assertEqual(lo | hi << 16, sp, f"smul({a:#x}, {b:#x})")
            lo, hi, _ = p.call("smul_nz", a, b)
            self.assertEqual(lo | hi << 16, sp if sp else M, f"smul_nz({a:#x}, {b:#x})")
            lo, _, _ = p.call("mulhi_nz", a, b)
            self.assertEqual(lo, 7 if prod == 0 else prod >> 16, f"mulhi_nz({a:#x}, {b:#x})")
            lo, _, _ = p.call("mul_lo", a, b)
            want = ((prod & 0xFFFF) ^ (prod >> 16)) if prod else 5
            self.assertEqual(lo, want, f"mul_lo({a:#x}, {b:#x})")
            c = (b | 1) & 0xFFFF
            lo, _, _ = p.call("interp", a, b, c)
            q = (prod // c) & 0xFFFF if prod else 0
            self.assertEqual(lo, ((prod >> 16) + q) & 0xFFFF, f"interp({a:#x}, {b:#x}, {c:#x})")
        asm = p.asm[-1][1]
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        self.assertEqual(body("mul").count("MUL"), 1)
        self.assertEqual(body("smul").count("MUL"), 1)
        nz = body("mulhi_nz")
        self.assertNotIn("CMP", nz)
        self.assertNotIn("OR", nz)
        self.assertIn("JMP\tcc_EQ", nz)

    def test_overflow_and_bits(self):
        import random
        rnd = random.Random(9)
        p = Program([self.SRC], opt="-O2")
        edge = [0, 1, 0xFFFF, 0x10000, 0x7FFFFFFF, 0x80000000, 0xFFFFFFFE, 0xFFFFFFFF]
        pairs = [(a, b) for a in edge for b in edge]
        pairs += [(rnd.randrange(1 << 32), rnd.randrange(1 << 32)) for _ in range(20)]
        M = 0xFFFFFFFF
        def s32(v):
            return v - (1 << 32) if v & 0x80000000 else v
        def sat(v):
            if v > (1 << 31) - 1:
                return (1 << 31) - 1
            if v < -(1 << 31):
                return (1 << 31) & M
            return v & M
        for a, b in pairs:
            regs, stack = place([[a & 0xFFFF, a >> 16], [b & 0xFFFF, b >> 16]])
            lo, hi, _ = p.call_placed("sadd32", regs, stack)
            self.assertEqual(lo | hi << 16, sat(s32(a) + s32(b)), f"sadd32({a:#x}, {b:#x})")
            lo, hi, _ = p.call_placed("ssub32", regs, stack)
            self.assertEqual(lo | hi << 16, sat(s32(a) - s32(b)), f"ssub32({a:#x}, {b:#x})")
            lo, _, _ = p.call_placed("ovf32", regs, stack)
            r = s32(a) + s32(b)
            self.assertEqual(lo, int(not -(1 << 31) <= r < (1 << 31)), f"ovf32({a:#x}, {b:#x})")
        for v in list(range(0, 0x10000, 0x3F)) + [0x80, 0x100, 0x180, 0x7F, 0xFFFF]:
            lo, _, _ = p.call("bits87", v)
            self.assertEqual(lo, 3 if ((v >> 8) ^ (v >> 7)) & 1 else 5, f"bits87({v:#x})")
            lo, _, _ = p.call("bits107", v)
            self.assertEqual(lo, 9 if ((v >> 10) ^ (v >> 7)) & 1 else 4, f"bits107({v:#x})")
        asm = p.asm[-1][1]
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        add = body("sadd32")
        self.assertIn("ADDC", add)
        self.assertIn("JMP\tcc_NV", add)
        self.assertNotIn("XOR\tR13", add)
        self.assertIn("BCMP", body("bits87"))
        self.assertIn("BCMP", body("bits107"))


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class CompareTest(unittest.TestCase):
    """Compares with a word in memory (CMP Rn, mem), of bytes as bytes
    (CMPB, also with a byte in memory and after a call returning a char),
    a compare the block before has made reused, and CMP Rn, #0 left out
    after MOV Rn, MDH."""

    SRC = r"""
volatile unsigned char uc1, uc2;
volatile signed char sc1, sc2;
volatile unsigned w1, w2;
__attribute__((noinline)) unsigned char getb(unsigned x) { return x; }
int cw(unsigned a, unsigned b) { w1 = a; w2 = b; return w1 >= w2 ? 3 : 5; }
int cws(unsigned a, unsigned b) { w2 = b; if (w2 > a + 1) return 3; return 5; }
int cwsigned(int a, int b) { w2 = b; return a < (int)w2 ? 3 : 5; }
int cb(unsigned a, unsigned b) { uc1 = a; uc2 = b; if (uc1 < uc2) return 3; return 5; }
int cbs(unsigned a, unsigned b) { sc1 = a; sc2 = b; return sc1 < sc2 ? 3 : 5; }
int cbsge(unsigned a, unsigned b) { sc1 = a; sc2 = b; if (sc1 >= sc2) return 3; return 5; }
int cbcall(unsigned a, unsigned b) { uc2 = b; return getb(a) == uc2 ? 3 : 5; }
int cbcall_le(unsigned a, unsigned b) { uc2 = b; if (getb(a) <= uc2) return 3; return 5; }
int cbimm(unsigned a) { return getb(a) > 40 ? 3 : 5; }
int cbneg(unsigned a) { sc1 = a; return sc1 < -5 ? 3 : 5; }
int mixed(unsigned a, unsigned b) { sc1 = a; uc2 = b; return sc1 < uc2 ? 3 : 5; }
long three(unsigned a, unsigned b, long x) { if (a > b) return x + a; if (a == b) return 0x8000; return x - b; }
long sthree(int a, int b, long x) { if (a < b) return x + a; if (a == b) return 0x8000; return x - b; }
unsigned hi0(unsigned a, unsigned b, unsigned c) { unsigned long p = (unsigned long)a * b; if (p == 0) return c; unsigned hi = p >> 16; if (hi == 0) return c + 1; return c + ((unsigned)p >> 15) + hi; }
"""

    def test_compares(self):
        import random
        rnd = random.Random(10)
        edge = [0, 1, 2, 0x28, 0x29, 0x7F, 0x80, 0x81, 0xFA, 0xFB, 0xFF, 0x100, 0x17F, 0x7FFF, 0x8000, 0xFFFF]
        pairs = [(a, b) for a in edge for b in edge]
        pairs += [(rnd.randrange(0x10000), rnd.randrange(0x10000)) for _ in range(30)]
        def s8(v):
            v &= 0xFF
            return v - 0x100 if v & 0x80 else v
        def pick(c):
            return 3 if c else 5
        for opt in ("-O2", "-Os"):
            p = Program([self.SRC], opt=opt)
            for a, b in pairs:
                def check(name, want, *args):
                    lo, _, _ = p.call(name, *(args or (a, b)))
                    self.assertEqual(lo, want, f"{opt} {name}({', '.join(hex(x) for x in (args or (a, b)))})")
                check("cw", pick(a >= b))
                check("cws", pick(b > (a + 1) & 0xFFFF))
                check("cwsigned", pick(signed16(a) < signed16(b)))
                check("cb", pick(a & 0xFF < b & 0xFF))
                check("cbs", pick(s8(a) < s8(b)))
                check("cbsge", pick(s8(a) >= s8(b)))
                check("cbcall", pick(a & 0xFF == b & 0xFF))
                check("cbcall_le", pick(a & 0xFF <= b & 0xFF))
                check("cbimm", pick(a & 0xFF > 40), a)
                check("cbneg", pick(s8(a) < -5), a)
                check("mixed", pick(s8(a) < b & 0xFF))
                x = (a * 0x10007 + b) & 0xFFFFFFFF
                regs, stack = place([[a], [b], [x & 0xFFFF, x >> 16]])
                for name, gt in (("three", a > b), ("sthree", signed16(a) < signed16(b))):
                    lo, hi, _ = p.call_placed(name, regs, stack)
                    sa, sb = (signed16(a), signed16(b)) if name == "sthree" else (a, b)
                    want = (x + sa) & 0xFFFFFFFF if gt else 0x8000 if a == b else (x - sb) & 0xFFFFFFFF
                    self.assertEqual(lo | hi << 16, want, f"{opt} {name}({a:#x}, {b:#x}, {x:#x})")
                prod = a * b
                c = (a ^ b) & 0xFFFF
                want = c if prod == 0 else (c + 1) & 0xFFFF if prod >> 16 == 0 else (c + ((prod & 0xFFFF) >> 15) + (prod >> 16)) & 0xFFFF
                check("hi0", want, a, b, c)
            asm = p.asm[-1][1]
            def body(name):
                return asm.split(f"_{name}?F")[1].split("ENDP")[0]
            self.assertRegex(body("cw"), r"CMP\tR\d+, NOF _w2")
            self.assertRegex(body("cws"), r"CMP\tR\d+, NOF _w2")
            for name in ("cb", "cbs", "cbsge", "cbcall", "cbcall_le"):
                self.assertRegex(body(name), r"CMPB\tRL\d+, NOF _(uc|sc)2", f"{opt} {name}")
            self.assertRegex(body("cbimm"), r"CMPB\tRL\d+, #4[01]\n")
            self.assertNotIn("CMPB", body("mixed"))
            self.assertEqual(body("three").count("CMP"), 1, f"{opt} three")
            self.assertEqual(body("sthree").count("CMP"), 1, f"{opt} sthree")
            self.assertNotIn("CMP", body("hi0"), f"{opt} hi0")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class NearDataDppTest(unittest.TestCase):
    """Near data where the DPPs are not 0..3, as in the 5WY19 application
    (DPP0 = 24H, DPP1 = 28H, DPP2 = 25H, DPP3 = 3): constants in flash page
    25H, variables in page 3, both reached through the DPP that holds their
    page (NOF, openc166 --dpp)."""

    SRC = r"""
static const unsigned char tab[8] = {1, 2, 3, 4, 5, 6, 7, 8};
static const int wtab[3] = {1000, 2000, 3000};
int var = 7;
int bss;
int *pv = &var;
const unsigned char *pt = tab + 2;
const char *msg = "near";

unsigned char get(unsigned i) { return tab[i & 7]; }
int test(int i) {
  bss = wtab[i] + *pv;
  *pv += 1;
  return bss + *pt * 100 + msg[1] + get(i + 5) * 10000;
}
"""
    DPPS = (0x24, 0x28, 0x25, 3)
    CLASSES = {"CPROGRAM": [ROM], "CNEARROM": [(0x94000, 0x97FFF)], "CNEAR": [RAM]}

    def test_constants_in_another_page(self):
        p = Program([self.SRC], opt="-Os", classes=self.CLASSES, image=b"\xff" * 0x98000,
                    dpps=self.DPPS)
        # The constants went to page 25H, which DPP2 holds.
        self.assertEqual(p.address("_tab") >> 14, 0x25)
        lo, _, s = p.call("test", 1)
        self.assertEqual(lo, 2000 + 7 + 3 * 100 + ord("e") + 7 * 10000 & 0xFFFF)
        self.assertEqual(s.read16(p.address("_var")), 8)
        # A pointer to a constant in data is its near address: DPP2, 8000H on.
        self.assertEqual(s.read16(p.address("_pt")), 0x8000 | (p.address("_tab") + 2) & 0x3FFF)

    def test_page_no_dpp_holds_is_an_error(self):
        # Without --dpp (DPPn = n), page 25H is out of reach: an error, not
        # a silently wrong address.
        with self.assertRaisesRegex(AssertionError, "OC38"):
            Program([self.SRC], opt="-Os", classes=self.CLASSES, image=b"\xff" * 0x98000)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class RegisterBankTest(unittest.TestCase):
    """_using(bank): the interrupt function runs in a register bank of its
    own, as in TASKING (MOV DPP3:bank, R0; SCXT CP, #DPP3:bank ... POP CP),
    and the bank is a REGDEF that openc166 places. Functions in two modules
    that use the same name share one bank; _using(push) saves registers on
    the stack instead."""

    ISRS = r"""
#include <c166.h>
volatile int ticks;
long acc;
int helper(int x);
void _interrupt(0x22) _using(ISR_RB) isr(void) {
  int t[4], i;
  for (i = 0; i < 4; i++)
    t[i] = helper(ticks + i);
  ticks += 3;
  acc += (long)t[3] * t[1] / 7;
}
void _interrupt(0x24) _using(push) pushed(void) { ticks++; }
"""
    OTHER = r"""
#include <c166.h>
extern volatile int ticks;
extern long acc;
int helper(int x) { return x * 5 + 1; }
void _interrupt(0x23) _using(ISR_RB) other(void) { ticks <<= 1; }
int test(int a, int b) {
  int x = a * b, y = a - b, z = a ^ b, w = a + 7 * b;
  ticks = 0;  /* Program.call clears near variables only */
  acc = 0;
  _int166(0x22);
  _int166(0x23);
  _int166(0x24);
  _int166(0x22);
  return x + y + z + w + ticks;
}
"""

    def test_bank_switch(self):
        # CP is 0FC00H out of reset: keep that bank (the code's own) free.
        p = Program([self.ISRS, self.OTHER], reserve=[(0xFC00, 0xFC1F)])
        bank = p.sections["ISR_RB"].address
        self.assertTrue(0xFC20 <= bank < 0xFE00, hex(bank))
        self.assertEqual(p.sections["ISR_RB"].size, 32)  # calls: R0-R15
        lo, _, s = p.call("test", 9, 4)
        # ticks: 3, then *2 = 6, +1 = 7, +3 = 10.
        self.assertEqual(lo, 36 + 5 + (9 ^ 4) + 37 + 10)
        self.assertEqual(s.sfr["CP"], 0xFC00)
        # The interrupt worked in the bank, on the caller's user stack.
        self.assertNotEqual(s.read16(bank), 0)
        asm = p.asm[1][1]
        self.assertIn("MOV\tDPP3:ISR_RB, R0\n\tSCXT\tCP, #DPP3:ISR_RB", asm)
        self.assertIn("POP\tCP\n\tRETI", asm)
        self.assertIn("ISR_RB\tREGDEF\tR0-R15", asm)
        # The register-free isr in OTHER needs only a small bank, and the
        # instruction after SCXT CP may not use a GPR.
        other = p.asm[2][1]
        self.assertIn("ISR_RB\tREGDEF", other)
        self.assertIn("SCXT\tCP, #DPP3:ISR_RB\n\tNOP", other)
        acc = s.read16(p.address("_acc")) | s.read16(p.address("_acc") + 2) << 16
        # First isr: ticks 0 -> t = 1, 6, 11, 16: 16*6/7 = 13.
        # Second: ticks 7 -> t = 36, 41, 46, 51: 51*41/7 = 298.
        self.assertEqual(acc, 13 + 298)

    def test_models(self):
        for model in MODELS:
            with self.subTest(model=model):
                # Far variables in the internal RAM as well.
                p = Program([self.ISRS, self.OTHER], model=model,
                            reserve=[(0xFC00, 0xFC1F)],
                            classes={"CPROGRAM": [ROM], "CNEARROM": [ROM],
                                     "CNEAR": [(0xF600, 0xF7FF)],
                                     "CHUGE": [(0xF800, 0xF9FF)]})
                lo, _, s = p.call("test", 9, 4)
                self.assertEqual(lo, 36 + 5 + (9 ^ 4) + 37 + 10)
                self.assertEqual(s.sfr["CP"], 0xFC00)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class TaskingInterfaceTest(unittest.TestCase):
    """Calls between C and assembly written the way TASKING C166 Classic
    compiles (manual v8.9, sections 3.6 and 3.15, and the stock 5WY19
    firmware): a char result only in RL4, a bit result in USR0, a struct
    result in a block the caller reserves on the user stack above the stack
    arguments, with R4 pointing at it, and a fifth argument at [R0]."""

    ASM = r"""$CASE
$MOD167
$SEGMENTED
$INCLUDE(REG167.INC)
        PUBLIC  _tk_char, _tk_bit, _tk_struct, _tk_call_c
        EXTRN   _c_mk : FAR, _c_flag : FAR, _c_char : FAR
TK_PR   SECTION CODE WORD PUBLIC 'CPROGRAM'
; unsigned char tk_char(unsigned char a, unsigned char b): a + b, RH4 left
; as garbage.
_tk_char PROC   FAR
        MOV     R4, R12
        ADD     R4, R13
        MOVB    RH4, #0ABH
        RETS
_tk_char ENDP
; bit tk_bit(int x): x > 100 in USR0; R4 is not the result.
_tk_bit PROC    FAR
        MOV     R4, #5555H
        BCLR    USR0
        CMP     R12, #100
        JMPR    cc_SLE, ?TB1
        BSET    USR0
?TB1:   RETS
_tk_bit ENDP
; struct S tk_struct(int a, int b, int c, int d, int e):
; {a + e, b + b, c - d}. e is at [R0], the block above it.
_tk_struct PROC FAR
        MOV     R4, [R0]
        ADD     R4, R12
        MOV     [R0+#2], R4
        MOV     R4, R13
        ADD     R4, R13
        MOV     [R0+#4], R4
        MOV     R4, R14
        SUB     R4, R15
        MOV     [R0+#6], R4
        MOV     R4, R0
        ADD     R4, #2
        RETS
_tk_struct ENDP
; int tk_call_c(void): the fields of c_mk(1, 2, 3, 4, 5) added, + 100 if
; c_flag(7), + c_char(250, 10) * 1000.
_tk_call_c PROC FAR
        SUB     R0, #6              ; the block for c_mk's result
        MOV     R4, #5
        MOV     [-R0], R4           ; e
        MOV     R12, #1
        MOV     R13, #2
        MOV     R14, #3
        MOV     R15, #4
        CALLS   SEG _c_mk, _c_mk
        ADD     R0, #2              ; the argument
        MOV     R5, [R4]            ; R4: the block
        MOV     R1, [R4+#2]
        ADD     R5, R1
        MOV     R1, [R4+#4]
        ADD     R5, R1
        ADD     R0, #6              ; the block
        MOV     [-R0], R5
        MOV     R12, #7
        CALLS   SEG _c_flag, _c_flag
        MOV     R5, [R0+]
        JNB     USR0, ?TC1
        ADD     R5, #100
?TC1:   MOV     [-R0], R5
        MOV     R12, #250
        MOV     R13, #10
        CALLS   SEG _c_char, _c_char
        MOV     R5, [R0+]
        MOVBZ   R4, RL4
        MOV     R1, #1000
        MUL     R4, R1
        MOV     R4, MDL
        ADD     R4, R5
        RETS
_tk_call_c ENDP
TK_PR   ENDS
        END
"""

    C = r"""
#include <c166.h>
struct S { int a, b, c; };
unsigned char tk_char(unsigned char a, unsigned char b);
_bit tk_bit(int x);
struct S tk_struct(int a, int b, int c, int d, int e);
int tk_call_c(void);
struct S c_mk(int a, int b, int c, int d, int e) {
  struct S s = {a * e, b + c, d - a};
  return s;
}
_Bool c_flag(int x) { return x == 7; }
unsigned char c_char(unsigned char a, unsigned char b) { return a + b; }
int test(void) {
  int r = tk_char(200, 100) + 1000;        /* 44 + 1000 */
  r += tk_bit(150) ? 1 : 0;
  r += tk_bit(50) ? 10 : 0;                /* + 1 */
  struct S s = tk_struct(1, 2, 3, 4, 5);   /* {6, 4, -1} */
  r += s.a * 100 + s.b * 10 + s.c;         /* + 639 */
  r += tk_call_c();                        /* 5 + 5 + 3 + 100 + 4000 */
  return r;
}
"""

    def test_calls_both_ways(self):
        # Far code (CALLS/RETS), with near and with far data.
        for model, opt in (("small", "-O0"), ("small", "-Os"), ("large", "-Os")):
            with self.subTest(model=model, opt=opt):
                p = Program([self.C], opt, model=model, asm=[self.ASM])
                lo, _, _ = p.call("test")
                self.assertEqual(signed16(lo), 1044 + 1 + 639 + 4113)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class RegParamTest(unittest.TestCase):
    """c166_regparam("Rn") and c166_return("Rn") (compiler issue 41):
    assembly routines that take an argument or give a result in another
    register than R12-R15 and R4, called from C, and C functions called that
    way from assembly. Such an argument takes no place in R12-R15. A saved
    register (R6-R9) an assembly routine uses up or returns in is the
    caller's to keep."""

    ASM = r"""$CASE
$MOD167
$SEGMENTED
$INCLUDE(REG167.INC)
        PUBLIC  _rp_bank, _rp_get, _rp_long, _rp_call_c
        EXTRN   _c_slot : FAR, _c_ret8 : FAR
RP_PR   SECTION CODE WORD PUBLIC 'CPROGRAM'
; unsigned rp_bank(unsigned bank in R9, unsigned x in R12): bank * 2 + x,
; R9 used up.
_rp_bank PROC   FAR
        ADD     R9, R9
        ADD     R9, R12
        MOV     R4, R9
        RETS
_rp_bank ENDP
; unsigned rp_get(unsigned x), result in R8: x + 7, R4 garbage.
_rp_get PROC    FAR
        MOV     R8, R12
        ADD     R8, #7
        MOV     R4, #5555H
        RETS
_rp_get ENDP
; unsigned long rp_long(void), result in R6:R7.
_rp_long PROC   FAR
        MOV     R6, #1234H
        MOV     R7, #5
        MOV     R4, #5555H
        RETS
_rp_long ENDP
; unsigned rp_call_c(void): c_slot(0, 5 in R8 with RH8 garbage)
; + c_ret8(3) from R8.
_rp_call_c PROC FAR
        MOV     [-R0], R8
        MOV     R12, #0
        MOV     R8, #0AB05H
        CALLS   SEG _c_slot, _c_slot
        MOV     [-R0], R4
        MOV     R12, #3
        CALLS   SEG _c_ret8, _c_ret8
        MOV     R4, [R0+]
        ADD     R4, R8
        MOV     R8, [R0+]
        RETS
_rp_call_c ENDP
RP_PR   ENDS
        END
"""

    C = r"""
#define REG(r) __attribute__((c166_regparam(r)))
#define RET(r) __attribute__((c166_return(r)))
unsigned rp_bank(unsigned bank REG("R9"), unsigned x);
unsigned rp_get(unsigned x) RET("R8");
unsigned long rp_long(void) RET("R6");
unsigned rp_call_c(void);
unsigned c_slot(unsigned code, unsigned char s REG("R8")) { return code ? code : s; }
unsigned c_ret8(unsigned a) RET("R8");
unsigned c_ret8(unsigned a) { return a * 3; }
unsigned test(unsigned k) {
  unsigned a = rp_bank(20, k);   /* 43 */
  unsigned b = rp_get(a);        /* 50 */
  unsigned long l = rp_long();   /* 51234H */
  unsigned c = rp_call_c();      /* 5 + 9 */
  return a + b + (unsigned)(l >> 16) + (unsigned)l + c + k * 1000;
}
"""

    def test_registers_both_ways(self):
        for model, opt in (("small", "-O0"), ("small", "-Os"), ("large", "-O2")):
            with self.subTest(model=model, opt=opt):
                p = Program([self.C], opt, model=model, asm=[self.ASM])
                lo, _, _ = p.call("test", 3)
                self.assertEqual(lo, 43 + 50 + 5 + 0x1234 + 14 + 3000)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class FarHugeTest(unittest.TestCase):
    """_huge (EXTS) and _far (EXTP) pointers on the simulated 5WY19, whose
    flash appears at 0 and at 80000H: reading flash above 64 KB, and
    pointers made from near ones through the DPPs."""

    SOURCE = r"""
#include <c166.h>
unsigned crc(const unsigned char _huge *p, unsigned n) {
  unsigned c = 0xFFFF;
  while (n--) {
    c ^= *p++;
    for (int i = 0; i < 8; i++)
      c = (c & 1) ? (c >> 1) ^ 0xA001 : c >> 1;
  }
  return c;
}
unsigned crc_at(unsigned seg, unsigned sof, unsigned n) {
  return crc(_mkhp(sof, seg), n);
}
long long_at(unsigned seg, unsigned sof) { return *(long _huge *)_mkhp(sof, seg); }
int x;
int roundtrip(void) {
  int _far *f = &x;
  int _huge *h = &x;
  *f = 0x1234;
  int a = *h;
  *h = 0x0042;
  /* With the reset DPPs (DPPn = n) near addresses are segment 0 ones. */
  return a + x + (_pag(&x) == _pag(f)) + (_seg(h) == 0 && _sof(h) == (unsigned)&x);
}
"""

    def test_flash_above_64k_and_conversions(self):
        image = bytes((i * 37 + (i >> 8)) & 0xFF for i in range(0x80000))
        p = Program(
            [self.SOURCE],
            image=image,
            board="5wy19",
            classes={
                "CPROGRAM": [(0xF200, 0xF8FF)],
                "CNEARROM": [(0xF200, 0xF8FF)],
                "CNEAR": [(0xF900, 0xF9FF)],
            },
        )
        lo, _, _ = p.call("crc_at", 0x8, 0x1234, 200)
        self.assertEqual(lo, crc16(image[0x1234 : 0x1234 + 200]))
        lo, hi, _ = p.call("long_at", 0x9, 0x0010)
        self.assertEqual(lo | hi << 16, int.from_bytes(image[0x10010:0x10014], "little"))
        lo, _, s = p.call("roundtrip")
        self.assertEqual(lo, 0x1234 + 0x42 + 1 + 1)
        self.assertEqual(s.read16(p.address("_x")), 0x42)



@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class FarMemFunctionsTest(unittest.TestCase):
    """Copies and fills through _far and _huge pointers with near data (the
    small and tiny models): __builtin_memset/memcpy/memmove, struct
    assignment and a loop the optimizer turns into memset. The compiler
    calls __hmemset, __hmemcpy and __hmemmove (_huge pointers), near operands
    made far through the DPPs; it used to stop with "cannot lower memory
    intrinsic in address space 1". (memset and friends from <string.h> take
    near pointers in these models, so C code cannot pass them a far one.)"""

    SOURCE = r"""
struct S { unsigned char v[40]; };
struct S a, b;
void clear(unsigned char _huge *p, unsigned n) { while (n--) *p++ = 0; }
int test(void) {
  unsigned char _huge *ha = a.v;
  unsigned char _far *fb = b.v;
  struct S _huge *hs = &a;
  struct S _far *fs = &b;
  int i, bad = 0;
  for (i = 0; i < 40; i++) a.v[i] = i + 1;
  __builtin_memset(fb, 0x5A, 40);             /* _far destination */
  for (i = 0; i < 40; i++) bad += b.v[i] != 0x5A;
  __builtin_memcpy(b.v, ha, 40);              /* near <- _huge */
  for (i = 0; i < 40; i++) bad += b.v[i] != i + 1;
  __builtin_memmove(ha + 4, ha, 30);          /* overlap, upwards */
  for (i = 0; i < 30; i++) bad += a.v[i + 4] != i + 1;
  __builtin_memmove(ha, ha + 4, 30);          /* overlap, downwards */
  for (i = 0; i < 30; i++) bad += a.v[i] != i + 1;
  clear(ha + 10, 5);                          /* a loop: memset at -O2 */
  for (i = 10; i < 15; i++) bad += a.v[i] != 0;
  bad += a.v[9] != 10 || a.v[15] != 16;
  *fs = *hs;                                  /* struct copy, both far */
  for (i = 0; i < 40; i++) bad += b.v[i] != a.v[i];
  *hs = (struct S){0};                        /* struct zeroing */
  for (i = 0; i < 40; i++) bad += a.v[i] != 0;
  return bad;
}
"""

    def check(self, opt, **kw):
        p = Program([self.SOURCE], opt, **kw)
        self.assertEqual(p.call("test", max_instructions=2000000)[0], 0)
        asm = p.asm[-1][1]
        for name in ("___hmemset", "___hmemcpy", "___hmemmove"):
            self.assertIn(name, asm)
        return asm

    def test_O0(self):
        self.check("-O0")

    def test_tiny(self):
        self.check("-O2", tiny=True)

    # 256 KB of external RAM, which the test maps at 40000H-7FFFFH.
    BOARD = """{ "format": "openc166-board", "version": 1, "name": "ram", "chip": "c167",
      "clock_hz": "25MHz", "chip_selects": {
        "cs0": { "device": "rom", "name": "rom", "image": "$IMAGE" },
        "cs1": { "device": "ram", "name": "ram", "size": "256K" } } }"""

    BOUNDARIES = r"""
#include <c166.h>
#include <reg167.h>
#define H(a) ((unsigned char _huge *)(unsigned long)(a))
/* A loop with a long counter: memset with a 32-bit length at -O2. */
void fill(unsigned char _huge *p, unsigned long n, unsigned char v) {
  while (n--) *p++ = v;
}
static int same(unsigned long at, unsigned n, unsigned char v) {
  int bad = 0;
  while (n--) bad += *H(at++) != v;
  return bad;
}
int test(void) {
  unsigned i;
  int bad = 0;
  _diswdt();          /* the 64 KB fill outlasts the watchdog */
  ADDRSEL1 = 0x0406;  /* 256 KB at 40000H */
  BUSCON1 = 0x0480;   /* BUSACT1, 16-bit demultiplexed */
  /* Where an in-page (_far) or in-segment wrap would land. */
  for (i = 0; i < 0x40; i++) *H(0x40000UL + i) = *H(0x4C000UL + i) = 0xEE;
  /* A page boundary (44000H) and a segment boundary (50000H). */
  __builtin_memset(H(0x43FF0UL), 0x11, 0x20);
  bad += same(0x43FF0UL, 0x20, 0x11) + (*H(0x44010UL) == 0x11);
  __builtin_memset(H(0x4FFF0UL), 0x22, 0x20);
  bad += same(0x4FFF0UL, 0x20, 0x22) + (*H(0x50010UL) == 0x22);
  bad += same(0x40000UL, 0x40, 0xEE) + same(0x4C000UL, 0x40, 0xEE);
  /* Copies across both, source and destination. */
  for (i = 0; i < 0x40; i++) *H(0x4FFE0UL + i) = i;
  __builtin_memcpy(H(0x43FE0UL), H(0x4FFE0UL), 0x40);
  for (i = 0; i < 0x40; i++) bad += *H(0x43FE0UL + i) != i;
  /* Overlapping moves across the segment boundary, both ways. */
  for (i = 0; i < 0x200; i++) *H(0x4FF00UL + i) = i ^ (i >> 8);
  __builtin_memmove(H(0x4FF10UL), H(0x4FF00UL), 0x100);
  for (i = 0; i < 0x100; i++) bad += *H(0x4FF10UL + i) != (unsigned char)(i ^ (i >> 8));
  __builtin_memmove(H(0x4FF00UL), H(0x4FF10UL), 0x100);
  for (i = 0; i < 0x100; i++) bad += *H(0x4FF00UL + i) != (unsigned char)(i ^ (i >> 8));
  bad += same(0x40000UL, 0x40, 0xEE) + same(0x4C000UL, 0x40, 0xEE);
  /* Over 64 KB: 10010H bytes from 48000H, across 50000H. */
  fill(H(0x48000UL), 0x10010UL, 0x33);
  bad += same(0x48000UL, 0x10, 0x33) + same(0x4FFF8UL, 0x10, 0x33);
  bad += same(0x58000UL, 0x10, 0x33) + (*H(0x58010UL) == 0x33);
  return bad;
}
"""

    def boundaries(self, opt):
        p = Program([self.BOUNDARIES], opt, board=self.BOARD)
        self.assertEqual(p.call("test", max_instructions=20000000)[0], 0)
        return p.asm[-1][1]

    def test_boundaries_O0(self):
        """Fills, copies and moves across a 16 KB page and a 64 KB segment
        boundary step the whole address (no wrap in the page or segment),
        and a length over 64 KB is not cut to 16 bits."""
        self.boundaries("-O0")

    def test_boundaries_O2(self):
        asm = self.boundaries("-O2")
        body = asm[asm.index("_fill:"):]
        self.assertIn("___hmemset", body[: body.index("ENDP")])

    def test_O2(self):
        asm = self.check("-O2")
        # clear()'s loop became a call.
        body = asm[asm.index("_clear:"):]
        self.assertIn("___hmemset", body[: body.index("ENDP")])


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class FarAccessTest(unittest.TestCase):
    """Reads and writes through _huge/_shuge/_far pointers: [Rw+#data16]
    and one EXTS for consecutive accesses with the same segment, _shuge
    arithmetic on the segment offset only (it wraps where _huge carries),
    a pointer from _mkfp read with EXTP, bytes compared with CMPB, and a
    search loop that keeps one induction variable."""

    SOURCE = r"""
#include <c166.h>
unsigned disp(const unsigned _huge *p) { return p[1] + p[3]; }
unsigned sdisp(const unsigned _shuge *p) { return p[1] + p[3]; }
unsigned huge_at(unsigned seg, unsigned sof) { return disp(_mkhp(sof, seg)); }
unsigned shuge_at(unsigned seg, unsigned sof) { return sdisp(_mksp(sof, seg)); }
unsigned mixed(const unsigned char _shuge *p) { return p[0] + (p[1] << 4) + *(const unsigned _shuge *)(p + 2); }
unsigned mixed_at(unsigned seg, unsigned sof) { return mixed(_mksp(sof, seg)); }
unsigned far_rd(unsigned off, unsigned pag) { return *(const unsigned _far *)_mkfp(off, pag); }
unsigned far_rd2(unsigned off, unsigned pag) {
  return *(const unsigned char _far *)_mkfp(off + 1, pag) + *(const unsigned _far *)_mkfp(off + 4, pag);
}
/* Two reads with register-only instructions between: one EXTP. */
unsigned far_d8(unsigned off, unsigned pag, unsigned x)
{ unsigned a = *(const unsigned char _far *)_mkfp(off, pag); x -= a;
  return x * (*(const unsigned char _far *)_mkfp(off + 1, pag) - a); }
unsigned far_d16(unsigned off, unsigned pag, unsigned x)
{ unsigned a = *(const unsigned _far *)_mkfp(off, pag); x -= a;
  return x * (*(const unsigned _far *)_mkfp(off + 2, pag) - a); }
unsigned bytes(const unsigned char _huge *p, unsigned x)
{ unsigned char a = p[0], b = p[1]; x &= 0xFF; return x < a ? a : b - a; }
unsigned bytes_at(unsigned seg, unsigned sof, unsigned x) { return bytes(_mkhp(sof, seg), x); }
/* The last word at or below x in an ascending table of n words, and its
   position: the index is used after the loop. */
unsigned srch(const unsigned _shuge *t, unsigned n, unsigned x) {
  const unsigned _shuge *p = t + n;
  do p--; while (p != t && x < *p);
  return (unsigned)(p - t) * 100 + *p;
}
unsigned tab[8];
unsigned srch_ram(unsigned x) {
  for (unsigned i = 0; i < 8; i++)
    tab[i] = 1000 + 700 * i;
  return srch((const unsigned _shuge *)tab, 8, x);
}
int arr[6];
int stores(int v) {
  int _shuge *p = (int _shuge *)arr;
  p[1] = v;
  p[3] = v + 1;
  ((char _shuge *)p)[10] = (char)v;
  int _huge *h = (int _huge *)arr;
  h[4] = v + 2;
  return arr[1] + arr[3] + arr[4] + arr[5];
}
"""

    def test_far_accesses(self):
        image = bytes((i * 37 + (i >> 8)) & 0xFF for i in range(0x80000))
        # The flash is at 0 and again at 80000H.
        def b(a):
            return image[a & 0x7FFFF]
        def w(a):
            return b(a) | b(a + 1) << 8
        classes = {
            "CPROGRAM": [(0xF200, 0xF8FF)],
            "CNEARROM": [(0xF200, 0xF8FF)],
            "CNEAR": [(0xF900, 0xF9FF)],
        }
        for opt in ("-O2", "-Os"):
            p = Program([self.SOURCE], opt=opt, image=image, board="5wy19", classes=classes)
            for seg, sof in ((8, 0x1234), (9, 0xFFF8), (9, 0xFFFC), (3, 0x0000)):
                base = seg << 16
                lo, _, _ = p.call("huge_at", seg, sof)
                # _huge: a linear address, carrying into the next segment.
                want = w(base + sof + 2) + w(base + sof + 6)
                self.assertEqual(lo, want & 0xFFFF, f"{opt} huge_at({seg:#x}, {sof:#x})")
                lo, _, _ = p.call("shuge_at", seg, sof)
                # _shuge: the segment offset wraps within the segment.
                want = w(base + ((sof + 2) & 0xFFFF)) + w(base + ((sof + 6) & 0xFFFF))
                self.assertEqual(lo, want & 0xFFFF, f"{opt} shuge_at({seg:#x}, {sof:#x})")
                if sof <= 0xFFF0:
                    lo, _, _ = p.call("mixed_at", seg, sof)
                    want = b(base + sof) + (b(base + sof + 1) << 4) + w(base + sof + 2)
                    self.assertEqual(lo, want & 0xFFFF, f"{opt} mixed_at({seg:#x}, {sof:#x})")
            for pag, off in ((0x21, 0x0124), (0x1F, 0x3FFC), (0x05, 0xC010)):
                base = pag << 14
                lo, _, _ = p.call("far_rd", off, pag)
                self.assertEqual(lo, w(base + (off & 0x3FFF)), f"{opt} far_rd({off:#x}, {pag:#x})")
                lo, _, _ = p.call("far_rd2", off, pag)
                want = b(base + ((off + 1) & 0x3FFF)) + w(base + ((off + 4) & 0x3FFF))
                self.assertEqual(lo, want & 0xFFFF, f"{opt} far_rd2({off:#x}, {pag:#x})")
                for x in (0, 0x1234, 0xFFFF):
                    a0, a1 = b(base + (off & 0x3FFF)), b(base + ((off + 1) & 0x3FFF))
                    lo, _, _ = p.call("far_d8", off, pag, x)
                    self.assertEqual(lo, ((x - a0) * (a1 - a0)) & 0xFFFF, f"{opt} far_d8")
                    if off & 1 == 0:
                        w0, w1 = w(base + (off & 0x3FFF)), w(base + ((off + 2) & 0x3FFF))
                        lo, _, _ = p.call("far_d16", off, pag, x)
                        self.assertEqual(lo, ((x - w0) * (w1 - w0)) & 0xFFFF, f"{opt} far_d16")
            for sof in range(0x2000, 0x2040, 3):
                for x in (0, 0x40, 0x80, 0xFF, 0x1C0):
                    lo, _, _ = p.call("bytes_at", 7, sof, x)
                    b0, b1 = b(0x70000 + sof), b(0x70000 + sof + 1)
                    want = b0 if (x & 0xFF) < b0 else (b1 - b0) & 0xFFFF
                    self.assertEqual(lo, want, f"{opt} bytes_at({sof:#x}, {x:#x})")
            words = [1000 + 700 * i for i in range(8)]
            for x in (0, 999, 1000, 1001, 3099, 3100, 5899, 5900, 0xFFFF):
                i = max([j for j in range(8) if words[j] <= x] or [0])
                lo, _, _ = p.call("srch_ram", x)
                self.assertEqual(lo, (i * 100 + words[i]) & 0xFFFF, f"{opt} srch_ram({x})")
            for v in (0x1234, 0x7FFF, 0xFFFF):
                lo, _, s = p.call("stores", v)
                a = p.address("_arr")
                self.assertEqual(s.read16(a + 2), v)
                self.assertEqual(s.read16(a + 6), (v + 1) & 0xFFFF)
                self.assertEqual(s.read16(a + 8), (v + 2) & 0xFFFF)
                self.assertEqual(s.read16(a + 10) & 0xFF, v & 0xFF)
            asm = p.asm[-1][1]
            def body(name):
                return asm.split(f"_{name}?F")[1].split("ENDP")[0]
            self.assertRegex(body("sdisp"), r"EXTS\tR13, #2\n\tMOV\tR\d+, \[R12\+#2\]\n\tMOV\tR\d+, \[R12\+#6\]")
            self.assertNotIn("ADDC", body("sdisp"))
            self.assertIn("ADDC", body("disp"))
            self.assertRegex(body("far_rd"), r"EXTP\tR13, #1\n\tMOV\tR4, \[R12\]\n\tRETS")
            self.assertNotIn("SHL", body("far_rd"))
            self.assertNotIn("SHL", body("far_rd2"))
            self.assertRegex(body("bytes"), r"CMPB\tRL\d+, RL\d+")
            self.assertNotIn("ADDC", body("srch"))


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class SearchAndRoundTest(unittest.TestCase):
    """A search loop whose position is used after the loop (no copy of it
    in the loop), far bytes compared with CMPB and extended only after the
    loop, and a product rounded to its high word added straight from
    MDH:MDL (ADD MDL, MDL; ADDC y, MDH)."""

    SOURCE = r"""
#include <c166.h>
unsigned next(unsigned pag, unsigned p, unsigned x) {
  unsigned a;
  do { p -= 2; a = *(const unsigned _far *)_mkfp(p, pag); } while (x < a);
  return *(const unsigned _far *)_mkfp(p + 2, pag) - a;
}
unsigned bsearch8(unsigned pag, unsigned p, unsigned x, unsigned y) {
  unsigned a;
  x &= 0xFF;
  do { p -= 1; a = *(const unsigned char _far *)_mkfp(p, pag); } while (x < a);
  return p + y + a;
}
unsigned rnd(unsigned y, unsigned a, unsigned b)
{ return y + (unsigned)(((unsigned long)a * b + 0x8000U) >> 16); }
unsigned rnds(unsigned y, unsigned a, unsigned b)
{ return y - (unsigned)(((unsigned long)a * b + 0x8000U) >> 16); }
unsigned rnd0(unsigned a, unsigned b)
{ return (unsigned)(((unsigned long)a * b + 0x8000U) >> 16); }
int srnd(int y, int a, int b)
{ return y + (int)(((long)a * b + 0x8000) >> 16); }
"""

    def test_search_and_round(self):
        image = bytes((i * 37 + (i >> 8)) & 0xFF for i in range(0x80000))
        def b(a):
            return image[a & 0x7FFFF]
        def w(a):
            return b(a) | b(a + 1) << 8
        classes = {
            "CPROGRAM": [(0xF200, 0xF8FF)],
            "CNEARROM": [(0xF200, 0xF8FF)],
            "CNEAR": [(0xF900, 0xF9FF)],
        }
        for opt in ("-O2", "-Os"):
            p = Program([self.SOURCE], opt=opt, image=image, board="5wy19", classes=classes)
            pag = 0x15
            base = pag << 14
            for start in (0x0200, 0x1000, 0x2F00):
                for x in (0x0100, 0x4000, 0x8000, 0xFF00):
                    q = start
                    while True:
                        q -= 2
                        self.assertGreater(q, start - 0x4000, "search does not end")
                        a = w(base + (q & 0x3FFF))
                        if not x < a:
                            break
                    lo, _, _ = p.call("next", pag, start, x)
                    want = (w(base + ((q + 2) & 0x3FFF)) - a) & 0xFFFF
                    self.assertEqual(lo, want, f"{opt} next({start:#x}, {x:#x})")
                for x in (0x00, 0x30, 0x80, 0x1F0):
                    q = start
                    while True:
                        q -= 1
                        self.assertGreater(q, start - 0x4000, "search does not end")
                        a = b(base + (q & 0x3FFF))
                        if not (x & 0xFF) < a:
                            break
                    lo, _, _ = p.call("bsearch8", pag, start, x, 0x123)
                    self.assertEqual(lo, (q + 0x123 + a) & 0xFFFF, f"{opt} bsearch8({start:#x}, {x:#x})")
            for y, a, c in ((0, 0, 0), (1, 0x7FFF, 0x0001), (0x1234, 0xFFFF, 0xFFFF),
                            (0xFFFF, 0x8000, 0x0001), (0x8000, 0x1234, 0x5678),
                            (5, 0x0001, 0x8000), (5, 0x0001, 0x7FFF)):
                r = (a * c + 0x8000) >> 16
                lo, _, _ = p.call("rnd", y, a, c)
                self.assertEqual(lo, (y + r) & 0xFFFF, f"{opt} rnd({y:#x}, {a:#x}, {c:#x})")
                lo, _, _ = p.call("rnds", y, a, c)
                self.assertEqual(lo, (y - r) & 0xFFFF, f"{opt} rnds({y:#x}, {a:#x}, {c:#x})")
                lo, _, _ = p.call("rnd0", a, c)
                self.assertEqual(lo, r & 0xFFFF, f"{opt} rnd0({a:#x}, {c:#x})")
                sa = a - 0x10000 if a & 0x8000 else a
                sc = c - 0x10000 if c & 0x8000 else c
                lo, _, _ = p.call("srnd", y, a, c)
                self.assertEqual(lo, (y + ((sa * sc + 0x8000) >> 16)) & 0xFFFF,
                                 f"{opt} srnd({y:#x}, {a:#x}, {c:#x})")
            asm = p.asm[-1][1]
            def body(name):
                return asm.split(f"_{name}?F")[1].split("ENDP")[0]
            self.assertRegex(body("next"), r"\[R\d+\+#2\]")
            # The byte is compared in memory in the loop (EXTP, CMPB Rb, [Rw]).
            self.assertRegex(body("bsearch8"), r"EXTP\tR\d+, #1\n\tCMPB\tRL\d, \[R[1-3]\]")
            for f in ("rnd", "rnds", "rnd0", "srnd"):
                self.assertIn("ADD\tMDL, 0FE0EH", body(f))


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class WideShiftTest(unittest.TestCase):
    """32-bit shifts by a variable count are inline (a branch on bit 4 of
    the count), not calls to ___lshrsi3 and friends, which a firmware
    without the C runtime doesn't have."""

    SRC = r"""
#include <c166.h>
unsigned long shr(unsigned long p, unsigned s) { return p >> s; }
unsigned long shl(unsigned long p, unsigned s) { return p << s; }
long sar(long p, unsigned s) { return p >> s; }
unsigned long shrp(unsigned long p, unsigned d) { return p >> (16 - _prior(d)); }
unsigned long shlp(unsigned long p, unsigned d) { return p << (16 - _prior(d)); }
long sarp(long p, unsigned d) { return p >> (16 - _prior(d)); }
"""

    def check(self, opt):
        p = Program([self.SRC], opt=opt)
        asm = p.asm[-1][1]
        self.assertNotIn("si3", asm)
        values = [0, 1, 0x8000, 0xFFFF, 0x10000, 0x12345678, 0x80000000, 0xFEDCBA98, 0xFFFFFFFF]
        M = 0xFFFFFFFF
        def s32(v):
            return v - (1 << 32) if v & 0x80000000 else v
        def prior(d):
            return 16 - d.bit_length() if d else 0
        models = {
            "shr": lambda v, n: v >> n,
            "shl": lambda v, n: (v << n) & M,
            "sar": lambda v, n: (s32(v) >> n) & M,
        }
        for v in values:
            for n in range(32):
                regs, stack = place([[v & 0xFFFF, v >> 16], [n]])
                for name, model in models.items():
                    lo, hi, _ = p.call_placed(name, regs, stack)
                    self.assertEqual(lo | hi << 16, model(v, n), f"{name}({v:#x}, {n})")
            for d in (0, 1, 2, 0x7F, 0x4000, 0x7FFF, 0x8000, 0xFFFF):
                regs, stack = place([[v & 0xFFFF, v >> 16], [d]])
                for name, model in models.items():
                    lo, hi, _ = p.call_placed(name + "p", regs, stack)
                    n = 16 - prior(d)
                    self.assertEqual(lo | hi << 16, model(v, n), f"{name}p({v:#x}, {d:#x})")
        return asm

    def test_O0(self):
        self.check("-O0")

    def test_O2(self):
        asm = self.check("-O2")
        body = asm.split("_shrp?F")[1].split("ENDP")[0]
        # The count is 1..16: the bits crossing words shift by _prior's
        # result itself, no 16 - n or funnel shift for 0.
        self.assertRegex(body, r"JNB\tR\d+\.4")
        self.assertNotIn("CPL", body)
        self.assertNotIn("NEG", body)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class CarryTest(unittest.TestCase):
    """Unsigned compares added as the C flag (CMP, ADDC/SUBC), and the
    carry of an add of a constant branched on directly."""

    SRC = r"""
unsigned inc(unsigned q, unsigned d, unsigned r) { if (d - r <= r) q++; return q; }
unsigned dec(unsigned q, unsigned a, unsigned b) { return q - (a < b); }
unsigned dec2(unsigned q, unsigned a, unsigned b) { return q - (a >= b); }
unsigned incgt(unsigned q, unsigned a, unsigned b) { return q + (a > b); }
unsigned inck(unsigned q, unsigned a) { return q + (a > 100); }
unsigned inck2(unsigned q, unsigned a) { return q + (a <= 100); }
unsigned r8(unsigned q) { if (__builtin_add_overflow(q, 0x80U, &q)) return 0xFF; return q >> 8; }
unsigned sat1(unsigned q) { unsigned r; if (__builtin_add_overflow(q, 1U, &r)) return 0xFFFF; return r; }
"""

    def test_values(self):
        p = Program([self.SRC])
        asm = p.asm[-1][1]
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        for f in ("inc", "dec", "dec2", "incgt", "inck", "inck2"):
            self.assertNotRegex(body(f), r"JMP|MOV\tR\d+, #1\n", f)
        self.assertRegex(body("r8"), r"ADD\tR\d+, #128\n(\tMOV[^\n]*\n)*\tJMP\tcc_C")
        self.assertRegex(body("sat1"), r"ADD\tR\d+, #1\n\tJMP\tcc_NC")
        M = 0xFFFF
        vals = [0, 1, 2, 99, 100, 101, 0x7FFF, 0x8000, 0xFF7F, 0xFF80, 0xFFFE, 0xFFFF]
        for a in vals:
            for b in vals:
                q = (a * 7 + b) & M
                self.assertEqual(p.call("inc", q, a, b)[0], (q + (((a - b) & M) <= b)) & M)
                self.assertEqual(p.call("dec", q, a, b)[0], (q - (a < b)) & M)
                self.assertEqual(p.call("dec2", q, a, b)[0], (q - (a >= b)) & M)
                self.assertEqual(p.call("incgt", q, a, b)[0], (q + (a > b)) & M)
            self.assertEqual(p.call("inck", 5, a)[0], 5 + (a > 100))
            self.assertEqual(p.call("inck2", 5, a)[0], 5 + (a <= 100))
            self.assertEqual(p.call("r8", a)[0], 0xFF if a + 0x80 > M else (a + 0x80) >> 8)
            self.assertEqual(p.call("sat1", a)[0], min(a + 1, M))


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class DivisionTest(unittest.TestCase):
    """_divu32/_modu32/_div32/_mod32 (DIVLU/DIVL) and / with % of 16-bit
    values: a quotient and a remainder of the same operands from one
    division, a product divided where MULU leaves it."""

    SRC = r"""
#include <c166.h>
unsigned dq(unsigned long n, unsigned d) { return _divu32(n, d); }
unsigned dr(unsigned long n, unsigned d) { return _modu32(n, d); }
unsigned dqr(unsigned long n, unsigned d) { return _divu32(n, d) ^ (_modu32(n, d) << 3); }
int sq(long n, int d) { return _div32(n, d); }
int sr(long n, int d) { return _mod32(n, d); }
int sqr(long n, int d) { return _div32(n, d) ^ (_mod32(n, d) << 3); }
unsigned muldiv(unsigned a, unsigned b, unsigned c) { return _divu32((unsigned long)a * b, c); }
int smuldiv(int a, int b, int c) { return _div32((long)a * b, c); }
unsigned rnd(unsigned long n, unsigned d) {
  unsigned q = _divu32(n, d), r = _modu32(n, d);
  if (d - r <= r) q++;
  return q;
}
unsigned md(unsigned a, unsigned b, unsigned c, unsigned d)
{
    unsigned long p = (unsigned long)a * b, qc;
    unsigned hi = (unsigned)(p >> 16), lo = (unsigned)p, q, t;
    q = _divu32(p >> 1, d | 0x8000U);
    qc = (unsigned long)q * c;
    if (__builtin_add_overflow(q * d, (unsigned)(qc >> 16), &t) || t > hi ||
        (t == hi && (unsigned)qc > lo))
        q--;
    return q;
}
unsigned qr16(unsigned m, unsigned d) { return m / d ^ (m % d << 3); }
int sqr16(int m, int d) { return m / d ^ (m % d << 3); }
"""

    def check(self, opt):
        import random
        rnd = random.Random(23)
        p = Program([self.SRC], opt=opt)
        M = 0xFFFF
        def s16(v):
            return v - 0x10000 if v & 0x8000 else v
        def tdiv(a, b):  # C: towards zero
            q = abs(a) // abs(b)
            return q if (a < 0) == (b < 0) else -q
        def call32(name, n, d):
            regs, stack = place([[n & 0xFFFF, (n >> 16) & 0xFFFF], [d & 0xFFFF]])
            return p.call_placed(name, regs, stack)[0]
        for _ in range(150):
            d = rnd.choice([1, 2, 3, 7, 100, 0x7FFF, 0x8000, 0xFFFF, rnd.randrange(1, 0x10000)])
            n = rnd.randrange(d << 16)  # the quotient fits 16 bits
            q, r = divmod(n, d)
            self.assertEqual(call32("dq", n, d), q, f"dq({n:#x}, {d:#x})")
            self.assertEqual(call32("dr", n, d), r, f"dr({n:#x}, {d:#x})")
            self.assertEqual(call32("dqr", n, d), (q ^ (r << 3)) & M)
            self.assertEqual(call32("rnd", n, d), (q + ((d - r) & M <= r)) & M)
            sd = rnd.choice([1, -1, 3, -7, 0x7FFF, -0x8000, rnd.randrange(-0x8000, 0x8000) or 5])
            sn = rnd.randrange(-0x8000 * abs(sd) + 1, 0x8000 * abs(sd))
            sq = tdiv(sn, sd)
            if not -0x8000 <= sq <= 0x7FFF:
                continue
            sr = sn - sq * sd
            self.assertEqual(s16(call32("sq", sn, sd)), sq, f"sq({sn}, {sd})")
            self.assertEqual(s16(call32("sr", sn, sd)), sr, f"sr({sn}, {sd})")
            self.assertEqual(call32("sqr", sn, sd), (sq ^ (sr << 3)) & M)
        for _ in range(60):
            a, b = rnd.randrange(0x10000), rnd.randrange(0x10000)
            c = rnd.randrange((a * b >> 16) + 1, 0x10000) if (a * b >> 16) < M else M
            if (a * b) // c > M:
                continue
            self.assertEqual(p.call("muldiv", a, b, c)[0], (a * b) // c)
            sa, sb = s16(a) >> 4, s16(b) >> 4
            sc = rnd.choice([0x7FFF, -0x7FFF, 0x4000, -0x4000])
            if -0x8000 <= tdiv(sa * sb, sc) <= 0x7FFF:
                self.assertEqual(s16(p.call("smuldiv", sa, sb, sc)[0]), tdiv(sa * sb, sc))
            c, d = rnd.randrange(0x10000), rnd.randrange(0x10000)
            pr = a * b
            q = (pr >> 1) // (d | 0x8000)
            qc = q * c
            t = (q * d & M) + (qc >> 16)
            if t > M or (t & M) > pr >> 16 or ((t & M) == pr >> 16 and qc & M > pr & M):
                q -= 1
            self.assertEqual(p.call("md", a, b, c, d)[0], q & M, f"md({a}, {b}, {c}, {d})")
            m, d = rnd.randrange(0x10000), rnd.randrange(1, 0x10000)
            self.assertEqual(p.call("qr16", m, d)[0], (m // d ^ (m % d << 3)) & M)
            sm, sd16 = s16(m), s16(d) or 1
            if not (sm == -0x8000 and sd16 == -1):
                sq16 = tdiv(sm, sd16)
                self.assertEqual(p.call("sqr16", sm, sd16)[0], (sq16 ^ ((sm - sq16 * sd16) << 3)) & M)
        return p.asm[-1][1]

    def test_O0(self):
        self.check("-O0")

    def test_O2(self):
        asm = self.check("-O2")
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        self.assertNotIn("CALLS", asm)
        for f in ("dqr", "sqr", "rnd"):
            self.assertEqual(len(re.findall(r"\tDIVL", body(f))), 1, f)
            self.assertNotIn("MUL", body(f), f)
        for f in ("qr16", "sqr16"):
            self.assertEqual(len(re.findall(r"\tDIV", body(f))), 1, f)
            self.assertNotIn("MUL", body(f), f)
        # The || of an overflow and compares: a branch on each (issue 27).
        self.assertNotRegex(body("md"), r"JN?B\tR\d+\.0")
        self.assertRegex(body("md"), r"JMP\tcc_C,")
        # The product divided where MULU left it.
        self.assertRegex(body("muldiv"), r"MULU\tR\d+, R\d+\n\tDIVLU\tR\d+")
        self.assertRegex(body("smuldiv"), r"MUL\tR\d+, R\d+\n\tDIVL\tR\d+")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class WordCompareTest(unittest.TestCase):
    """32-bit compares as branches on the words (or the high word alone),
    |a - b| as SUB and NEG, a difference and its sign from one SUB, and
    the sides of a select on a min or max computed on their own path."""

    OPS = {"lt": "<", "le": "<=", "gt": ">", "ge": ">=", "eq": "==", "ne": "!="}

    def source(self):
        src = ["typedef unsigned long ul;"]
        for name, op in self.OPS.items():
            for t, ty in (("s", "long"), ("u", "ul")):
                src.append(f"int br{t}{name}({ty} a, {ty} b, int x) {{ if (a {op} b) x += 3; return x; }}")
                src.append(f"int ad{t}{name}({ty} a, {ty} b, int x) {{ return x + (a {op} b); }}")
                src.append(f"int k{t}{name}({ty} a, int x) {{ return a {op} 0x12340000L ? x : 7; }}")
        src.append(r"""
int big(ul p, int x) { if (p > 0x7FFFUL) x = 7; return x; }
int fits(long q, int x) { if (q > 0x7FFF || q < -0x7FFF - 1) x = 9; return x; }
unsigned q15(unsigned a, unsigned b)
{ ul p = (ul)a * b; if (p & 0x80000000UL) return 0xFFFF; return (unsigned)(p >> 15); }
int q23(int a, int b)
{ long p = (long)a * b, s = p >> 23; if (s == 0 || s == -1) return (int)(p >> 8);
  return p < 0 ? (int)0x8000 : 0x7FFF; }
int lim(int a, int l) { if (l < 0) return a >= l ? a : l; return a > l ? l : a; }
unsigned abdu(unsigned a, unsigned b) { return a < b ? b - a : a - b; }
int abds(int a, int b) { return a > b ? a - b : b - a; }
int absv(int a) { return a < 0 ? -a : a; }
unsigned lerp(unsigned y0, unsigned y1, unsigned f)
{
    unsigned long p;
    if (y1 >= y0) {
        p = (unsigned long)(y1 - y0) * f;
        return y0 + (unsigned)((p + 0x8000U) >> 16);
    }
    p = (unsigned long)(y0 - y1) * f;
    return y0 - (unsigned)((p + 0x8000U) >> 16);
}
""")
        return "\n".join(src)

    def test_values(self):
        import operator
        import random
        rnd = random.Random(28)
        p = Program([self.source()])
        asm = p.asm[-1][1]
        M = 0xFFFF
        def s16(v):
            return v - 0x10000 if v & 0x8000 else v
        def s32(v):
            return v - (1 << 32) if v & 0x80000000 else v
        pyops = {"lt": operator.lt, "le": operator.le, "gt": operator.gt,
                 "ge": operator.ge, "eq": operator.eq, "ne": operator.ne}
        edge = [0, 1, 0xFFFF, 0x10000, 0x12340000, 0x1233FFFF, 0x12340001,
                0x7FFFFFFF, 0x80000000, 0xFFFFFFFF, 0xFFFF0000]
        pairs = [(a, b) for a in edge for b in edge]
        pairs += [(a, a ^ (1 << rnd.randrange(32))) for a in (rnd.randrange(1 << 32) for _ in range(20))]
        def call(name, a, b, x):
            regs, stack = place([[a & M, a >> 16], [b & M, b >> 16], [x]])
            return p.call_placed(name, regs, stack)[0]
        for name, op in pyops.items():
            for t in ("s", "u"):
                cv = s32 if t == "s" else (lambda v: v)
                for a, b in pairs:
                    want = op(cv(a), cv(b))
                    self.assertEqual(call(f"br{t}{name}", a, b, 5), 8 if want else 5, f"br{t}{name}({a:#x}, {b:#x})")
                    self.assertEqual(call(f"ad{t}{name}", a, b, 5), 6 if want else 5, f"ad{t}{name}({a:#x}, {b:#x})")
                for a in edge:
                    regs, stack = place([[a & M, a >> 16], [5]])
                    got = p.call_placed(f"k{t}{name}", regs, stack)[0]
                    self.assertEqual(got, 5 if op(cv(a), 0x12340000) else 7, f"k{t}{name}({a:#x})")
        for a in edge + [0x7FFF, 0x8000, 0xFFFF8000, 0xFFFF7FFF]:
            regs, stack = place([[a & M, a >> 16], [5]])
            self.assertEqual(p.call_placed("big", regs, stack)[0], 7 if a > 0x7FFF else 5)
            self.assertEqual(p.call_placed("fits", regs, stack)[0], 5 if -0x8000 <= s32(a) <= 0x7FFF else 9)
        vals = [0, 1, 2, 0x7F, 0x80, 0x7FFF, 0x8000, 0x8001, 0xFFFF, 0xB504, 0xB505]
        vals += [rnd.randrange(0x10000) for _ in range(10)]
        for a in vals:
            for b in vals:
                pr = a * b
                self.assertEqual(p.call("q15", a, b)[0], M if pr & 0x80000000 else (pr >> 15) & M)
                sp = s16(a) * s16(b)
                q = (s16(sp >> 8) if -1 <= sp >> 23 <= 0 else (-0x8000 if sp < 0 else 0x7FFF)) & M
                self.assertEqual(p.call("q23", a, b)[0], q, f"q23({a:#x}, {b:#x})")
                sa, sb = s16(a), s16(b)
                lim = (sa if sa >= sb else sb) if sb < 0 else (sb if sa > sb else sa)
                self.assertEqual(s16(p.call("lim", a, b)[0]), lim)
                self.assertEqual(p.call("abdu", a, b)[0], abs(a - b))
                self.assertEqual(p.call("abds", a, b)[0], abs(sa - sb) & M)
                f = (a * 7 + b) & M
                d = abs(b - a) * f + 0x8000 >> 16
                self.assertEqual(p.call("lerp", a, b, f)[0], (a + d if b >= a else a - d) & M)
            self.assertEqual(p.call("absv", a)[0], abs(s16(a)) & M)
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        # No 0/1 values: branches on the words, the high word's sign alone.
        self.assertRegex(body("q15"), r"JN?B\tR\d+\.15")
        self.assertNotIn("CMP", body("q15"))
        self.assertNotRegex(body("adslt"), r"MOV\tR\d+, #1\n")
        self.assertRegex(body("abdu"), r"SUB\tR\d+, R\d+\n\tJMP\tcc_NC, [^\n]+\n\tNEG")
        self.assertRegex(body("lerp"), r"SUB\tR\d+, R\d+\n\tJMP\tcc_UGE, [^\n]+\n(;[^\n]*\n)?\tNEG")
        self.assertRegex(body("lim"), r"JB\tR13\.15")
        self.assertEqual(body("lim").count("CMP"), 2)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class LinearFarTest(unittest.TestCase):
    """_mkfp(lin & 3FFFH, lin >> 14) of a linear address in a loop is read
    with EXTS hi, [lo] (no page made), byte by byte."""

    SRC = r"""
#include <c166.h>
unsigned char buf[16];
unsigned run(unsigned start, unsigned n)
{
  unsigned char *src = (unsigned char *)0xF800U;   /* DPP3: linear 0F800H */
  unsigned i, sum = 0;
  unsigned long lin = 0xF800UL + start;
  for (i = 0; i < 64; i++) src[i] = (unsigned char)(i * 7 + 3);
  for (i = 0; i < n; i++, lin++)
    buf[i] = *(const unsigned char _far *)_mkfp((unsigned)lin & 0x3FFF, (unsigned)(lin >> 14));
  for (i = 0; i < n; i++) sum = sum * 3 + buf[i];
  return sum;
}
"""

    def test_values(self):
        p = Program([self.SRC])
        body = p.asm[-1][1]
        self.assertIn("EXTS", body)
        for start, n in ((0, 16), (5, 10), (40, 16), (63, 1)):
            want = 0
            for i in range(n):
                want = (want * 3 + ((start + i) * 7 + 3) % 256) & 0xFFFF
            self.assertEqual(p.call("run", start, n)[0], want, (start, n))


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class DirectStoresTest(unittest.TestCase):
    """if (f) a = 0; else b = 0; as a direct store on each path, not one
    through a selected address (compiler issue 39)."""

    SRC = r"""
unsigned char a, b;
unsigned w1, w2;
unsigned run(unsigned f, unsigned x)
{
  a = 5; b = 6; w1 = 7; w2 = 8;
  if (f & 4) a = 0; else b = 0;
  if (x > 5) w1 = x; else w2 = x;
  return a | b << 4 | (w1 + w2) << 8;
}
"""

    def test_values(self):
        p = Program([self.SRC])
        body = p.asm[-1][1]
        self.assertIn("MOVB\tNOF _a, ZEROS", body)
        self.assertIn("MOVB\tNOF _b, ZEROS", body)
        for f in (0, 4, 0xFFFF):
            for x in (0, 5, 6, 0x100):
                a, b, w1, w2 = 5, 6, 7, 8
                if f & 4: a = 0
                else: b = 0
                if x > 5: w1 = x
                else: w2 = x
                self.assertEqual(p.call("run", f, x)[0], (a | b << 4 | (w1 + w2) << 8) & 0xFFFF, (f, x))


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class PutBitTest(unittest.TestCase):
    """_putbit as one instruction: BSET/BCLR for constants, BMOV/BMOVN from
    a bit of a word in memory or a register, CMP and BMOV from C or Z, and
    BSET/BCLR on the paths of an || that decides the value."""

    SRC = r"""
#include <c166.h>
#define D (*(volatile unsigned *)0xFD7AU)
#define S (*(volatile unsigned *)0xFD7CU)
#define TST(w, n) (((w) & (1U << (n))) != 0)
unsigned run(unsigned k, unsigned a, unsigned b, unsigned s)
{
  D = 0x5A5A; S = s;
  switch (k) {
  case 0: _putbit(1, D, 0); _putbit(0, D, 1); break;
  case 1: _putbit(TST(S, 14), D, 3); _putbit(!TST(S, 2), D, 4); break;
  case 2: _putbit(a < b, D, 5); _putbit(a >= 100, D, 6); break;
  case 3: _putbit(a == b, D, 7); _putbit(a != 5, D, 8); break;
  case 4: _putbit(a & 4, D, 9); _putbit((int)a > 0, D, 10); break;
  case 5: _putbit(!((a & 15) || (b & 0xE00F) || (s & 3)), D, 11); break;
  }
  return D;
}
"""

    def test_values(self):
        p = Program([self.SRC])
        body = p.asm[-1][1]
        for text in ("BMOV\t0FD7AH.3, 0FD7CH.14", "BMOVN\t0FD7AH.4, 0FD7CH.2",
                     ", C", ", Z", "BMOV\t0FD7AH.9, R"):
            self.assertIn(text, body)
        self.assertNotIn("___c166_putbit", body)
        def put(w, n, v):
            return (w | 1 << n) if v else (w & ~(1 << n))
        vals = [0, 1, 4, 5, 99, 100, 101, 0x8000, 0xFFFF, 0x4004, 0x000F, 0xE000]
        for k in range(6):
            for a in vals:
                for b in (0, 5, 100, 0xFFFF):
                    for s in (0, 0x4000, 0x0004, 0x4004, 3):
                        d = 0x5A5A
                        if k == 0: d = put(put(d, 0, 1), 1, 0)
                        if k == 1: d = put(put(d, 3, s >> 14 & 1), 4, not s >> 2 & 1)
                        if k == 2: d = put(put(d, 5, a < b), 6, a >= 100)
                        if k == 3: d = put(put(d, 7, a == b), 8, a != 5)
                        if k == 4: d = put(put(d, 9, a & 4), 10, 0 < a < 0x8000)
                        if k == 5: d = put(d, 11, not (a & 15 or b & 0xE00F or s & 3))
                        self.assertEqual(p.call("run", k, a, b, s)[0], d, (k, a, b, s))


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class AddCarryConstTest(unittest.TestCase):
    """x + k overflowing, tested as the ADD's carry with no compare of the
    sum with x (compiler issue 26 as written in Div_Ratio_U8_Sat)."""

    SRC = r"""
unsigned char ratio(unsigned a, unsigned b)
{
    unsigned q = (unsigned)(((unsigned long)a << 16) / b);
    if (__builtin_add_overflow(q, 0x80U, &q)) return 0xFF;
    return q >> 8;
}
unsigned sum_below(unsigned q) { unsigned s = q + 1000; return q > s ? 0xFFFF : s; }
"""

    def test_values(self):
        p = Program([self.SRC])
        asm = p.asm[-1][1]
        body = asm.split("_ratio?F")[1].split("ENDP")[0]
        self.assertIn("ADD\tR4, #128", body)
        self.assertNotIn("CMP", body)
        for a, b in ((1, 2), (0x7F, 0x80), (0x7FC0, 0x8000), (0xFFFF, 0xFFFF), (5, 0x1000), (0xFF7F, 0xFFFF)):
            if a >= b:
                continue
            q = (a << 16) // b
            want = 0xFF if q + 0x80 > 0xFFFF else ((q + 0x80) >> 8) & 0xFF
            self.assertEqual(p.call("ratio", a, b)[0] & 0xFF, want, (a, b))
        for q in (0, 1, 0xFC17, 0xFC18, 0xFC19, 0xFFFF):
            want = 0xFFFF if q + 1000 > 0xFFFF else q + 1000
            self.assertEqual(p.call("sum_below", q)[0], want, q)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class BitCountTest(unittest.TestCase):
    """__builtin_clz is PRIOR (16 for 0 tested apart), __builtin_ctz the
    PRIOR of the lowest set bit, __builtin_clzl the high word's or 16 plus
    the low word's (compiler issue 37)."""

    SRC = r"""
unsigned clz(unsigned x) { return x ? __builtin_clz(x) : 16; }
unsigned bits(unsigned x) { return x ? 16 - __builtin_clz(x) : 0; }
unsigned ctz(unsigned x) { return x ? __builtin_ctz(x) : 16; }
unsigned clzl(unsigned lo, unsigned hi)
{ unsigned long x = (unsigned long)hi << 16 | lo; return x ? __builtin_clzl(x) : 32; }
"""

    def test_values(self):
        p = Program([self.SRC])
        self.assertIn("PRIOR", p.asm[-1][1])
        vals = [0, 1, 2, 3, 0x80, 0xFF, 0x100, 0x7FFF, 0x8000, 0xFFFF, 0x1234, 0x0F00]
        vals += [1 << i for i in range(16)]
        for x in vals:
            self.assertEqual(p.call("clz", x)[0], 16 - x.bit_length())
            self.assertEqual(p.call("bits", x)[0], x.bit_length())
            ctz = (x & -x).bit_length() - 1 if x else 16
            self.assertEqual(p.call("ctz", x)[0], ctz)
            for h in (0, 1, 0x8000, x):
                v = h << 16 | x
                self.assertEqual(p.call("clzl", x, h)[0], 32 - v.bit_length())


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class MidBytesTest(unittest.TestCase):
    """Bits 8-23 of a 32-bit value as byte moves: from MDL and MDH after a
    multiply (MOVB RL4, 0FE0FH / MOVB RH4, 0FE0CH), between byte registers
    otherwise, and the high byte of a product as MOVBZ/MOVBS."""

    SRC = r"""
typedef unsigned long ul;
unsigned mid(unsigned a, unsigned b) { return (unsigned)((ul)a * b >> 8); }
int smid(int a, int b) { return (int)((long)a * b >> 8); }
unsigned hib(unsigned a, unsigned b) { return a * b >> 8; }
int shib(int a, int b) { return a * b >> 8; }
unsigned mdhb(unsigned a, unsigned b) { return (unsigned)((ul)a * b >> 24); }
unsigned q15(unsigned a, unsigned b) { return (unsigned)((ul)a * b >> 15); }
unsigned b3(unsigned x, unsigned y) { return y + ((x >> 3) & 1); }
unsigned cl(unsigned a, unsigned b) { return a < b; }
unsigned ssub(unsigned a, unsigned b)
{ unsigned r = a - b; if (r & 0x8000U) return a < b ? r : 0x7FFF; return a < b ? 0x8000 : r; }
unsigned cg(unsigned a, unsigned b) { return a >= b; }
unsigned ck(unsigned a) { return (a > 100) * 7 + (a <= 0xFFFE); }
unsigned sel6(unsigned x, unsigned y) { return ((x & 0x40) ? 1 : 0) - y; }
unsigned nsel6(unsigned x, unsigned y) { return ((x & 0x40) ? 0 : 1) + y; }
int s15(int a, int b) { return (int)((long)a * b >> 15); }
unsigned h1(unsigned a, unsigned b) { return (unsigned)(((ul)b << 16 | a) >> 1); }
ul sq(unsigned a) { return (ul)a * a + 3; }
unsigned midsq(unsigned a) { return (unsigned)(sq(a) >> 8); }
unsigned sat(unsigned a, unsigned b)
{ ul p = (ul)a * b; return p >> 24 ? 0xFFFF : (unsigned)(p >> 8); }
int sgn(int a, unsigned b)
{ if (a < 0) return (int)(0U - (unsigned)((ul)(0U - (unsigned)a) * b >> 8));
  return (int)((ul)(unsigned)a * b >> 8); }
"""

    def test_values(self):
        import random
        rnd = random.Random(32)
        p = Program([self.SRC])
        asm = p.asm[-1][1]
        M = 0xFFFF
        def s16(v):
            return v - 0x10000 if v & 0x8000 else v
        vals = [0, 1, 0xFF, 0x100, 0x7FFF, 0x8000, 0x8001, 0xFFFF, 0x1234]
        vals += [rnd.randrange(0x10000) for _ in range(12)]
        for a in vals:
            self.assertEqual(p.call("midsq", a)[0], ((a * a + 3) >> 8) & M)
            for b in vals:
                pr, sp = a * b, s16(a) * s16(b)
                self.assertEqual(p.call("mid", a, b)[0], (pr >> 8) & M)
                self.assertEqual(p.call("smid", a, b)[0], (sp >> 8) & M)
                self.assertEqual(p.call("hib", a, b)[0], (pr & M) >> 8)
                self.assertEqual(p.call("shib", a, b)[0], (s16(pr & M) >> 8) & M)
                self.assertEqual(p.call("mdhb", a, b)[0], pr >> 24)
                self.assertEqual(p.call("q15", a, b)[0], (pr >> 15) & M)
                self.assertEqual(p.call("b3", a, b)[0], (b + ((a >> 3) & 1)) & M)
                self.assertEqual(p.call("cl", a, b)[0], int(a < b))
                r = (a - b) & M
                want = (r if a < b else 0x7FFF) if r & 0x8000 else (0x8000 if a < b else r)
                self.assertEqual(p.call("ssub", a, b)[0], want, f"ssub({a:#x}, {b:#x})")
                self.assertEqual(p.call("cg", a, b)[0], int(a >= b))
                self.assertEqual(p.call("ck", a)[0], (a > 100) * 7 + (a <= 0xFFFE))
                self.assertEqual(p.call("sel6", a, b)[0], ((1 if a & 0x40 else 0) - b) & M)
                self.assertEqual(p.call("nsel6", a, b)[0], ((0 if a & 0x40 else 1) + b) & M)
                self.assertEqual(p.call("s15", a, b)[0], (sp >> 15) & M)
                self.assertEqual(p.call("h1", a, b)[0], ((b << 16 | a) >> 1) & M)
                self.assertEqual(p.call("sat", a, b)[0], M if pr >> 24 else (pr >> 8) & M)
                m = (abs(s16(a)) & M) * b >> 8
                self.assertEqual(p.call("sgn", a, b)[0], (-m if s16(a) < 0 else m) & M, f"sgn({a:#x}, {b:#x})")
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        for f in ("mid", "smid"):
            self.assertRegex(body(f), r"MOVB\tRL4, 0FE0FH\n\tMOVB\tRH4, 0FE0CH")
            self.assertNotIn("SHL", body(f))
        self.assertIn("MOVBZ\tR4, 0FE0FH", body("hib"))
        self.assertIn("MOVBS\tR4, 0FE0FH", body("shib"))
        self.assertRegex(body("q15"), r"SHL\tR\d+, #1\n\tBMOV\tR\d+\.0, R\d+\.15")
        self.assertRegex(body("midsq"), r"MOVB\tRL4, RH4\n\tMOVB\tRH4, RL5")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class SearchExitTest(unittest.TestCase):
    """After a search loop, a compare of the same operands reuses the
    loop's flags: a select's constant goes onto the edge that needs it,
    and selects on the same condition share one branch."""

    SRC = r"""
#include <c166.h>
#define RD8(pag, o) (*(const unsigned char _far *)_mkfp((o), (pag)))
unsigned eq8(unsigned pag, unsigned p, unsigned x)
{
    unsigned a;
    x &= 0xFF;
    do { p -= 1; a = RD8(pag, p); } while (x < a);
    return x == a ? 0 : p;
}
int g;
unsigned eqn(const unsigned char *p, unsigned char x)
{
    unsigned char a;
    do { a = *--p; } while (x < a);
    if (x == a) { g = 5; return 3; }
    g = 1;
    return 7;
}
unsigned char tab[8] = { 2, 5, 9, 9, 20, 40, 41, 200 };
unsigned eqnt(unsigned char x) { unsigned r = eqn(tab + 8, x); return r * 16 + g; }
"""

    def test_values(self):
        p = Program([self.SRC])
        asm = p.asm[-1][1]
        tab = [2, 5, 9, 9, 20, 40, 41, 200]
        for x in range(0, 256, 3):
            if x < 2:
                continue    # the loop would run past the table
            i = max(i for i in range(8) if tab[i] <= x)
            eq = tab[i] == x
            self.assertEqual(p.call("eqnt", x)[0], 3 * 16 + 5 if eq else 7 * 16 + 1, f"eqn({x})")
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        # One compare: the loop's.
        self.assertEqual(body("eq8").count("CMPB"), 1)
        self.assertRegex(body("eq8"), r"JMP\tcc_ULT, [^\n]+\n(;[^\n]*\n)?\tJMP\tcc_NE")
        self.assertEqual(body("eqn").count("CMP"), 1)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class VolatileBitsTest(unittest.TestCase):
    """A bit of a flag word set or cleared by a condition, which the
    optimiser merges into one read-modify-write, is one BSET/BCLR on each
    path (an interrupt may change the other bits in between)."""

    SRC = r"""
#define flags (*(volatile unsigned int *)0xFD3AU)
#define a (*(volatile unsigned int *)0xFD46U)
#define b (*(volatile unsigned int *)0xFD48U)
void setbit(unsigned char f) { if (f) flags |= 1U << 2; else flags &= ~(1U << 2); }
void f(int x, int y) { if (x) { a |= 32; return; } if (y) b |= 32; }
void g(int x) { if (x) a |= 32; else b |= 32; }
void k(int x, int y) { if (x) flags |= 4; else if (y) flags &= ~4; else flags |= 8; }
unsigned t_setbit(unsigned char c, unsigned v) { flags = v; setbit(c); return flags; }
unsigned t_f(int x, int y, unsigned v) { a = v; b = ~v; f(x, y); return a ^ b; }
unsigned t_g(int x, unsigned v) { a = v; b = ~v; g(x); return a ^ b; }
unsigned t_k(int x, int y, unsigned v) { flags = v; k(x, y); return flags; }
"""

    def test_values(self):
        p = Program([self.SRC])
        asm = p.asm[-1][1]
        M = 0xFFFF
        for v in (0, 0xFFFF, 0x1234, 0x0004, 0xFFFB, 0x0028):
            for c in (0, 1):
                self.assertEqual(p.call("t_setbit", c, v)[0], v | 4 if c else v & ~4 & M)
                for y in (0, 1):
                    a, b = v, ~v & M
                    if c:
                        a |= 32
                    elif y:
                        b |= 32
                    self.assertEqual(p.call("t_f", c, y, v)[0], a ^ b)
                    w = v | 4 if c else (v & ~4 & M if y else v | 8)
                    self.assertEqual(p.call("t_k", c, y, v)[0], w)
                a, b = (v | 32, ~v & M) if c else (v, ~v & M | 32)
                self.assertEqual(p.call("t_g", c, v)[0], a ^ b)
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        for name, ops in (("setbit", ["BSET\t0FD3AH.2", "BCLR\t0FD3AH.2"]),
                          ("f", ["BSET\t0FD46H.5", "BSET\t0FD48H.5"]),
                          ("g", ["BSET\t0FD46H.5", "BSET\t0FD48H.5"]),
                          ("k", ["BSET\t0FD3AH.2", "BCLR\t0FD3AH.2", "BSET\t0FD3AH.3"])):
            for op in ops:
                self.assertIn(op, body(name))
            # No read of a flag word into a register.
            self.assertNotRegex(body(name), r"MOV\tR\d+, (0FD|\[)")
            self.assertNotRegex(body(name), r"(OR|AND)\tR\d+, 0FD")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class Usr0ResultTest(unittest.TestCase):
    """A _Bool result in USR0 set straight from a bit (BMOV/BMOVN USR0,
    Rw.n or a flag word's bit), and a branch on one as JB/JNB USR0."""

    SRC = r"""
#define fw (*(volatile unsigned *)0xFD50U)
#define _Bool __attribute__((noinline)) _Bool
_Bool bit6(unsigned x) { return (x >> 6) & 1; }
_Bool nbit6(unsigned x) { return !(x & 0x40); }
_Bool fbit(void) { return (fw >> 10) & 1; }
_Bool fbyte(void) { return *(volatile unsigned char *)0xFD51U & 4; }
_Bool blt(unsigned a, unsigned b) { return a < b; }
_Bool bge(unsigned a, unsigned b) { return a >= b; }
_Bool bgtk(unsigned a) { return a > 100; }
unsigned t, g;
_Bool longer(unsigned v)
{ if (v < t || v == 0) return 0; if (t == 0) g = 7; t = v; return 1; }
#undef _Bool
unsigned t_bit6(unsigned x) { return bit6(x) ? 11 : 22; }
unsigned t_nbit6(unsigned x) { if (!nbit6(x)) return 33; return 44; }
unsigned t_fbit(unsigned v) { fw = v; return fbit() ? 1 : 2; }
unsigned t_fbyte(unsigned v) { fw = v; return fbyte() ? 1 : 2; }
unsigned t_cmp(unsigned a, unsigned b) { return blt(a, b) * 4 + bge(a, b) * 2 + bgtk(a); }
unsigned t_longer(unsigned t0, unsigned v)
{ t = t0; g = 0; return longer(v) * 4 + (t == v) * 2 + (g == 7); }
"""

    def test_values(self):
        p = Program([self.SRC])
        asm = p.asm[-1][1]
        for v in (0, 0xFFFF, 0x0040, 0xFFBF, 0x0400, 0xFBFF, 0x1234):
            self.assertEqual(p.call("t_bit6", v)[0], 11 if v & 0x40 else 22)
            self.assertEqual(p.call("t_nbit6", v)[0], 33 if v & 0x40 else 44)
            self.assertEqual(p.call("t_fbit", v)[0], 1 if v & 0x400 else 2)
            self.assertEqual(p.call("t_fbyte", v)[0], 1 if v & 0x400 else 2)
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        self.assertIn("BMOV\tUSR0, R12.6", body("bit6"))
        self.assertIn("BMOVN\tUSR0, R12.6", body("nbit6"))
        self.assertIn("BMOV\tUSR0, 0FD50H.10", body("fbit"))
        self.assertIn("BMOV\tUSR0, 0FD50H.10", body("fbyte"))
        for a in (0, 99, 100, 101, 0xFFFF):
            for b_ in (0, 100, 0xFFFF):
                want = (a < b_) * 4 + (a >= b_) * 2 + (a > 100)
                self.assertEqual(p.call("t_cmp", a, b_)[0], want, f"t_cmp({a}, {b_})")
        self.assertIn("BMOV\tUSR0, C", body("blt"))
        # A constant on each path (compiler issue 35).
        for t0 in (0, 5, 100):
            for v in (0, 4, 5, 6, 100, 0xFFFF):
                ok = not (v < t0 or v == 0)
                want = ok * 4 + ((v if ok else t0) == v) * 2 + (ok and t0 == 0)
                self.assertEqual(p.call("t_longer", t0, v)[0], want, f"t_longer({t0}, {v})")
        self.assertIn("BSET\tUSR0", body("longer"))
        self.assertIn("BCLR\tUSR0", body("longer"))
        self.assertIn("BMOVN\tUSR0, C", body("bge"))
        self.assertRegex(body("t_bit6"), r"J(N?)B\tUSR0")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class CheckedDivisionTest(unittest.TestCase):
    """A 32 / 16-bit division used only where its quotient fits 16 bits:
    DIVL/DIVLU and a jump on V, no runtime call. The quotients at the
    edges of 16 bits on both sides."""

    SRC = r"""
int q14(int a, int b)
{
    long q = (long)a * b / 0x4000L;
    if ((long)(int)q != q)
        return (a < 0) != (b < 0) ? (int)0x8000 : 0x7FFF;
    return (int)q;
}
int muldiv(int a, int b, int c)
{
    long q = (long)a * b / c;
    if (q > 32767 || q < -32768)
        return 12345;
    return (int)q;
}
unsigned muldivu(unsigned a, unsigned b, unsigned c)
{
    unsigned long q = (unsigned long)a * b / c;
    if (q > 0xFFFF) return 0xFFFF;
    return (unsigned)q;
}
unsigned guarded(unsigned a, unsigned b, unsigned c)
{
    unsigned long p = (unsigned long)a * b;
    if (c > (unsigned)(p >> 16))
        return (unsigned)(p / c) ^ (unsigned)(p % c);
    return 0xFFFF;
}
int divl(long x, int c)
{
    long q = x / c;
    if (q != (int)q) return -7;
    return (int)q;
}
"""

    def test_values(self):
        import random
        rnd = random.Random(35)
        p = Program([self.SRC])
        asm = p.asm[-1][1]
        M = 0xFFFF
        def s16(v):
            return v - 0x10000 if v & 0x8000 else v
        def tdiv(x, y):
            q = abs(x) // abs(y)
            return q if (x < 0) == (y < 0) else -q
        vals = [1, 2, 3, 0x7FFF, 0x8000, 0x8001, 0xFFFF, 0x4000, 0xC000, 0x100, 0xFF00]
        vals += [rnd.randrange(0x10000) for _ in range(8)]
        for a in vals:
            for b in vals:
                sa, sb = s16(a), s16(b)
                q = tdiv(sa * sb, 0x4000)
                want = q & M if -32768 <= q <= 32767 else (0x8000 if (sa < 0) != (sb < 0) else 0x7FFF)
                self.assertEqual(p.call("q14", a, b)[0], want, f"q14({sa}, {sb})")
                for c in (b, 0x4000, 0xFFFF, 1, 3):
                    if c == 0:
                        continue
                    q = tdiv(sa * sb, s16(c))
                    want = q & M if -32768 <= q <= 32767 else 12345
                    self.assertEqual(p.call("muldiv", a, b, c)[0], want, f"muldiv({sa}, {sb}, {s16(c)})")
                    q = a * b // c
                    self.assertEqual(p.call("muldivu", a, b, c)[0], min(q, M))
                for c in (b, 0xFFFF, 0x8000, a | 1):
                    pr = a * b
                    want = (pr // c ^ pr % c) & M if c > pr >> 16 else M
                    self.assertEqual(p.call("guarded", a, b, c)[0], want, f"guarded({a}, {b}, {c})")
        self.assertIn("DIVLU", asm.split("_guarded?F")[1].split("ENDP")[0])
        self.assertNotIn("CALL", asm.split("_guarded?F")[1].split("ENDP")[0])
        # Quotients exactly at the edges.
        for c in (1, 2, 3, 7, 0x7FFF, 0xFFFF, 0xFFFE, 0x8000):
            sc = s16(c)
            for q in (32767, 32768, -32768, -32769, 0, -1, 65535, 65536):
                for r in (0, 1, -1):
                    x = q * sc + (r if abs(r) < abs(sc) else 0)
                    if not -2**31 <= x < 2**31:
                        continue
                    qq = tdiv(x, sc)
                    want = qq & M if -32768 <= qq <= 32767 else (-7 & M)
                    regs, stack = place([[x & M, (x >> 16) & M], [c]])
                    self.assertEqual(p.call_placed("divl", regs, stack)[0], want, f"divl({x}, {sc})")
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        for f in ("q14", "muldiv", "divl"):
            self.assertIn("DIVL\t", body(f))
            self.assertRegex(body(f), r"JMP\tcc_N?V")
            self.assertNotIn("CALL", body(f))
        self.assertIn("DIVLU\t", body("muldivu"))


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class MinMaxSignTest(unittest.TestCase):
    """min/max with 0, 7FFFH and 8000H as sign tests (no CMP after the
    move), and an argmax whose max and index share one compare."""

    SRC = r"""
int max0(int a) { return a < 0 ? 0 : a; }
int satneg(int a) { return a < 0 ? 0x7FFF : a; }
unsigned umx(unsigned a) { return a < 0x8000 ? 0x8000 : a; }
int smax(int a, int b) { return a > b ? a : b; }
unsigned umin(unsigned a, unsigned b) { return a < b ? a : b; }
unsigned w[6];
unsigned argmax(const unsigned *p, unsigned n)
{
    const unsigned *q = p, *best = p;
    unsigned max = 0;
    do {
        if (*q >= max) { max = *q; best = q; }
        q++;
    } while (--n);
    return (unsigned)(best - p);
}
unsigned t_argmax(unsigned a, unsigned b, unsigned c, unsigned d)
{ w[0] = a; w[1] = b; w[2] = c; w[3] = d; w[4] = b; return argmax(w, 5); }
"""

    def test_values(self):
        import random
        rnd = random.Random(36)
        p = Program([self.SRC])
        asm = p.asm[-1][1]
        M = 0xFFFF
        def s16(v):
            return v - 0x10000 if v & 0x8000 else v
        vals = [0, 1, 0x7FFE, 0x7FFF, 0x8000, 0x8001, 0xFFFF, 0x1234, 0xC000]
        for a in vals:
            self.assertEqual(p.call("max0", a)[0], 0 if a & 0x8000 else a)
            self.assertEqual(p.call("satneg", a)[0], 0x7FFF if a & 0x8000 else a)
            self.assertEqual(p.call("umx", a)[0], max(a, 0x8000))
            for b in vals:
                self.assertEqual(p.call("smax", a, b)[0], max(s16(a), s16(b)) & M)
                self.assertEqual(p.call("umin", a, b)[0], min(a, b))
        for _ in range(60):
            xs = [rnd.choice([0, 5, 5, 9, 0xFFFF, rnd.randrange(0x10000)]) for _ in range(4)]
            arr = xs + [xs[1]]
            best = max(i for i in range(5) if arr[i] == max(arr))
            self.assertEqual(p.call("t_argmax", *xs)[0], best, f"argmax({arr})")
        def body(name):
            return asm.split(f"_{name}?F")[1].split("ENDP")[0]
        for f in ("max0", "satneg"):
            self.assertNotIn("CMP", body(f))
        self.assertEqual(len(re.findall(r"\tCMP\tR\d+, R", body("argmax"))), 1)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class LogicBranchTest(unittest.TestCase):
    """Selects and branches on a && b / a || b as a jump per condition."""

    SRC = r"""
#define flags (*(volatile unsigned *)0xFD2CU)
#define out (*(volatile unsigned *)0xFD10U)
unsigned req, sub;
void lim(unsigned t)
{
    int l = (flags & (1U << 12)) && t < sub;
    req = l ? t : sub;
    if (l) out |= 8; else out &= ~8;
}
unsigned t_lim(unsigned f, unsigned t, unsigned s)
{ flags = f; sub = s; out = 0x5555; lim(t); return req ^ (out << 1); }
unsigned orsel(unsigned a, unsigned b, unsigned x, unsigned y)
{ return (a > 10 || b == 3) ? x : y; }
"""

    def test_values(self):
        p = Program([self.SRC])
        asm = p.asm[-1][1]
        M = 0xFFFF
        for f in (0, 0x1000, 0xFFFF, 0xEFFF):
            for t in (0, 5, 9, 0xFFFF):
                for s_ in (0, 5, 9, 0x8000):
                    l = bool(f & 0x1000) and t < s_
                    req = t if l else s_
                    out = (0x5555 | 8) if l else (0x5555 & ~8)
                    self.assertEqual(p.call("t_lim", f, t, s_)[0], (req ^ (out << 1)) & M)
        for a in (0, 10, 11, 0xFFFF):
            for b in (0, 3, 4):
                self.assertEqual(p.call("orsel", a, b, 111, 222)[0], 111 if (a > 10 or b == 3) else 222)
        body = asm.split("_lim?F")[1].split("ENDP")[0]
        self.assertNotIn("AND", body)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class FarHugeVariablesTest(unittest.TestCase):
    """_huge and _far variables in the 5WY19's external RAM (chip select 2
    mapped at 90000H), their initial values and constants in flash, set up
    by __cstart."""

    SOURCE = r"""
_huge int htab[4] = {11, 22, 33, 44};
_huge long hzero[50];
const _huge char hmsg[] = "huge";
_far int fvar = 7;
_far int fzero[3];
const _far int fconst[2] = {10, 20};
int _huge *hp = &htab[2];
volatile int i = 3;
int main(void) {
  int fail = 0;
  if (htab[1] != 22) fail |= 1;
  if (hzero[49] != 0 || hzero[i] != 0) fail |= 2;
  if (hmsg[i] != 'e') fail |= 4;
  if (fvar != 7 || fzero[2] != 0) fail |= 8;
  if (fconst[i - 2] != 20) fail |= 16;
  if (*hp != 33) fail |= 32;
  htab[i] = 99;
  fzero[1] = 1234;
  hzero[i] = 100000;
  if (htab[3] != 99 || fzero[1] != 1234 || hzero[3] != 100000) fail |= 64;
  return fail;
}
"""

    def test_variables_above_64k(self):
        image = bytes(0x80000 * [0xFF])
        p = Program(
            [self.SOURCE],
            "-Os",
            startup=True,
            image=image,
            board="5wy19",
            classes={
                "CPROGRAM": [(0x10000, 0x1FFFF)],
                "CNEARROM": [(0x8000, 0xBFFF)],
                "CNEAR": [(0xF600, 0xF9FF)],
                "CHUGE": [(0x90000, 0x93FFF)],
                "CFAR": [(0x94000, 0x97FFF)],
                "CHUGEROM": [(0x20000, 0x2FFFF)],
                "CFARROM": [(0x30000, 0x33FFF)],
            },
        )
        self.assertEqual(p.address("_htab") >> 16, 9)
        self.assertEqual(p.address("_fvar") >> 16, 9)
        self.assertEqual(p.address("_hmsg") >> 16, 2)
        s = p.simulator()
        s.sfr["ADDRSEL2"] = 0x0904  # 64 KB at 90000H
        s.sfr["BUSCON2"] = 0x0480  # BUSACT2, 16-bit demultiplexed
        s.write(0x90000, b"\xA5" * 0x8000)  # RAM starts out as garbage
        push_return(s)
        s.r[0] = USER_STACK
        s.break_at(HALT)
        s.pc = p.address("__cstart")
        s.cont(1000000)
        self.assertEqual(s.pc, HALT)
        self.assertEqual(s.r[4], 0)  # a bit per failed check
        self.assertEqual(s.read16(p.address("_htab") + 6), 99)
        asm = p.asm[-1][1]
        self.assertIn("EXTS\t#SEG (_htab+2), #1", asm)
        self.assertIn("EXTS\t#SEG _fvar, #1", asm)


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class FarCodeTest(unittest.TestCase):
    """The small memory model (TASKING's): functions are far, called with
    CALLS and returning with RETS, and function pointers are segment offset
    and segment. Here code lies in segments 1 and 3 of the 5WY19's flash."""

    MAIN = r"""
typedef int (*fn)(int);
extern const fn ops[2];
int far_add(int a, int b);
static int twice(int x) { return x + x; }      /* near: CALL/RET */
int call(fn f, int x) { return f(x); }          /* through __c166_icall */
int test(int x) {
  return far_add(x, 1000) + call(ops[0], x) + ops[1](x) + twice(x);
}
int fpsize(void) { return sizeof(fn); }
"""
    OTHER = r"""
typedef int (*fn)(int);
int far_add(int a, int b) { return a + b; }
static int square(int x) { return x * x; }
static int negate(int x) { return -x; }
const fn ops[2] = { square, negate };
"""

    def test_calls_across_segments(self):
        image = bytes(0x80000 * [0xFF])
        p = Program(
            [self.MAIN, self.OTHER],
            "-Os",
            image=image,
            board="5wy19",
            classes={
                "CPROGRAM": [(0x10000, 0x1FFFF)],
                "CNEARROM": [(0x8000, 0xBFFF)],
                "CNEAR": [(0xF900, 0xF9FF)],
            },
            sections={"M1_PR": 0x30000},
        )
        self.assertEqual(p.address("_test") >> 16, 1)
        self.assertEqual(p.address("_far_add") >> 16, 3)
        lo, _, _ = p.call("test", 7)
        self.assertEqual(lo, (7 + 1000) + 49 + (-7 & 0xFFFF) + 14 & 0xFFFF)
        self.assertEqual(p.call("fpsize")[0], 4)
        asm = p.asm[1][1]  # m0
        self.assertIn("CALLS\tSEG _far_add, SOF _far_add", asm)
        self.assertIn("CALLS\tSEG ___c166_icall, SOF ___c166_icall", asm)
        self.assertIn("RETS", asm)
        # openc166 assembles all of it without a warning (OC35: this test
        # has no variables for the CNEAR range).
        self.assertEqual([w for w in p.result.warnings if w.code != "OC35"], [])

    def test_tiny_model(self):
        p = Program([CompiledCodeTest.SOURCE], "-Os", tiny=True)
        self.assertEqual(p.call("fib", 10)[0], 55)
        self.assertEqual(p.call("call_five")[0], 10010)
        self.assertNotIn("RETS", p.asm[-1][1])


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class FarDataModelsTest(unittest.TestCase):
    """The medium and large memory models (TASKING's): data is far.
    Unqualified pointers are 32-bit and variables go into the huge
    sections, here in the 5WY19's external RAM at 90000H; locals stay on
    the near user stack, and their addresses are made far through the DPPs.
    Medium's code is near, large's far."""

    SOURCE = r"""
#include <stdarg.h>
struct rec { int a; long b; char name[6]; };
struct rec recs[3] = {{1, 100000, "one"}, {2, -5, "two"}};
struct rec copy;
int zeros[40];
const char text[] = "far text";
_near int nearvar = 77;
_system int sysvar;
int *gp = &zeros[5];
static int twice(int x) { return 2 * x; }
int (*fp)(int) = twice;
volatile int three = 3;

int sum(int n, ...) {
  va_list ap;
  va_start(ap, n);
  int t = 0;
  while (n--)
    t += va_arg(ap, int);
  va_end(ap);
  return t;
}
long lsum(int n, ...) {
  va_list ap;
  va_start(ap, n);
  long t = 0;
  while (n--)
    t += va_arg(ap, long);
  va_end(ap);
  return t;
}
int count(const char *s, char c) { int n = 0; while (*s) n += *s++ == c; return n; }
void fill(int *p, int n, int v) { while (n--) *p++ = v; }

int main(void) {
  int fail = 0;
  int local[8];
  if (recs[0].b != 100000 || recs[1].b != -5 || recs[2].a != 0) fail |= 1;
  copy = recs[1];
  if (copy.a != 2 || copy.name[1] != 'w') fail |= 2;
  if (count(text, 'a') != 1 || count(text, 't') != 2 || text[three] != ' ') fail |= 4;
  fill(local, 8, 9);                  /* a local through a far pointer */
  fill(zeros + three, 2, 5);
  if (local[7] != 9 || zeros[4] != 5 || zeros[5] != 0 || *gp != 0) fail |= 8;
  if (sum(3, 1, 2, 3) != 6 || lsum(2, 70000L, 5L) != 70005) fail |= 16;
  if (fp(21) != 42 || nearvar != 77) fail |= 32;
  sysvar += 5;
  if (sysvar != 5) fail |= 64;
  if (sizeof(int *) != 4 || sizeof(fp) != (_MODEL == 'm' ? 2 : 4)) fail |= 128;
  return fail;
}
"""

    def run_model(self, model, opt):
        image = bytes(0x80000 * [0xFF])
        code = (0x1000, 0x7FFF) if model == "medium" else (0x10000, 0x1FFFF)
        p = Program(
            [self.SOURCE],
            opt,
            startup=True,
            image=image,
            board="5wy19",
            model=model,
            classes={
                "CPROGRAM": [code],
                "CNEARROM": [(0x8000, 0xBFFF)],
                "CNEAR": [(0xF600, 0xF9FF)],
                "CHUGE": [(0x90000, 0x93FFF)],
                "CHUGEROM": [(0x20000, 0x2FFFF)],
            },
        )
        self.assertEqual(p.address("_recs") >> 16, 9)
        self.assertEqual(p.address("_text") >> 16, 2)
        self.assertEqual(p.address("_nearvar") >> 16, 0)
        s = p.simulator()
        s.sfr["ADDRSEL2"] = 0x0904  # 64 KB at 90000H
        s.sfr["BUSCON2"] = 0x0480  # BUSACT2, 16-bit demultiplexed
        s.write(0x90000, b"\xA5" * 0x8000)  # RAM starts out as garbage
        push_return(s, far=p.far_code)
        s.r[0] = USER_STACK
        s.break_at(HALT)
        s.pc = p.address("__cstart")
        stop = s.cont(2000000)
        self.assertEqual(s.pc, HALT, stop)
        self.assertEqual(s.r[4], 0)  # a bit per failed check
        self.assertEqual(s.read16(p.address("_copy")), 2)
        return p

    def test_medium(self):
        for opt in ("-O0", "-Os"):
            with self.subTest(opt=opt):
                asm = self.run_model("medium", opt).asm[-1][1]
                self.assertIn("CALL\t_sum", asm)
                self.assertNotIn("CALLS", asm)

    def test_large(self):
        for opt in ("-O0", "-Os"):
            with self.subTest(opt=opt):
                asm = self.run_model("large", opt).asm[-1][1]
                self.assertIn("CALLS\tSEG _sum, SOF _sum", asm)


# Where the C library tests put things on the 5WY19: code below 64 KB for
# the near-code models, at 10000H for the far ones; near data in the
# internal RAM; far data in the external RAM at 90000H.
def libc_program(sources, model, opt="-Os", big=False):
    code = [(0x1000, 0x7FFF)] if model in ("tiny", "medium") else [(0x10000, 0x1FFFF)]
    near_rom = [(0x8000, 0xBFFF)]
    near_ram = [(0xF200, 0xF9FF)]
    if big:  # all the math functions: code in six segments, and the C167CS's
        assert model == "large"  # XRAM2 for their user stack
        code = [(0x10000, 0x1FFFF), (0x30000, 0x7FFFF)]
        near_ram = [(0xC000, 0xD7FF)] + near_ram
    return Program(
        sources,
        opt,
        startup=True,
        image=bytes(0x80000 * [0xFF]),
        board="5wy19",
        model=model,
        classes={
            "CPROGRAM": code,
            "CNEARROM": near_rom,
            "CNEAR": near_ram,
            "CHUGE": [(0x90000, 0x93FFF)],
            "CHUGEROM": [(0x20000, 0x2FFFF)],
        },
    )


def run_cstart(p, instructions=3000000):
    """Calls __cstart as a loader would; returns the simulator at the end.
    The watchdog is frozen: the library does not service it, and the 64-bit
    divisions of printf("%lld") take longer than its period."""
    s = p.simulator()
    s.watchdog_frozen = True
    s.sfr["ADDRSEL2"] = 0x0904  # 64 KB of external RAM at 90000H
    s.sfr["BUSCON2"] = 0x0480
    s.sfr["SYSCON"] |= 0x0004  # XPEN: the on-chip XRAM
    s.sfr["XPERCON"] |= 0x0800  # XRAM2 at 0C000H
    push_return(s, far=p.far_code)
    s.r[0] = USER_STACK
    for reg in (6, 7, 8, 9):
        s.r[reg] = 0x1100 * reg
    s.break_at(HALT)
    s.pc = p.address("__cstart")
    stop = s.cont(instructions)
    # A trap runs on through the empty vectors into HALT too: R0 tells.
    if s.pc != HALT or s.r[0] != USER_STACK:
        raise AssertionError(f"__cstart did not return: {stop}, pc={s.pc:06X}, "
                             f"R0={s.r[0]:04X}, TFR={s.sfr['TFR']:04X}")
    return s


MODELS = ("tiny", "small", "medium", "large", "huge")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class CLibraryTest(unittest.TestCase):
    """openc166's C library (runtime/libc, headers in runtime/include) in
    every memory model."""

    # Output goes to the program's own _write, so the library's (ASC0) is
    # not linked; a small heap of its own, too.
    SOURCE = r"""
#include <ctype.h>
#include <errno.h>
#include <setjmp.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

char out[64];
int outn;
size_t _write(int fd, char *b, size_t n) {
  for (size_t i = 0; i < n; i++)
    if (outn < (int)sizeof out)
      out[outn++] = b[i];
  return n;
}
char __c166_heap[300];
const size_t __c166_heap_size = sizeof __c166_heap;

static jmp_buf jb;
static int cmp(const void *a, const void *b) {
  return *(const int *)a - *(const int *)b;
}
static void deep(int n) {
  if (n == 0)
    longjmp(jb, 42);
  deep(n - 1);
}

int main(void) {
  int fail = 0;
  char buf[80];
  strcpy(buf, "hello");
  strcat(buf, ", world");
  if (strlen(buf) != 12 || strcmp(buf, "hello, world") ||
      strncmp(buf, "help", 3) || !strncmp(buf, "help", 4))
    fail |= 1;
  if (strchr(buf, 'o') != buf + 4 || strrchr(buf, 'o') != buf + 8 ||
      strstr(buf, "wor") != buf + 7 || strpbrk(buf, " ,") != buf + 5 ||
      strspn(buf, "hel") != 4 || strcspn(buf, ",") != 5)
    fail |= 2;
  char tok[] = "a,b;;c";
  char *t1 = strtok(tok, ",;"), *t2 = strtok(NULL, ",;");
  char *t3 = strtok(NULL, ",;"), *t4 = strtok(NULL, ",;");
  if (strcmp(t1, "a") || strcmp(t2, "b") || strcmp(t3, "c") || t4)
    fail |= 4;
  snprintf(buf, sizeof buf, "[%5d|%-4x|%04X|%+d|%s|%.2s|%c|%lu|%lld|%%|%o|%#x|%.3d]",
           -42, 255, 0xbeef, 7, "str", "abc", 'Z', 4000000000UL,
           -1234567890123LL, 8, 255, 5);
  if (strcmp(buf, "[  -42|ff  |BEEF|+7|str|ab|Z|4000000000|-1234567890123|%|10|0xff|005]"))
    fail |= 8;
  if (snprintf(buf, 4, "%ld", 123456L) != 6 || strcmp(buf, "123"))
    fail |= 16;
  char *end;
  if (strtol("  -0x1F!", &end, 0) != -31 || *end != '!' ||
      strtoul("777", NULL, 8) != 511 || atoi("123") != 123 ||
      strtoll("9223372036854775807", NULL, 10) != 9223372036854775807LL)
    fail |= 32;
  errno = 0;
  if (strtol("99999999999", NULL, 10) != 2147483647L || errno != ERANGE)
    fail |= 64;
  int a[] = {5, 3, 9, 1, 7, 2}, key = 7;
  qsort(a, 6, sizeof a[0], cmp);
  if (a[0] != 1 || a[3] != 5 || a[5] != 9 ||
      bsearch(&key, a, 6, sizeof a[0], cmp) != &a[4])
    fail |= 128;
  /* Through volatiles: LLVM may assume what malloc returns differs from
     a freed pointer, and that a malloc whose result is unused succeeds. */
  char *volatile p = malloc(100), *volatile q = malloc(100);
  if (!p || !q || p == q)
    fail |= 256;
  free(p);
  char *volatile r = malloc(50);
  if (r != p)
    fail |= 512;
  free(q);
  free(r);
  char *volatile big = malloc(250);   /* only fits if the freed blocks merged */
  char *volatile again = malloc(250);
  char *volatile small = realloc(big, 10);
  if (!big || small != big || again)
    fail |= 1024;
  if (!isdigit('7') || isdigit('a') || toupper('q') != 'Q' ||
      !isspace('\n') || !isxdigit('F') || ispunct('a') || !ispunct('!'))
    fail |= 2048;
  volatile int tries = 0;
  int v = setjmp(jb);
  if (v == 0) {
    tries++;
    deep(5);
  }
  if (v != 42 || tries != 1)
    fail |= 4096;
  printf("n=%d;", 12);
  puts("ok");
  fputs("err", stderr);
  putchar('!');
  if (outn != 12 || memcmp(out, "n=12;ok\nerr!", 12))
    fail |= 8192;
  div_t d = div(-7, 2);
  if (d.quot != -3 || d.rem != -1 || abs(-5) != 5 || labs(-70000L) != 70000L)
    fail |= 16384;
  return fail;
}
"""

    EXIT = r"""
#include <stdlib.h>
int count;
static void f1(void) { count += 1; }
static void f2(void) { count *= 10; }
static void inner(int n) {
  if (n)
    inner(n - 1);
  exit(40 + count);
}
int main(void) {
  atexit(f1);
  atexit(f2);
  count = 2;
  inner(3);
  return 1;
}
"""

    ASSERT = r"""
#include <assert.h>
#include <stddef.h>
char out[80];
int outn;
size_t _write(int fd, char *b, size_t n) {
  for (size_t i = 0; i < n; i++)
    if (outn < (int)sizeof out)
      out[outn++] = b[i];
  return n;
}
volatile int two = 2;
int main(void) {
  assert(two == 2);
  assert(two + two == 5);
  return 0;
}
"""

    ASC0 = r"""
#include <reg167.h>
#include <stdio.h>
int main(void) {
  P3 |= 0x0400;
  DP3 |= 0x0400;
  S0BG = 77;
  S0CON = 0x8011;
  printf("%s %d\n", "hi", -3);
  return 0;
}
"""

    def test_library(self):
        for model in MODELS:
            with self.subTest(model=model):
                s = run_cstart(libc_program([self.SOURCE], model))
                self.assertEqual(s.r[4], 0)  # a bit per failed check

    def test_exit_and_atexit(self):
        for model in MODELS:
            with self.subTest(model=model):
                p = libc_program([self.EXIT], model)
                s = run_cstart(p)
                # exit's status, after f2 then f1; the caller's registers
                self.assertEqual(s.r[4], 42)
                self.assertEqual(s.read16(p.address("_count")), 21)
                self.assertEqual(s.r[0], USER_STACK)
                self.assertEqual([s.r[i] for i in (6, 7, 8, 9)],
                                 [0x1100 * i for i in (6, 7, 8, 9)])

    def test_assert(self):
        p = libc_program([self.ASSERT], "small")
        s = run_cstart(p)
        self.assertEqual(s.r[4], 1)  # abort: EXIT_FAILURE
        n = s.read16(p.address("_outn"))
        text = s.read(p.address("_out"), n).decode()
        self.assertEqual(text, "Assertion failed: two + two == 5, file m0.c, line 15\n")

    def test_printf_over_asc0(self):
        """The library's own _write: ASC0."""
        p = libc_program([self.ASC0], "small")
        s = p.simulator()
        s.watchdog_frozen = True
        s.serial_echo = False
        push_return(s)
        s.r[0] = USER_STACK
        s.break_at(HALT)
        s.pc = p.address("__cstart")
        s.run_for(0.02)
        self.assertEqual(s.pc, HALT)
        self.assertEqual(s.serial_receive(), b"hi -3\n")


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class StructByValueTest(unittest.TestCase):
    """Structs passed by value: a copy on the user stack, and every argument
    after it there too (TASKING); in every memory model."""

    SOURCE = r"""
struct p { int x, y; long z; char c; };
struct p g = {1, 2, 300000, 4};
__attribute__((noinline)) long take(int a, struct p s, int b) {
  s.x += 100;  /* the callee's own copy */
  return a + s.x + s.y + s.z + s.c + b;
}
__attribute__((noinline)) int two(struct p a, struct p b) { return a.c * 10 + b.c; }
int main(void) {
  struct p l = {5, 6, 7, 8};
  int fail = 0;
  if (take(10, g, 20) != 10 + 101 + 2 + 300000 + 4 + 20) fail |= 1;
  if (take(1, l, 2) != 1 + 105 + 6 + 7 + 8 + 2) fail |= 2;
  if (g.x != 1 || l.x != 5) fail |= 4;
  if (two(g, l) != 48) fail |= 8;
  return fail;
}
"""

    def test_models(self):
        for model in MODELS:
            with self.subTest(model=model):
                s = run_cstart(libc_program([self.SOURCE], model))
                self.assertEqual(s.r[4], 0)  # a bit per failed check


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class MathLibraryTest(unittest.TestCase):
    """<math.h>: LLVM libc's functions, checked against Python's."""

    # Volatile inputs, or Clang computes the results itself.
    # The functions need about 2 KB of user stack.
    SOURCE = r"""
#include <c166.h>
#include <math.h>
_ustack(3072);
double out[33];
float outf[8];
int main(void) {
  volatile double a = 0.5, b = 2.0, c = -2.5, d = 10.0, e = 7.5, f = 1e-3, g = 3.0;
  out[0] = sin(a); out[1] = cos(a); out[2] = tan(a); out[3] = asin(a);
  out[4] = acos(a); out[5] = atan(a); out[6] = atan2(a, b); out[7] = exp(a);
  out[8] = log(d); out[9] = log10(d); out[10] = pow(b, a); out[11] = sqrt(b);
  out[12] = floor(c); out[13] = ceil(c); out[14] = fmod(e, b);
  out[15] = sinh(a); out[16] = cosh(a); out[17] = tanh(a); out[18] = cbrt(g);
  out[19] = hypot(g, 2 * b); out[20] = expm1(f); out[21] = log1p(f);
  out[22] = log2(d); out[23] = exp2(a); out[24] = round(c); out[25] = trunc(c);
  out[26] = fabs(c);
  int ex;
  out[27] = frexp(d, &ex);
  out[28] = ex;
  out[29] = ldexp(a, 4);
  double ip;
  out[30] = modf(c, &ip);
  out[31] = ip;
  out[32] = lround(c);
  outf[0] = sinf(a); outf[1] = expf(a); outf[2] = logf(d); outf[3] = sqrtf(b);
  outf[4] = powf(b, a); outf[5] = sinhf(a); outf[6] = atan2f(a, b);
  outf[7] = hypotf(g, 2 * b);
  return 0;
}
"""
    A, B, C, D, E, F, G = 0.5, 2.0, -2.5, 10.0, 7.5, 1e-3, 3.0
    EXPECTED = [
        math.sin(A), math.cos(A), math.tan(A), math.asin(A), math.acos(A),
        math.atan(A), math.atan2(A, B), math.exp(A), math.log(D), math.log10(D),
        math.pow(B, A), math.sqrt(B), math.floor(C), math.ceil(C), math.fmod(E, B),
        math.sinh(A), math.cosh(A), math.tanh(A), G ** (1 / 3), math.hypot(G, 2 * B),
        math.expm1(F), math.log1p(F), math.log2(D), 2 ** A, -3.0, -2.0, 2.5,
        0.625, 4, A * 16, -0.5, -2.0, -3,
    ]
    EXPECTED_F = [math.sin(A), math.exp(A), math.log(D), math.sqrt(B),
                  math.pow(B, A), math.sinh(A), math.atan2(A, B), math.hypot(G, 2 * B)]

    def test_functions(self):
        # All of them at once take 200 KB of code: the large model, whose
        # constants are far too.
        for model in ("large",):
            with self.subTest(model=model):
                p = libc_program([self.SOURCE], model, big=True)
                s = run_cstart(p, 20000000)
                got = struct.unpack("<33d", s.read(p.address("_out"), 33 * 8))
                for i, (g, want) in enumerate(zip(got, self.EXPECTED)):
                    self.assertTrue(math.isclose(g, want, rel_tol=1e-15), (i, g, want))
                got = struct.unpack("<8f", s.read(p.address("_outf"), 8 * 4))
                for i, (g, want) in enumerate(zip(got, self.EXPECTED_F)):
                    self.assertTrue(math.isclose(g, want, rel_tol=1e-6), (i, g, want))

    def test_single_precision_double(self):
        """-mdouble=32: double is float, and sin is sinf."""
        source = r"""
#include <c166.h>
#include <math.h>
_ustack(1024);  /* sinf needs more than the 512 bytes of user stack */
double r;
int main(void) {
  volatile double a = 0.5;
  r = sin(a) + sqrt(a);
  return sizeof(double);
}
"""
        p = libc_program([source], "small", "-Os -mdouble=32")
        s = run_cstart(p, 20000000)
        self.assertEqual(s.r[4], 4)
        (r,) = struct.unpack("<f", s.read(p.address("_r"), 4))
        self.assertTrue(math.isclose(r, math.sin(0.5) + math.sqrt(0.5), rel_tol=1e-6))
        self.assertIn("_sinf", p.asm[-1][1])


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class HugeModelTest(unittest.TestCase):
    """The huge memory model: as large, and objects may be over 64 KB.
    A 70000-byte constant in flash at 20000H and up crosses into segment 3:
    indexing, a long across the segment boundary, memcpy across it, and
    size_t of 32 bits. Variables (XDATA) are filled and cleared by
    __cstart."""

    SOURCE = r"""
#include <stdio.h>
#include <string.h>
const unsigned char big[70000] = {
    [0] = 1, [65534] = 0x34, [65535] = 0x12, [65536] = 0x78, [65537] = 0x56,
    [69999] = 4};
int data[3] = {7, 8, 9};
long zero[40];
char out[32];
int outn;
size_t _write(int fd, char *b, size_t n) {
  for (size_t i = 0; i < n; i++)
    if (outn < (int)sizeof out)
      out[outn++] = b[i];
  return n;
}
volatile long at = 65534;
int main(void) {
  int fail = 0;
  const unsigned char *p = big + at;
  if (big[0] != 1 || p[1] != 0x12 || p[2] != 0x78 || big[at + 4465] != 4)
    fail |= 1;
  if (*(const long *)p != 0x56781234L)
    fail |= 2;
  unsigned char copy[8];
  memcpy(copy, p - 2, sizeof copy);
  if (copy[2] != 0x34 || copy[5] != 0x56)
    fail |= 4;
  if (sizeof big != 70000UL || sizeof(size_t) != 4)
    fail |= 8;
  if (data[2] != 9 || zero[39] != 0)
    fail |= 16;
  printf("%zu", sizeof big);
  if (outn != 5 || memcmp(out, "70000", 5))
    fail |= 32;
  return fail;
}
"""

    def test_object_over_64k(self):
        p = Program(
            [self.SOURCE],
            "-Os",
            startup=True,
            image=bytes(0x80000 * [0xFF]),
            board="5wy19",
            model="huge",
            classes={
                "CPROGRAM": [(0x40000, 0x4FFFF)],
                "CNEARROM": [(0x8000, 0xBFFF)],
                "CNEAR": [(0xF200, 0xF9FF)],
                "CHUGE": [(0x90000, 0x93FFF)],
                "CHUGEROM": [(0x20000, 0x3FFFF)],
            },
        )
        big = p.address("_big")
        self.assertTrue(big < 0x30000 < big + 70000)  # across segments 2 and 3
        s = run_cstart(p)
        self.assertEqual(s.r[4], 0)  # a bit per failed check
        self.assertIn("XCONST", p.asm[-1][1])


@unittest.skipUnless(CLANG, "clang for C166 not found (set OPENC166_CLANG)")
class Payload5WY19Test(unittest.TestCase):
    """A MiniMon-style payload in C, loaded into the internal RAM of the
    simulated 5WY19: it sets up ASC0 (the K-line), answers commands from the
    host and returns to its caller. 'C' addr len: CRC-16 of the flash
    range, as the boot block computes it. 'Q': return."""

    PAYLOAD = r"""
#include <reg167.h>
#include <c166.h>

static unsigned char get(void) {
  while (!S0RIR)
    _srvwdt();
  S0RIR = 0;
  return S0RBUF;
}

static void put(unsigned char c) {
  S0TIR = 0;
  S0TBUF = c;
  while (!S0TIR)
    _srvwdt();
}

static unsigned get16(void) {
  unsigned lo = get();
  return lo | (unsigned)get() << 8;
}

static unsigned crc16(const unsigned char *p, unsigned n) {
  unsigned crc = 0xFFFF;
  while (n--) {
    crc ^= *p++;
    for (int i = 0; i < 8; i++)
      crc = (crc & 1) ? (crc >> 1) ^ 0xA001 : crc >> 1;
    _srvwdt();
  }
  return crc;
}

int main(void) {
  P3 |= 0x0400;          /* TXD0 high */
  DP3 |= 0x0400;         /* TXD0 output */
  DP3 &= ~0x0800;        /* RXD0 input */
  S0BG = 77;             /* 9600 baud at 24 MHz */
  S0CON = 0x8011;        /* 8 data bits, receiver on, running */
  for (;;) {
    unsigned char cmd = get();
    if (cmd == 'Q')
      return 0x1234;
    if (cmd == 'C') {
      const unsigned char *start = (const unsigned char *)get16();
      unsigned crc = crc16(start, get16());
      put(crc);
      put(crc >> 8);
    }
  }
}
"""

    def test_crc_over_the_serial_line(self):
        image = bytes((i * 37 + (i >> 8)) & 0xFF for i in range(0x80000))
        p = Program(
            [self.PAYLOAD],
            startup=True,
            image=image,
            board="5wy19",
            classes={
                "CPROGRAM": [(0xF200, 0xF8FF)],
                "CNEARROM": [(0xF200, 0xF8FF)],
                "CNEAR": [(0xF900, 0xFBBF)],
            },
        )
        s = p.simulator()
        s.serial_echo = False
        push_return(s)
        s.break_at(HALT)
        s.pc = p.address("__cstart")
        s.run_for(0.002)
        for start, length in ((0x1000, 64), (0x2345, 300)):
            s.serial_send(b"C" + start.to_bytes(2, "little") + length.to_bytes(2, "little"))
            s.run_for(0.02)
            got = s.serial_receive()
            self.assertEqual(got, crc16(image[start : start + length]).to_bytes(2, "little"))
        s.serial_send(b"Q")
        stop = s.run_for(0.01)
        self.assertEqual(s.pc, HALT, stop)
        self.assertEqual(s.r[4], 0x1234)


if __name__ == "__main__":
    unittest.main()
