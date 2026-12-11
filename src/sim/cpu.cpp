// SPDX-License-Identifier: MIT
// Instruction semantics of the C166/C167 core, following the Infineon
// "C166 Family Instruction Set Manual". Decoding uses the shared instruction
// table (disasm.cpp); this file gives each mnemonic its effect.
//
// Cycle counts are approximate: 2 states per instruction word, 2 more for a
// taken branch, call or return, 10 for a multiply and 20 for a divide. Bus
// wait states are not modelled.
#include "sim/machine.hpp"

#include "isa/isa.hpp"

#include <algorithm>
#include <array>
#include <utility>
#include <string_view>
#include <unordered_map>

namespace oc166::sim {

namespace {

using isa::Cls;

enum class Op : std::uint8_t {
    Add, Addc, Sub, Subc, Cmp, Xor, And, Or,
    Cmpi1, Cmpi2, Cmpd1, Cmpd2,
    Mul, Mulu, Prior, Div, Divu, Divl, Divlu, Neg, Cpl,
    Rol, Ror, Shl, Shr, Ashr,
    Bclr, Bset, Bmov, Bmovn, Band, Bor, Bxor, Bcmp, Bfldl, Bfldh,
    Mov, Movbz, Movbs,
    Jmpa, Jmpi, Jmpr, Jmps, Jb, Jnb, Jbc, Jnbs, Calla, Calli, Callr, Calls, Pcall, Trap,
    Ret, Rets, Reti, Retp, Push, Pop, Scxt,
    Nop, Srst, Idle, Pwrdn, Srvwdt, Diswdt, Einit,
    Atomic, Extr, Extp, Extpr, Exts, Extsr,
    Invalid,
};

struct OpInfo {
    Op op = Op::Invalid;
    bool byte = false;  // operates on bytes
};

const std::vector<OpInfo>& op_table() {
    static const std::vector<OpInfo> table = [] {
        static const std::unordered_map<std::string_view, OpInfo> by_name = {
            {"ADD", {Op::Add}},     {"ADDC", {Op::Addc}},   {"SUB", {Op::Sub}},      {"SUBC", {Op::Subc}},
            {"CMP", {Op::Cmp}},     {"XOR", {Op::Xor}},     {"AND", {Op::And}},      {"OR", {Op::Or}},
            {"ADDB", {Op::Add, true}}, {"ADDCB", {Op::Addc, true}}, {"SUBB", {Op::Sub, true}},
            {"SUBCB", {Op::Subc, true}}, {"CMPB", {Op::Cmp, true}}, {"XORB", {Op::Xor, true}},
            {"ANDB", {Op::And, true}}, {"ORB", {Op::Or, true}},
            {"CMPI1", {Op::Cmpi1}}, {"CMPI2", {Op::Cmpi2}}, {"CMPD1", {Op::Cmpd1}},  {"CMPD2", {Op::Cmpd2}},
            {"MUL", {Op::Mul}},     {"MULU", {Op::Mulu}},   {"PRIOR", {Op::Prior}},  {"DIV", {Op::Div}},
            {"DIVU", {Op::Divu}},   {"DIVL", {Op::Divl}},   {"DIVLU", {Op::Divlu}},  {"NEG", {Op::Neg}},
            {"CPL", {Op::Cpl}},     {"NEGB", {Op::Neg, true}}, {"CPLB", {Op::Cpl, true}},
            {"ROL", {Op::Rol}},     {"ROR", {Op::Ror}},     {"SHL", {Op::Shl}},      {"SHR", {Op::Shr}},
            {"ASHR", {Op::Ashr}},
            {"BCLR", {Op::Bclr}},   {"BSET", {Op::Bset}},   {"BMOV", {Op::Bmov}},    {"BMOVN", {Op::Bmovn}},
            {"BAND", {Op::Band}},   {"BOR", {Op::Bor}},     {"BXOR", {Op::Bxor}},    {"BCMP", {Op::Bcmp}},
            {"BFLDL", {Op::Bfldl}}, {"BFLDH", {Op::Bfldh}},
            {"MOV", {Op::Mov}},     {"MOVB", {Op::Mov, true}}, {"MOVBZ", {Op::Movbz}}, {"MOVBS", {Op::Movbs}},
            {"JMPA", {Op::Jmpa}},   {"JMPI", {Op::Jmpi}},   {"JMPR", {Op::Jmpr}},    {"JMPS", {Op::Jmps}},
            {"JB", {Op::Jb}},       {"JNB", {Op::Jnb}},     {"JBC", {Op::Jbc}},      {"JNBS", {Op::Jnbs}},
            {"CALLA", {Op::Calla}}, {"CALLI", {Op::Calli}}, {"CALLR", {Op::Callr}},  {"CALLS", {Op::Calls}},
            {"PCALL", {Op::Pcall}}, {"TRAP", {Op::Trap}},
            {"RET", {Op::Ret}},     {"RETS", {Op::Rets}},   {"RETI", {Op::Reti}},    {"RETP", {Op::Retp}},
            {"PUSH", {Op::Push}},   {"POP", {Op::Pop}},     {"SCXT", {Op::Scxt}},
            {"NOP", {Op::Nop}},     {"SRST", {Op::Srst}},   {"IDLE", {Op::Idle}},    {"PWRDN", {Op::Pwrdn}},
            {"SRVWDT", {Op::Srvwdt}}, {"DISWDT", {Op::Diswdt}}, {"EINIT", {Op::Einit}},
            {"ATOMIC", {Op::Atomic}}, {"EXTR", {Op::Extr}}, {"EXTP", {Op::Extp}},    {"EXTPR", {Op::Extpr}},
            {"EXTS", {Op::Exts}},   {"EXTSR", {Op::Extsr}},
        };
        std::vector<OpInfo> t;
        for (const auto& f : isa::all_forms()) {
            auto it = by_name.find(f.mnemonic);
            t.push_back(it == by_name.end() ? OpInfo{} : it->second);
        }
        return t;
    }();
    return table;
}

constexpr std::uint16_t N = 1, C = 2, V = 4, Z = 8, E = 16;
constexpr std::uint16_t kFlags = N | C | V | Z | E;

// TFR bits raised by instructions.
constexpr std::uint16_t kUndopc = 1u << 7, kPrtflt = 1u << 3, kIllopa = 1u << 2, kIllina = 1u << 1;

// Aborts the current instruction with a class B hardware trap.
struct TrapAbort {
    std::uint16_t bit;
};

std::uint16_t nz_flags(std::uint32_t r, bool b) {
    const std::uint32_t mask = b ? 0xFF : 0xFFFF, sign = b ? 0x80 : 0x8000;
    std::uint16_t f = 0;
    if ((r & mask) == 0) f |= Z;
    if (r & sign) f |= N;
    return f;
}

std::uint16_t e_flag(std::uint32_t v, bool b) { return (v & (b ? 0xFF : 0xFFFF)) == (b ? 0x80u : 0x8000u) ? E : 0; }

// ADD, ADDC, SUB, SUBC, CMP, AND, OR, XOR: the result and, in 'f', the flags
// (all of N, C, V, Z, E), with the carry and zero in from 'psw'.
std::uint16_t alu(Op op, std::uint32_t a, std::uint32_t s, bool b, std::uint16_t psw, std::uint16_t& f) {
    const std::uint32_t mask = b ? 0xFF : 0xFFFF, sign = b ? 0x80 : 0x8000;
    std::uint32_t r = 0;
    f = e_flag(s, b);
    switch (op) {
    case Op::Add:
    case Op::Addc: {
        const std::uint32_t cin = op == Op::Addc && (psw & C) ? 1 : 0;
        r = a + s + cin;
        if (r > mask) f |= C;
        if ((~(a ^ s) & (a ^ r)) & sign) f |= V;
        break;
    }
    case Op::Sub:
    case Op::Subc:
    case Op::Cmp: {
        const std::uint32_t bin = op == Op::Subc && (psw & C) ? 1 : 0;
        r = a - s - bin;
        if (a < s + bin) f |= C;
        if (((a ^ s) & (a ^ r)) & sign) f |= V;
        break;
    }
    case Op::And: r = a & s; break;
    case Op::Or: r = a | s; break;
    case Op::Xor: r = a ^ s; break;
    default: break;
    }
    f |= nz_flags(r, b);
    if ((op == Op::Addc || op == Op::Subc) && !(psw & Z)) f &= static_cast<std::uint16_t>(~Z);
    return static_cast<std::uint16_t>(r & mask);
}

// ROL, ROR, SHL, SHR, ASHR of 'a' by 'n' (0..15): the result and, in 'f', the flags.
std::uint16_t shift(Op op, std::uint32_t a, int n, std::uint16_t& f) {
    std::uint32_t r = a;
    f = 0;
    if (n > 0) {
        switch (op) {
        case Op::Shl:
            r = a << n;
            if ((a >> (16 - n)) & 1) f |= C;
            break;
        case Op::Rol:
            r = (a << n) | (a >> (16 - n));
            if ((a >> (16 - n)) & 1) f |= C;
            break;
        case Op::Shr:
        case Op::Ashr:
        case Op::Ror:
            if (op == Op::Shr) r = a >> n;
            if (op == Op::Ashr) r = static_cast<std::uint32_t>(static_cast<std::int16_t>(a) >> n);
            if (op == Op::Ror) r = (a >> n) | (a << (16 - n));
            if ((a >> (n - 1)) & 1) f |= C;
            if (n > 1 && (a & ((1u << (n - 1)) - 1))) f |= V;
            break;
        default: break;
        }
    }
    f |= nz_flags(r, false);
    return static_cast<std::uint16_t>(r);
}

// MUL, MULU: MDH, MDL and MDC set; returns the flags.
std::uint16_t multiply(Machine& m, Op op, std::uint16_t a, std::uint16_t b) {
    std::uint32_t r;
    bool overflow;
    if (op == Op::Mul) {
        const std::int32_t sr = static_cast<std::int16_t>(a) * static_cast<std::int32_t>(static_cast<std::int16_t>(b));
        r = static_cast<std::uint32_t>(sr);
        overflow = sr < -32768 || sr > 32767;
    } else {
        r = static_cast<std::uint32_t>(a) * b;
        overflow = r > 0xFFFF;
    }
    m.sfr_set(reg::MDH, static_cast<std::uint16_t>(r >> 16));
    m.sfr_set(reg::MDL, static_cast<std::uint16_t>(r));
    m.sfr_set(reg::MDC, static_cast<std::uint16_t>(m.sfr_get(reg::MDC) | 0x10));
    std::uint16_t f = 0;
    if (r == 0) f |= Z;
    if (r & 0x80000000u) f |= N;
    if (overflow) f |= V;
    return f;
}

bool cond_eval(int cc, std::uint16_t p) {
    const bool n = p & N, c = p & C, v = p & V, z = p & Z, e = p & E;
    switch (cc & 15) {
    case 0x0: return true;
    case 0x1: return !z && !e;
    case 0x2: return z;
    case 0x3: return !z;
    case 0x4: return v;
    case 0x5: return !v;
    case 0x6: return n;
    case 0x7: return !n;
    case 0x8: return c;
    case 0x9: return !c;
    case 0xA: return !(z || (n != v));
    case 0xB: return z || (n != v);
    case 0xC: return n != v;
    case 0xD: return n == v;
    case 0xE: return !(z || c);
    case 0xF: return z || c;
    }
    return false;
}

// cond_eval by table: bit (PSW & 1FH) of the word for the condition code.
const std::array<std::uint32_t, 16> kCondTable = [] {
    std::array<std::uint32_t, 16> t{};
    for (int cc = 0; cc < 16; ++cc)
        for (int f = 0; f < 32; ++f)
            if (cond_eval(cc, static_cast<std::uint16_t>(f))) t[static_cast<std::size_t>(cc)] |= 1u << f;
    return t;
}();

bool cond_true(int cc, std::uint16_t p) { return (kCondTable[static_cast<std::size_t>(cc & 15)] >> (p & 0x1F)) & 1; }

// Forms Machine::run_fast() implements. Their GPR operands (Rw, Rb, or a
// short register address F0H..FFH) are read and written in the register bank
// directly. Byte or word as Decoded::byte where the operation has both.
enum Fast : std::uint8_t {
    kSlow,
    kJmpr,        // JMPR cc, rel; JMPR rel
    kMovRR,       // MOV(B) Rx, Rx
    kMovRImm,     // MOV(B) Rx, #data; reg, #data (a GPR)
    kMovRMem,     // MOV(B) reg, mem (a GPR)
    kMovMemR,     // MOV(B) mem, reg (a GPR)
    kMovRInd,     // MOV(B) Rx, [Rw]
    kMovIndR,     // MOV(B) [Rw], Rx
    kMovRDisp,    // MOV(B) Rx, [Rw + #data16]
    kMovDispR,    // MOV(B) [Rw + #data16], Rx
    kMovRPostInc, // MOV(B) Rx, [Rw+]
    kMovPreDecR,  // MOV(B) [-Rw], Rx
    // ADD(B)..OR(B), one kind per operation (+ Op): Rx, Rx; Rx, #data or reg, #data (a GPR); reg, mem (a GPR)
    kAluRR,
    kAluRImm = kAluRR + 8,
    kAluRMem = kAluRImm + 8,
    kAluEnd = kAluRMem + 8,
    kMovbxRR = kAluEnd,  // MOVBZ, MOVBS Rw, Rb
    kMovbxRMem,   // MOVBZ, MOVBS reg, mem (a GPR)
    kShift,       // ROL, ROR, SHL, SHR, ASHR Rw, Rw; Rw, #data4: one kind per operation (+ Op - Rol)
    kShiftEnd = kShift + 5,
    kMul = kShiftEnd,  // MUL, MULU Rw, Rw
    kJmpa,        // JMPA cc, caddr
    kJmps,        // JMPS seg, caddr
    kJbit,        // JB, JNB bitaddr, rel
    kBit,         // BSET, BCLR bitaddr
    kBmov,        // BMOV, BMOVN bitaddr, bitaddr
    kCall,        // CALLA cc, caddr; CALLR rel; CALLS seg, caddr
    kRet,         // RET, RETS, RETI
    kPush,        // PUSH reg (a GPR)
    kPop,         // POP reg (a GPR)
    kSeq,         // ATOMIC, EXTR, EXTP, EXTPR, EXTS, EXTSR
    kNop,
};

static_assert(static_cast<int>(Op::Add) == 0 && static_cast<int>(Op::Or) == 7, "kAluRR + Op");
static_assert(static_cast<int>(Op::Ashr) - static_cast<int>(Op::Rol) == 4, "kShift + Op - Rol");

bool is_alu(Op op) {
    return op == Op::Add || op == Op::Addc || op == Op::Sub || op == Op::Subc || op == Op::Cmp || op == Op::And ||
           op == Op::Or || op == Op::Xor;
}

std::uint8_t fast_form(const dis::Insn& in, Op op) {
    auto cls = [&](int i) { return i < in.nops ? in.ops[i].cls : Cls::None; };
    // Rw or Rb.
    auto r = [&](int i) { return cls(i) == Cls::Rw || cls(i) == Cls::Rb; };
    // Rw, Rb or a short register address of a GPR.
    auto gpr = [&](int i) {
        return r(i) || ((cls(i) == Cls::Reg || cls(i) == Cls::RegB) && in.ops[i].value >= 0xF0);
    };
    auto imm = [&](int i) {
        const Cls c = cls(i);
        return c == Cls::D3 || c == Cls::D4 || c == Cls::D8 || c == Cls::D16;
    };
    const Cls a = cls(0), b = cls(1);
    switch (op) {
    case Op::Jmpr: return kJmpr;
    case Op::Jmpa: return kJmpa;
    case Op::Jmps: return kJmps;
    case Op::Jb:
    case Op::Jnb: return kJbit;
    case Op::Bset:
    case Op::Bclr: return kBit;
    case Op::Bmov:
    case Op::Bmovn: return kBmov;
    case Op::Calla:
    case Op::Callr:
    case Op::Calls: return kCall;
    case Op::Ret:
    case Op::Rets:
    case Op::Reti: return kRet;
    case Op::Push: return gpr(0) ? kPush : kSlow;
    case Op::Pop: return gpr(0) ? kPop : kSlow;
    case Op::Atomic:
    case Op::Extr:
    case Op::Extp:
    case Op::Extpr:
    case Op::Exts:
    case Op::Extsr: return kSeq;
    case Op::Nop: return kNop;
    case Op::Mul:
    case Op::Mulu: return kMul;
    case Op::Rol:
    case Op::Ror:
    case Op::Shl:
    case Op::Shr:
    case Op::Ashr: return static_cast<std::uint8_t>(kShift + static_cast<int>(op) - static_cast<int>(Op::Rol));
    case Op::Movbz:
    case Op::Movbs:
        if (a == Cls::Rw && b == Cls::Rb) return kMovbxRR;
        if (gpr(0) && b == Cls::Mem) return kMovbxRMem;
        return kSlow;
    case Op::Mov:
        if (in.nops != 2) return kSlow;
        if (r(0) && r(1)) return kMovRR;
        if (gpr(0) && imm(1)) return kMovRImm;
        if (gpr(0) && b == Cls::Mem) return kMovRMem;
        if (a == Cls::Mem && gpr(1)) return kMovMemR;
        if (r(0) && (b == Cls::Ind || b == Cls::IndI)) return kMovRInd;
        if ((a == Cls::Ind || a == Cls::IndI) && r(1)) return kMovIndR;
        if (r(0) && b == Cls::IndDisp) return kMovRDisp;
        if (a == Cls::IndDisp && r(1)) return kMovDispR;
        if (r(0) && (b == Cls::PostInc || b == Cls::PostIncI)) return kMovRPostInc;
        if (a == Cls::PreDec && r(1)) return kMovPreDecR;
        return kSlow;
    default: break;
    }
    if (is_alu(op) && in.nops == 2) {
        const int k = static_cast<int>(op);
        if (r(0) && r(1)) return static_cast<std::uint8_t>(kAluRR + k);
        if (gpr(0) && imm(1)) return static_cast<std::uint8_t>(kAluRImm + k);
        if (gpr(0) && b == Cls::Mem) return static_cast<std::uint8_t>(kAluRMem + k);
    }
    return kSlow;
}

}  // namespace


// The execution of one instruction.
struct Exec {
    Machine& m;
    const dis::Insn& in;
    Op operation;
    bool byte;
    std::uint16_t next_ip;
    int extra_cycles = 0;
    // Post-increments to apply after the operands are accessed.
    struct PostInc {
        int reg;
        int by;
    };
    PostInc post[2] = {};
    int npost = 0;
    // The flag update, applied when the instruction completes unless it
    // wrote PSW itself: the explicit write takes precedence.
    std::uint16_t flags_set = 0;
    std::uint16_t flags_mask = 0;
    bool psw_written = false;

    // An operand location: a memory address or an immediate.
    struct Loc {
        bool imm = false;
        Addr addr = 0;
        std::uint16_t value = 0;
        bool gpr = false;  // a GPR, so word alignment is not checked
    };

    std::uint16_t cp() const { return m.sfr_get(reg::CP); }
    Addr gpr_addr(int n, bool b) const { return static_cast<Addr>(cp() + (b ? n : 2 * n)) & 0xFFFF; }
    std::uint16_t rw(int n) { return m.read16(gpr_addr(n, false)); }
    void set_rw(int n, std::uint16_t v) { m.write16(gpr_addr(n, false), v); }

    Loc reg_loc(std::uint8_t r, bool b) const {
        Loc l;
        if (r >= 0xF0) {
            l.addr = gpr_addr(r & 0xF, b);
            l.gpr = true;
        } else {
            l.addr = dis::reg_address(r, m.ext_.esfr);
        }
        return l;
    }
    Loc bitoff_loc(std::uint8_t q) const {
        Loc l;
        if (q >= 0xF0) {
            l.addr = gpr_addr(q & 0xF, false);
            l.gpr = true;
        } else {
            l.addr = dis::bitoff_address(q, m.ext_.esfr);
        }
        return l;
    }
    Loc indirect(std::uint16_t a) const {
        Loc l;
        l.addr = m.data_address(a);
        return l;
    }

    // Resolves an operand; 'b' is its width (byte or word). Pre-decrements
    // happen now; post-increments are queued.
    [[gnu::always_inline]] Loc loc(const dis::Operand& op, bool b) {
        const int step = b ? 1 : 2;
        switch (op.cls) {
        case Cls::Rw: return reg_loc(static_cast<std::uint8_t>(0xF0 | op.value), false);
        case Cls::Rb: {
            Loc l;
            l.addr = gpr_addr(op.value, true);
            l.gpr = true;
            return l;
        }
        case Cls::Ind:
        case Cls::IndI: return indirect(rw(op.value));
        case Cls::PostInc:
        case Cls::PostIncI: {
            Loc l = indirect(rw(op.value));
            post[npost++] = {op.value, step};
            return l;
        }
        case Cls::PreDec: {
            const std::uint16_t a = static_cast<std::uint16_t>(rw(op.value) - step);
            set_rw(op.value, a);
            return indirect(a);
        }
        case Cls::IndDisp:
            return indirect(static_cast<std::uint16_t>(rw(op.aux) + static_cast<std::uint16_t>(op.value)));
        case Cls::Reg: return reg_loc(static_cast<std::uint8_t>(op.value), false);
        case Cls::RegB: return reg_loc(static_cast<std::uint8_t>(op.value), true);
        case Cls::Mem: return indirect(static_cast<std::uint16_t>(op.value));
        case Cls::BitOff:
        case Cls::BitAddr: return bitoff_loc(static_cast<std::uint8_t>(op.value));
        default: {
            Loc l;
            l.imm = true;
            l.value = static_cast<std::uint16_t>(op.value);
            return l;
        }
        }
    }

    std::uint16_t read(const Loc& l, bool b) {
        if (l.imm) return b ? static_cast<std::uint16_t>(l.value & 0xFF) : l.value;
        if (b) return m.read8(l.addr);
        if ((l.addr & 1) && !l.gpr) throw TrapAbort{kIllopa};
        return m.read16(l.addr);
    }
    void write(const Loc& l, bool b, std::uint16_t v) {
        if (l.imm) return;
        if (!l.gpr && (l.addr & 0xFFFFFE) == reg::PSW) psw_written = true;
        if (b) return m.write8(l.addr, static_cast<std::uint8_t>(v));
        if ((l.addr & 1) && !l.gpr) throw TrapAbort{kIllopa};
        m.write16(l.addr, v);
    }
    void finish_post() {
        for (int i = 0; i < npost; ++i)
            set_rw(post[i].reg, static_cast<std::uint16_t>(rw(post[i].reg) + post[i].by));
        npost = 0;
    }

    void flags(std::uint16_t set, std::uint16_t mask) {
        flags_set = static_cast<std::uint16_t>((flags_set & ~mask) | (set & mask));
        flags_mask |= mask;
    }
    void commit_flags() {
        if (psw_written || !flags_mask) return;
        const std::uint16_t p = m.psw();
        const std::uint16_t v = static_cast<std::uint16_t>((p & ~flags_mask) | (flags_set & flags_mask));
        m.sfr_set(reg::PSW, v);
        // Flag updates are not bus accesses, but watchpoints on PSW bits
        // must see them.
        if (v != p && m.access_hook(reg::PSW, 2)) m.notify_access(AccessKind::Write, reg::PSW, 2, v, p);
    }
    bool flag(std::uint16_t f) const { return m.psw() & f; }

    bool cond(int cc) const { return cond_true(cc, m.psw()); }

    // Flag results for a value of the operation width.
    std::uint16_t nz(std::uint32_t r, bool b) const { return nz_flags(r, b); }
    std::uint16_t e_of(std::uint32_t v, bool b) const { return e_flag(v, b); }

    // Arithmetic with flags; returns the result.
    std::uint16_t arith(Op op, std::uint32_t a, std::uint32_t s, bool b) {
        std::uint16_t f;
        const std::uint16_t r = alu(op, a, s, b, m.psw(), f);
        flags(f, kFlags);
        return r;
    }

    void jump(std::uint16_t ip) {
        next_ip = ip;
        extra_cycles += 2;
    }
    std::uint16_t rel_target(const dis::Operand& op) const {
        return static_cast<std::uint16_t>(next_ip + 2 * op.value);
    }

    bool get_bit(const dis::Operand& op, Loc& l) {
        l = loc(op, false);
        return (read(l, false) >> op.aux) & 1;
    }
    void put_bit(const Loc& l, int bit, bool v) {
        std::uint16_t w = read(l, false);
        w = static_cast<std::uint16_t>(v ? (w | (1u << bit)) : (w & ~(1u << bit)));
        write(l, false, w);
    }

    void run();
};

[[gnu::flatten]] void Exec::run() {
    const OpInfo info{operation, byte};
    const dis::Operand* o = in.ops;
    switch (info.op) {
    case Op::Add:
    case Op::Addc:
    case Op::Sub:
    case Op::Subc:
    case Op::And:
    case Op::Or:
    case Op::Xor:
    case Op::Cmp: {
        Loc src = loc(o[1], byte);
        const std::uint16_t s = read(src, byte);
        Loc dst = loc(o[0], byte);
        const std::uint16_t a = read(dst, byte);
        const std::uint16_t r = arith(info.op, a, s, byte);
        if (info.op != Op::Cmp) write(dst, byte, r);
        finish_post();
        break;
    }
    case Op::Cmpi1:
    case Op::Cmpi2:
    case Op::Cmpd1:
    case Op::Cmpd2: {
        Loc src = loc(o[1], false);
        const std::uint16_t s = read(src, false);
        const std::uint16_t a = rw(o[0].value);
        arith(Op::Cmp, a, s, false);
        const int d = info.op == Op::Cmpi1 ? 1 : info.op == Op::Cmpi2 ? 2 : info.op == Op::Cmpd1 ? -1 : -2;
        set_rw(o[0].value, static_cast<std::uint16_t>(a + d));
        break;
    }
    case Op::Mul:
    case Op::Mulu: {
        const std::uint16_t a = rw(o[0].value), b = rw(o[1].value);
        flags(multiply(m, info.op, a, b), kFlags);
        extra_cycles += 8;
        break;
    }
    case Op::Div:
    case Op::Divu:
    case Op::Divl:
    case Op::Divlu: {
        const std::uint16_t d = rw(o[0].value);
        const std::uint16_t mdl = m.sfr_get(reg::MDL), mdh = m.sfr_get(reg::MDH);
        bool overflow = d == 0;
        std::uint32_t q = 0, rem = 0;
        if (!overflow) {
            switch (info.op) {
            case Op::Div: {
                const std::int32_t n = static_cast<std::int16_t>(mdl), dv = static_cast<std::int16_t>(d);
                const std::int32_t sq = n / dv;
                overflow = sq > 32767 || sq < -32768;
                q = static_cast<std::uint32_t>(sq);
                rem = static_cast<std::uint32_t>(n % dv);
                break;
            }
            case Op::Divu:
                q = mdl / d;
                rem = mdl % d;
                break;
            case Op::Divl: {
                const std::int64_t n = static_cast<std::int32_t>((static_cast<std::uint32_t>(mdh) << 16) | mdl);
                const std::int64_t dv = static_cast<std::int16_t>(d);
                const std::int64_t sq = n / dv;
                overflow = sq > 32767 || sq < -32768;
                q = static_cast<std::uint32_t>(sq);
                rem = static_cast<std::uint32_t>(n % dv);
                break;
            }
            default: {
                const std::uint32_t n = (static_cast<std::uint32_t>(mdh) << 16) | mdl;
                q = n / d;
                rem = n % d;
                overflow = q > 0xFFFF;
                break;
            }
            }
        }
        // On V the ISM calls MDH:MDL "not valid"; they are left as they were, and Z and N
        // describe MDL as left, like the result otherwise (the manuals do not say more).
        if (!overflow) {
            m.sfr_set(reg::MDL, static_cast<std::uint16_t>(q));
            m.sfr_set(reg::MDH, static_cast<std::uint16_t>(rem));
        }
        std::uint16_t f = nz(m.sfr_get(reg::MDL), false);
        if (overflow) f |= V;
        m.sfr_set(reg::MDC, static_cast<std::uint16_t>(m.sfr_get(reg::MDC) | 0x10));
        flags(f, kFlags);
        extra_cycles += 18;
        break;
    }
    case Op::Prior: {
        std::uint16_t v = rw(o[1].value);
        std::uint16_t count = 0;
        if (v != 0)
            while (!(v & 0x8000)) {
                v = static_cast<std::uint16_t>(v << 1);
                ++count;
            }
        set_rw(o[0].value, count);
        flags(rw(o[1].value) == 0 ? Z : 0, kFlags);
        break;
    }
    case Op::Neg: {
        Loc l = loc(o[0], byte);
        const std::uint16_t a = read(l, byte);
        const std::uint16_t r = arith(Op::Sub, 0, a, byte);
        write(l, byte, r);
        break;
    }
    case Op::Cpl: {
        Loc l = loc(o[0], byte);
        const std::uint16_t a = read(l, byte);
        const std::uint16_t r = static_cast<std::uint16_t>(~a & (byte ? 0xFF : 0xFFFF));
        flags(static_cast<std::uint16_t>(nz(r, byte) | e_of(a, byte)), kFlags);
        write(l, byte, r);
        break;
    }
    case Op::Rol:
    case Op::Ror:
    case Op::Shl:
    case Op::Shr:
    case Op::Ashr: {
        const int n = (o[1].cls == Cls::Rw ? rw(o[1].value) : static_cast<std::uint16_t>(o[1].value)) & 15;
        std::uint16_t f;
        const std::uint16_t r = shift(info.op, rw(o[0].value), n, f);
        flags(f, kFlags);
        set_rw(o[0].value, r);
        break;
    }
    case Op::Bclr:
    case Op::Bset: {
        Loc l;
        const bool old = get_bit(o[0], l);
        flags(static_cast<std::uint16_t>(old ? N : Z), kFlags);
        put_bit(l, o[0].aux, info.op == Op::Bset);
        break;
    }
    case Op::Bmov:
    case Op::Bmovn: {
        Loc sl, dl;
        const bool s = get_bit(o[1], sl);
        dl = loc(o[0], false);
        flags(static_cast<std::uint16_t>(s ? N : Z), kFlags);
        put_bit(dl, o[0].aux, info.op == Op::Bmov ? s : !s);
        break;
    }
    case Op::Band:
    case Op::Bor:
    case Op::Bxor:
    case Op::Bcmp: {
        Loc sl, dl;
        const bool s = get_bit(o[1], sl);
        const bool d = get_bit(o[0], dl);
        std::uint16_t f = 0;
        if (!(d || s)) f |= Z;
        if (d || s) f |= V;
        if (d && s) f |= C;
        if (d != s) f |= N;
        flags(f, kFlags);
        if (info.op == Op::Band) put_bit(dl, o[0].aux, d && s);
        if (info.op == Op::Bor) put_bit(dl, o[0].aux, d || s);
        if (info.op == Op::Bxor) put_bit(dl, o[0].aux, d != s);
        break;
    }
    case Op::Bfldl:
    case Op::Bfldh: {
        Loc l = loc(o[0], false);
        std::uint16_t w = read(l, false);
        const int shift = info.op == Op::Bfldh ? 8 : 0;
        const std::uint16_t mask = static_cast<std::uint16_t>((o[1].value & 0xFF) << shift);
        const std::uint16_t data = static_cast<std::uint16_t>((o[2].value & 0xFF) << shift);
        // (byte AND NOT op2) OR op3: a 1 in op3 sets its bit even where op2 is 0 (ISM BFLDH, BFLDL)
        w = static_cast<std::uint16_t>((w & ~mask) | data);
        flags(nz(w, false), kFlags);
        write(l, false, w);
        break;
    }
    case Op::Mov: {
        Loc src = loc(o[1], byte);
        const std::uint16_t s = read(src, byte);
        Loc dst = loc(o[0], byte);
        flags(static_cast<std::uint16_t>(nz(s, byte) | e_of(s, byte)), N | Z | E);
        write(dst, byte, s);
        finish_post();
        break;
    }
    case Op::Movbz:
    case Op::Movbs: {
        Loc src = loc(o[1], true);
        const std::uint8_t s = static_cast<std::uint8_t>(read(src, true));
        const std::uint16_t r = info.op == Op::Movbz ? s : static_cast<std::uint16_t>(static_cast<std::int8_t>(s));
        Loc dst = loc(o[0], false);
        std::uint16_t f = s == 0 ? Z : 0;  // E always cleared (ISM MOVBS, MOVBZ)
        if (info.op == Op::Movbs && (s & 0x80)) f |= N;
        flags(f, N | Z | E);
        write(dst, false, r);
        break;
    }
    case Op::Jmpa:
        if (cond(o[0].value)) jump(static_cast<std::uint16_t>(o[1].value));
        break;
    case Op::Jmpi:
        if (cond(o[0].value)) jump(rw(o[1].value));
        break;
    case Op::Jmpr:
        if (in.nops == 1)
            jump(rel_target(o[0]));
        else if (cond(o[0].value))
            jump(rel_target(o[1]));
        break;
    case Op::Jmps:
        m.set_csp(static_cast<std::uint16_t>(o[0].value));
        jump(static_cast<std::uint16_t>(o[1].value));
        break;
    case Op::Jb:
    case Op::Jnb:
    case Op::Jbc:
    case Op::Jnbs: {
        Loc l;
        const bool bit = get_bit(o[0], l);
        if (info.op == Op::Jbc || info.op == Op::Jnbs) flags(static_cast<std::uint16_t>(bit ? N : Z), kFlags);
        const bool take = (info.op == Op::Jb || info.op == Op::Jbc) ? bit : !bit;
        if (take) {
            if (info.op == Op::Jbc) put_bit(l, o[0].aux, false);
            if (info.op == Op::Jnbs) put_bit(l, o[0].aux, true);
            jump(rel_target(o[1]));
        }
        break;
    }
    case Op::Calla:
        if (cond(o[0].value)) {
            m.push(next_ip);
            jump(static_cast<std::uint16_t>(o[1].value));
        }
        break;
    case Op::Calli:
        if (cond(o[0].value)) {
            const std::uint16_t t = rw(o[1].value);
            m.push(next_ip);
            jump(t);
        }
        break;
    case Op::Callr:
        m.push(next_ip);
        jump(rel_target(o[0]));
        break;
    case Op::Calls:
        m.push(m.csp());
        m.push(next_ip);
        m.set_csp(static_cast<std::uint16_t>(o[0].value));
        jump(static_cast<std::uint16_t>(o[1].value));
        break;
    case Op::Pcall: {
        Loc l = loc(o[0], false);
        const std::uint16_t v = read(l, false);
        m.push(v);
        flags(static_cast<std::uint16_t>(nz(v, false) | e_of(v, false)), N | Z | E);
        m.push(next_ip);
        jump(static_cast<std::uint16_t>(o[1].value));
        break;
    }
    case Op::Trap: {
        m.ip_ = next_ip;
        m.enter_trap(static_cast<std::uint8_t>(o[0].value), false);
        next_ip = m.ip_;
        break;
    }
    case Op::Ret: jump(m.pop()); break;
    case Op::Rets: {
        const std::uint16_t ip = m.pop();
        m.set_csp(m.pop());
        jump(ip);
        break;
    }
    case Op::Reti: {
        const std::uint16_t ip = m.pop();
        if (!(m.sfr_get(reg::SYSCON) & 0x0800)) m.set_csp(m.pop());
        m.set_psw(m.pop());
        jump(ip);
        break;
    }
    case Op::Retp: {
        const std::uint16_t ip = m.pop();
        const std::uint16_t v = m.pop();
        Loc l = loc(o[0], false);
        write(l, false, v);
        flags(static_cast<std::uint16_t>(nz(v, false) | e_of(v, false)), N | Z | E);
        jump(ip);
        break;
    }
    case Op::Push: {
        Loc l = loc(o[0], false);
        const std::uint16_t v = read(l, false);
        m.push(v);
        flags(static_cast<std::uint16_t>(nz(v, false) | e_of(v, false)), N | Z | E);
        break;
    }
    case Op::Pop: {
        const std::uint16_t v = m.pop();
        Loc l = loc(o[0], false);
        write(l, false, v);
        flags(static_cast<std::uint16_t>(nz(v, false) | e_of(v, false)), N | Z | E);
        break;
    }
    case Op::Scxt: {
        Loc src = loc(o[1], false);
        const std::uint16_t s = read(src, false);
        Loc dst = loc(o[0], false);
        m.push(read(dst, false));
        write(dst, false, s);
        break;
    }
    case Op::Nop: break;
    case Op::Srst: break;  // handled by the caller
    case Op::Idle:
        m.idle_ = true;
        m.idle_pc_ = m.cur_pc_;
        m.attention_ = true;
        break;
    case Op::Pwrdn:
        m.pwrdn_ = true;
        m.attention_ = true;
        break;
    case Op::Srvwdt:
        m.sfr_set(reg::WDTCON, static_cast<std::uint16_t>(m.sfr_get(reg::WDTCON) & ~2u));
        if (m.wdt_enabled_) m.watchdog_reload();
        break;
    case Op::Diswdt:
        if (!m.einit_) {
            m.wdt_enabled_ = false;
            m.watchdog_schedule();
        }
        break;
    case Op::Einit:
        m.einit_ = true;
        if (SfrHook* h = m.hook(reg::SYSCON)) h->readonly_mask = 0x1FFF;
        m.sfr_set(reg::WDTCON, static_cast<std::uint16_t>(m.sfr_get(reg::WDTCON) & ~0x1Cu));
        break;
    case Op::Atomic:
    case Op::Extr:
    case Op::Extp:
    case Op::Extpr:
    case Op::Exts:
    case Op::Extsr:
        break;  // handled by the caller
    case Op::Invalid: throw TrapAbort{kUndopc};
    }
}

// The common forms without the general operand machinery of Exec. Same
// accesses in the same order as Exec (so hooks see the same sequence), same
// flags and cycles. 'g' is the register bank, in IRAM and without a
// watchpoint over it: register reads then have no side effects, and
// addresses can be checked (alignment) before anything is done. Returns
// false, having done nothing, for whatever Exec has to handle (a trap).
template <bool B, int K>
bool Machine::run_form(const Decoded& d, std::uint8_t* g) {
    // Registers of the operation width: Rb (byte n) or Rw (bytes 2n, 2n + 1).
    auto R = [g](int n) -> std::uint16_t {
        if constexpr (B) return g[n];
        return static_cast<std::uint16_t>(g[2 * n] | (g[2 * n + 1] << 8));
    };
    auto W = [g](int n, std::uint16_t v) {
        if constexpr (B) {
            g[n] = static_cast<std::uint8_t>(v);
        } else {
            g[2 * n] = static_cast<std::uint8_t>(v);
            g[2 * n + 1] = static_cast<std::uint8_t>(v >> 8);
        }
    };
    // Word registers whatever the width (pointers, shifts, the stack).
    auto RW = [g](int n) { return static_cast<std::uint16_t>(g[2 * n] | (g[2 * n + 1] << 8)); };
    auto WW = [g](int n, std::uint16_t v) {
        g[2 * n] = static_cast<std::uint8_t>(v);
        g[2 * n + 1] = static_cast<std::uint8_t>(v >> 8);
    };
    auto rd = [this](Addr a) -> std::uint16_t {
        if constexpr (B) return read8(a);
        return read16(a);
    };
    auto wr = [this](Addr a, std::uint16_t v) {
        if constexpr (B)
            write8(a, static_cast<std::uint8_t>(v));
        else
            write16(a, v);
    };
    constexpr int kStep = B ? 1 : 2;
    // The operands as classify() keeps them.
    struct Operand {
        std::uint16_t value;
        std::uint8_t aux;
    };
    const Operand o[2] = {{d.v0, d.x0}, {d.v1, d.x1}};
    const Op op = static_cast<Op>(d.op);
    std::uint16_t next_ip = static_cast<std::uint16_t>(ip_ + d.size);
    int extra = 0;
    std::uint16_t fset = 0, fmask = 0;
    bool psw_written = false;
    auto mov_flags = [&](std::uint16_t v) {
        fset = static_cast<std::uint16_t>(nz_flags(v, B) | e_flag(v, B));
        fmask = N | Z | E;
    };
    // A data operand address: false for a misaligned word (Exec traps).
    auto src_ok = [](Addr a) { return B || !(a & 1); };
    auto dst_ok = [&](Addr a) {
        psw_written = (a & 0xFFFFFE) == reg::PSW;
        return B || !(a & 1);
    };
    auto jump = [&](std::uint16_t ip) {
        next_ip = ip;
        extra += 2;
    };
    // The word of a bit operand: a GPR, or a bit-addressable word (always even).
    auto bit_read = [&](const Operand& b) -> std::uint16_t {
        const auto q = static_cast<std::uint8_t>(b.value);
        if (q >= 0xF0) return RW(q & 0xF);
        return read16(dis::bitoff_address(q, ext_.esfr));
    };
    auto bit_write = [&](const Operand& b, std::uint16_t w) {
        const auto q = static_cast<std::uint8_t>(b.value);
        if (q >= 0xF0) return WW(q & 0xF, w);
        const Addr a = dis::bitoff_address(q, ext_.esfr);
        if (a == reg::PSW) psw_written = true;
        write16(a, w);
    };
    // Exec's put_bit: the word is read again, the bit set or cleared, written back.
    auto put_bit = [&](const Operand& b, bool v) {
        std::uint16_t w = bit_read(b);
        w = static_cast<std::uint16_t>(v ? (w | (1u << b.aux)) : (w & ~(1u << b.aux)));
        bit_write(b, w);
    };
    const int r0 = o[0].value & 0xF, r1 = o[1].value & 0xF;
    auto alu_op = [&](Op opc, std::uint32_t src) {
        const std::uint16_t r = alu(opc, R(r0), static_cast<std::uint16_t>(src), B, psw(), fset);
        fmask = kFlags;
        if (opc != Op::Cmp) W(r0, r);
    };
    switch (K) {
    case kJmpr:
        if (cond_true(o[0].value, psw())) jump(static_cast<std::uint16_t>(next_ip + 2 * o[1].value));
        break;
    case kMovRR: {
        const std::uint16_t v = R(r1);
        mov_flags(v);
        W(r0, v);
        break;
    }
    case kMovRImm: {
        const std::uint16_t v = static_cast<std::uint16_t>(o[1].value & (B ? 0xFF : 0xFFFF));
        mov_flags(v);
        W(r0, v);
        break;
    }
    case kMovRMem: {
        const Addr a = data_address(static_cast<std::uint16_t>(o[1].value));
        if (!src_ok(a)) return false;
        const std::uint16_t v = rd(a);
        mov_flags(v);
        W(r0, v);
        break;
    }
    case kMovMemR: {
        const std::uint16_t v = R(r1);
        const Addr a = data_address(static_cast<std::uint16_t>(o[0].value));
        if (!dst_ok(a)) return false;
        mov_flags(v);
        wr(a, v);
        break;
    }
    case kMovRInd: {
        const Addr a = data_address(RW(r1));
        if (!src_ok(a)) return false;
        const std::uint16_t v = rd(a);
        mov_flags(v);
        W(r0, v);
        break;
    }
    case kMovIndR: {
        const std::uint16_t v = R(r1);
        const Addr a = data_address(RW(r0));
        if (!dst_ok(a)) return false;
        mov_flags(v);
        wr(a, v);
        break;
    }
    case kMovRDisp: {
        const Addr a = data_address(static_cast<std::uint16_t>(RW(o[1].aux & 0xF) + static_cast<std::uint16_t>(o[1].value)));
        if (!src_ok(a)) return false;
        const std::uint16_t v = rd(a);
        mov_flags(v);
        W(r0, v);
        break;
    }
    case kMovDispR: {
        const std::uint16_t v = R(r1);
        const Addr a = data_address(static_cast<std::uint16_t>(RW(o[0].aux & 0xF) + static_cast<std::uint16_t>(o[0].value)));
        if (!dst_ok(a)) return false;
        mov_flags(v);
        wr(a, v);
        break;
    }
    case kMovRPostInc: {
        const Addr a = data_address(RW(r1));
        if (!src_ok(a)) return false;
        const std::uint16_t v = rd(a);
        mov_flags(v);
        W(r0, v);
        WW(r1, static_cast<std::uint16_t>(RW(r1) + kStep));
        break;
    }
    case kMovPreDecR: {
        const std::uint16_t v = R(r1);
        const std::uint16_t p = static_cast<std::uint16_t>(RW(r0) - kStep);
        const Addr a = data_address(p);
        if (!dst_ok(a)) return false;
        WW(r0, p);
        mov_flags(v);
        wr(a, v);
        break;
    }
    // One case per operation, so alu() is specialised for it.
#define FAST_ALU(K)                                                                    \
    case kAluRR + K: alu_op(static_cast<Op>(K), R(r1)); break;                         \
    case kAluRImm + K: alu_op(static_cast<Op>(K), o[1].value & (B ? 0xFF : 0xFFFF)); break; \
    case kAluRMem + K: {                                                               \
        const Addr a = data_address(static_cast<std::uint16_t>(o[1].value));           \
        if (!src_ok(a)) return false;                                                  \
        alu_op(static_cast<Op>(K), rd(a));                                             \
        break;                                                                         \
    }
        FAST_ALU(0)
        FAST_ALU(1)
        FAST_ALU(2)
        FAST_ALU(3)
        FAST_ALU(4)
        FAST_ALU(5)
        FAST_ALU(6)
        FAST_ALU(7)
#undef FAST_ALU
    case kMovbxRR:
    case kMovbxRMem: {
        const std::uint8_t s = K == kMovbxRR ? g[r1] : read8(data_address(static_cast<std::uint16_t>(o[1].value)));
        const std::uint16_t v = op == Op::Movbz ? s : static_cast<std::uint16_t>(static_cast<std::int8_t>(s));
        fset = s == 0 ? Z : 0;  // E always cleared (ISM MOVBS, MOVBZ)
        if (op == Op::Movbs && (s & 0x80)) fset |= N;
        fmask = N | Z | E;
        WW(r0, v);
        break;
    }
#define FAST_SHIFT(K)                                                                      \
    case kShift + K: {                                                                     \
        const int n = ((d.flags & Decoded::kRw1) ? RW(r1) : o[1].value) & 15;                       \
        const std::uint16_t r = shift(static_cast<Op>(static_cast<int>(Op::Rol) + K), RW(r0), n, fset); \
        fmask = kFlags;                                                                    \
        WW(r0, r);                                                                         \
        break;                                                                             \
    }
        FAST_SHIFT(0)
        FAST_SHIFT(1)
        FAST_SHIFT(2)
        FAST_SHIFT(3)
        FAST_SHIFT(4)
#undef FAST_SHIFT
    case kMul:
        fset = multiply(*this, op, RW(r0), RW(r1));
        fmask = kFlags;
        extra += 8;
        break;
    case kJmpa:
        if (cond_true(o[0].value, psw())) jump(static_cast<std::uint16_t>(o[1].value));
        break;
    case kJmps:
        set_csp(static_cast<std::uint16_t>(o[0].value));
        jump(static_cast<std::uint16_t>(o[1].value));
        break;
    case kJbit: {
        const bool bit = (bit_read(o[0]) >> o[0].aux) & 1;
        if (op == Op::Jb ? bit : !bit) jump(static_cast<std::uint16_t>(next_ip + 2 * o[1].value));
        break;
    }
    case kBit: {
        const bool old = (bit_read(o[0]) >> o[0].aux) & 1;
        fset = old ? N : Z;
        fmask = kFlags;
        put_bit(o[0], op == Op::Bset);
        break;
    }
    case kBmov: {
        const bool s = (bit_read(o[1]) >> o[1].aux) & 1;
        fset = s ? N : Z;
        fmask = kFlags;
        put_bit(o[0], op == Op::Bmov ? s : !s);
        break;
    }
    case kCall:
        if (op == Op::Calla) {
            if (cond_true(o[0].value, psw())) {
                push(next_ip);
                jump(static_cast<std::uint16_t>(o[1].value));
            }
        } else if (op == Op::Callr) {
            push(next_ip);
            jump(static_cast<std::uint16_t>(next_ip + 2 * o[0].value));
        } else {
            push(csp());
            push(next_ip);
            set_csp(static_cast<std::uint16_t>(o[0].value));
            jump(static_cast<std::uint16_t>(o[1].value));
        }
        break;
    case kRet: {
        const std::uint16_t ip = pop();
        if (op == Op::Rets) set_csp(pop());
        if (op == Op::Reti) {
            if (!(sfr_get(reg::SYSCON) & 0x0800)) set_csp(pop());
            set_psw(pop());
        }
        jump(ip);
        break;
    }
    case kPush: {
        const std::uint16_t v = RW(r0);
        push(v);
        fset = static_cast<std::uint16_t>(nz_flags(v, false) | e_flag(v, false));
        fmask = N | Z | E;
        break;
    }
    case kPop: {
        const std::uint16_t v = pop();
        WW(r0, v);
        fset = static_cast<std::uint16_t>(nz_flags(v, false) | e_flag(v, false));
        fmask = N | Z | E;
        break;
    }
    case kSeq:
    case kNop: break;
    default: return false;
    }
    if (!psw_written && fmask) {
        const std::uint16_t p = psw();
        const std::uint16_t v = static_cast<std::uint16_t>((p & ~fmask) | (fset & fmask));
        sfr_[(reg::PSW - 0xFE00) / 2] = v;  // as sfr_set: PSW decides nothing there
        if (v != p && psw_watched_) notify_access(AccessKind::Write, reg::PSW, 2, v, p);
    }
    ip_ = next_ip;
    if constexpr (K == kSeq) {
        ext_.advance(insn_of(d));
        if (ext_.reg >= 0) {
            ext_.value = gpr(ext_.reg) & (ext_.kind == dis::ExtState::Kind::Page ? 0x3FF : 0xFF);
            ext_.reg = -1;
        }
    } else if (ext_.left > 0 && --ext_.left == 0) {
        ext_ = {};
    }
    ++instructions_;
    cycles_ += static_cast<std::uint64_t>(d.size + extra);
    run_due_events();
    return true;
}

std::uint8_t* Machine::refresh_bank() {
    const Addr cp = sfr_get(reg::CP);
    bank_dirty_ = false;
    psw_watched_ = psw_hook();
    bank_ = in_iram(cp, 32) && !access_hook(cp, 32) ? &iram_[cp - 0xF000] : nullptr;
    return bank_;
}

// The general execution of the decoded instruction at the PC (Exec), with
// SRST, the EXT/ATOMIC sequence state, the counts and due events.
void Machine::run_general(const Decoded& d) {
    const dis::Insn* insn = &insn_of(d);
    const Op op = static_cast<Op>(d.op);
    if (op == Op::Srst) {
        ++instructions_;
        cycles_ += 4;
        reset(ResetKind::Software);
        return;
    }
    Exec ex{*this, *insn, op, (d.flags & Decoded::kByte) != 0, static_cast<std::uint16_t>(ip_ + insn->size)};
    try {
        ex.run();
        ex.commit_flags();
        ip_ = ex.next_ip;
    } catch (const TrapAbort& t) {
        ex.commit_flags();  // as far as the instruction got
        ip_ = static_cast<std::uint16_t>(ip_ + insn->size);
        raise_trap(t.bit);
    }
    // EXT and ATOMIC: the sequence starts after this instruction.
    if (op >= Op::Atomic && op <= Op::Extsr) {
        ext_.advance(*insn);
        if (ext_.reg >= 0) {
            ext_.value = gpr(ext_.reg) & (ext_.kind == dis::ExtState::Kind::Page ? 0x3FF : 0xFF);
            ext_.reg = -1;
        }
    } else if (ext_.left > 0 && --ext_.left == 0) {
        ext_ = {};  // as ExtState::advance does for an instruction in the sequence
    }
    ++instructions_;
    cycles_ += static_cast<std::uint64_t>(insn->size + ex.extra_cycles);
    run_due_events();
}

// ---- Dispatch --------------------------------------------------------------
//
// Each decoded instruction carries the index of its handler (Decoded::handler,
// an index so that an entry stays one cache line): the general execution, or
// a direct implementation of its form and width. A direct one runs the
// general execution where its operands leave the simple case (the register
// bank outside IRAM or watched, a misaligned word).

constexpr int kForms = kNop + 1;

struct Dispatch {
    template <bool B, int K>
    static void form(Machine& m, const Machine::Decoded& d) {
        std::uint8_t* g = m.bank();
        if (!g || !m.run_form<B, K>(d, g)) m.run_general(d);
    }
    static void general(Machine& m, const Machine::Decoded& d) { m.run_general(d); }
    template <std::size_t... I>
    static constexpr std::array<Machine::Handler, sizeof...(I)> make(std::index_sequence<I...>) {
        return {(I % kForms == kSlow ? &general : &form<(I >= kForms), static_cast<int>(I % kForms)>)...};
    }
};

namespace {
// By Decoded::handler: the general execution at 0 and kForms, the forms on words, then on bytes.
constexpr std::array<Machine::Handler, 2 * kForms> kHandlers = Dispatch::make(std::make_index_sequence<2 * kForms>{});
}  // namespace

void Machine::classify(Decoded& d, const dis::Insn& in) const {
    const OpInfo info = op_table()[static_cast<std::size_t>(in.form - isa::all_forms().data())];
    d.op = static_cast<std::uint8_t>(info.op);
    d.size = in.size;
    d.flags = info.byte ? Decoded::kByte : 0;
    if (in.nops > 1 && in.ops[1].cls == Cls::Rw) d.flags |= Decoded::kRw1;
    const std::uint8_t form = fast_paths_ ? fast_form(in, info.op) : kSlow;
    d.handler = static_cast<std::uint8_t>(form + (info.byte ? kForms : 0));
    d.v0 = in.nops > 0 ? static_cast<std::uint16_t>(in.ops[0].value) : 0;
    d.v1 = in.nops > 1 ? static_cast<std::uint16_t>(in.ops[1].value) : 0;
    d.x0 = in.nops > 0 ? in.ops[0].aux : 0;
    d.x1 = in.nops > 1 ? in.ops[1].aux : 0;
    if (info.op == Op::Jmpr && in.nops == 1) {  // JMPR rel: cc_UC
        d.v1 = d.v0;
        d.v0 = 0;
    }
}

void Machine::set_exec_profile(Addr start, Addr size) {
    prof_start_ = start & ~Addr{1};
    prof_bytes_ = size & ~Addr{1};
    prof_.assign(prof_bytes_ >> 1, ExecCount{});
    prof_.shrink_to_fit();
}

void Machine::set_fast_paths(bool on) {
    fast_paths_ = on;
    forget_all_code();  // classified with the other setting
}

// IDLE (UM 20.1): the CPU stops, the peripherals and the watchdog run on. A
// request of an enabled source (IR and IE) ends it whatever IEN and ILVL are:
// the CPU takes it if it can (take_interrupt(): a PEC transfer leaves the CPU
// idle), else goes on after IDLE. The UM gives no wake-up delay; none is
// modelled beyond the interrupt entry's.
bool Machine::sleep(std::uint64_t until) {
    const std::uint64_t to = std::min(until, next_event_);
    if (to == ~std::uint64_t{0}) return false;
    if (to > cycles_) {
        const Addr off = idle_pc_ - prof_start_;
        if (off < prof_bytes_) prof_[off >> 1].cycles += to - cycles_;
        cycles_ = to;
    }
    run_events();
    return true;
}

Stop Machine::step(std::uint64_t until) {
    if (stop_requested_) {
        stop_requested_ = false;
        return Stop::Halted;
    }
    if (pwrdn_) return Stop::PowerDown;
    stop_pending_ = Stop::None;
    cur_pc_ = pc();

    // Hardware traps raised by the previous instruction, then interrupts.
    if (pending_traps_) {
        const std::uint16_t t = pending_traps_;
        pending_traps_ = 0;
        sfr_set(reg::TFR, static_cast<std::uint16_t>(sfr_get(reg::TFR) | t));
        std::uint8_t trap;
        if (t & (1u << 15))
            trap = 2;
        else if (t & (1u << 14))
            trap = 4;
        else if (t & (1u << 13))
            trap = 6;
        else
            trap = 0x0A;
        ext_ = {};
        enter_trap(trap, true);
        run_events();
        return stop_pending_;
    }
    if ((irq_dirty_ || irq_best_ >= 0) && take_interrupt()) {
        run_events();
        return stop_pending_;
    }
    if (idle_) {
        check_irq();
        if (irq_wake_)
            idle_ = false;  // a request it cannot take now: on after IDLE
        else if (!sleep(until))
            return Stop::Idle;
        return stop_pending_;
    }
    if (fetch_hook(cur_pc_) && on_fetch_(cur_pc_))
        return Stop::Breakpoint;

    if (ip_ & 1) {
        raise_trap(kIllina);
        return Stop::None;
    }
    const Decoded* d = decode_fast(cur_pc_);
    if (!d) {
        const std::uint8_t b0 = peek8(cur_pc_);
        const bool protected_op = b0 == 0xA5 || b0 == 0xA7 || b0 == 0x87 || b0 == 0x97 || b0 == 0xB5 || b0 == 0xB7;
        if (stop_on_undefined && !protected_op) return Stop::Undefined;
        raise_trap(protected_op ? kPrtflt : kUndopc);
        ip_ = static_cast<std::uint16_t>(ip_ + 2);
        cycles_ += 2;
        ++instructions_;
        return stop_pending_;
    }
    const Addr at = cur_pc_;
    const std::uint64_t c0 = cycles_;
    kHandlers[d->handler](*this, *d);
    count_exec(at, c0);
    return stop_pending_;
}

Stop Machine::run_to(std::uint64_t cycle, std::uint64_t instructions) {
    // The fetch hook before every instruction: step() calls it.
    if (on_fetch_ && (fetch_skip || !fetch_filter_)) return Stop::None;
    while (cycles_ < cycle && instructions_ < instructions) {
        if (attention_) {
            if (stop_requested_ || pwrdn_ || pending_traps_) break;
            if (irq_dirty_) check_irq();
            if (idle_) {  // as step(); attention_ stays set while idle
                if (irq_takes()) break;
                if (irq_wake_) {
                    idle_ = false;
                } else {
                    if (!sleep(cycle)) break;
                    continue;
                }
            }
            attention_ = false;
        }
        if (irq_takes()) break;
        const Addr pc_now = pc();
        if (ip_ & 1) break;
        const Decoded* d = decode_fast(pc_now);
        if (!d || (d->flags & Decoded::kBp)) break;  // undefined, a possible breakpoint
        cur_pc_ = pc_now;
        stop_pending_ = Stop::None;
        const std::uint64_t c0 = cycles_;
        kHandlers[d->handler](*this, *d);
        count_exec(pc_now, c0);
        if (stop_pending_ != Stop::None) return stop_pending_;
    }
    return Stop::None;
}

Stop Machine::run(std::uint64_t max_instructions) {
    const std::uint64_t end = max_instructions ? instructions_ + max_instructions : ~std::uint64_t{0};
    // Interrupt entries and idle ticks are steps that run no instruction;
    // the step limit keeps a CPU that idles forever from looping here.
    const std::uint64_t max_steps = max_instructions ? 4 * max_instructions + 16 : ~std::uint64_t{0};
    for (std::uint64_t steps = 0; instructions_ < end && steps < max_steps; ++steps) {
        const Stop s = step();
        if (s != Stop::None) return s;
    }
    return Stop::None;
}

}  // namespace oc166::sim
