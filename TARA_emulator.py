#!/usr/bin/env python3
"""
G36 TH6 microcode generator.

Builds the 2048-word control ROM for control_word and writes it as a
Logisim "v2.0 raw" hex file.

  ROM address (11 bits) = {Z, N, OPCODE[4:0], T[3:0]}
                           bit10 bit9 bits8:4   bits3:0
  ROM data    (31 bits) = the fields in FIELDS below, LSB first.

TH5 core:  NOP HLT MOV LIL LIH ADD SUB ADDI AND OR XOR NOT SHL SHR SLT
TH6 adds:  LDW STW LDB STB  BZ BN JMP CALL RET PUSH POP
MUL (12) and 27-31 are unimplemented: they take the SAFE word (back to fetch).

Usage:  python3 G36_th6_microcode_gen.py [G36_th6_control_rom.hex]
"""

import sys

# ---------------------------------------------------------------------------
# 1. Control-word layout  (LSB first -- this is also the ROM splitter order)
# ---------------------------------------------------------------------------
FIELDS = [
    ("BUS_SRC",    3),   # bits  2:0   -> 3-to-8 decoder -> *_OUT enables
    ("PC_LOAD",    1),   # bit   3
    ("PC_CTRL",    2),   # bits  5:4   PC input mux select
    ("MAR_LOAD",   1),   # bit   6
    ("MDR_LOAD",   1),   # bit   7
    ("IR_LOAD",    1),   # bit   8
    ("IMM_LOAD",   1),   # bit   9
    ("IMM_MODE",   3),   # bits 12:10  imm_unit MODE
    ("A_SEL",      1),   # bit  13     RF port-A address mux
    ("B_SEL",      1),   # bit  14     ALU B mux
    ("RF_WRITE",   1),   # bit  15
    ("WA_SEL",     2),   # bits 17:16  RF write-address mux
    ("STATUS_WE",  1),   # bit  18
    ("ALU_SELECT", 5),   # bits 23:19
    ("MEM_READ",   1),   # bit  24
    ("MEM_WRITE",  1),   # bit  25
    ("BYTE_WRITE", 1),   # bit  26     ram_word byte store (STB)
    ("BYTE_MODE",  1),   # bit  27
    ("STEP_RESET", 1),   # bit  28     -> t_state_counter only
    ("HALT",       1),   # bit  29     -> clock gate in main
    ("A_SEL1",     1),   # bit  30     A mux select bit 1 (R6/R7)
]

POS = {}
_bit = 0
for _name, _w in FIELDS:
    POS[_name] = (_bit, _w)
    _bit += _w
WORD_BITS = _bit
assert WORD_BITS == 31, WORD_BITS

ADDR_BITS = 11
ROM_WORDS = 1 << ADDR_BITS          # 2048
FETCH_LEN = 3                       # T0..T2 are fetch

# ---------------------------------------------------------------------------
# 2. Select codes -- taken from YOUR datapath_cir mux wiring
# ---------------------------------------------------------------------------
BUS = dict(NONE=0, PC=1, MDR=2, IR=3, IMM=4, RF=5, ALU=6, MEM=7)

# PC mux (250,910): in0 = bus, in1 = PC+2 adder, in2 = BRANCH_TARGET
PC_FROM_BUS, PC_PLUS2, PC_BRANCH = 0, 1, 2

# WA mux (910,600): in0 = RD, in1 = const 6, in2 = const 7, in3 = RD
WA_RD, WA_R6, WA_R7 = 0, 1, 2

# A mux (980,430), 2-bit select {A_SEL1, A_SEL}:
#   0 = RA, 1 = RD, 2 = const 6 (R6, link), 3 = const 7 (R7, stack pointer)
A_RA, A_RD = 0, 1
A_R6 = dict(A_SEL=0, A_SEL1=1)      # use as  w(..., **A_R6)
A_R7 = dict(A_SEL=1, A_SEL1=1)      # use as  w(..., **A_R7)

# B mux (1340,630): in0 = QB (RB), in1 = immediate register
B_RB, B_IMM = 0, 1

# imm_unit MODE
IMM_ZX8, IMM_SX8, IMM_HI8, IMM_00FF, IMM_SXOFF5, IMM_ZERO = 0, 1, 2, 3, 4, 5
IMM_TWO = 6                         # mux in6 = Constant 0x0002 (for R7 +/- 2)

# ALU OP = opcode number (your RESULT_MUX inputs are IN9, IN10, ...)
ALU_ADD, ALU_SUB, ALU_AND, ALU_OR, ALU_XOR = 9, 10, 13, 14, 15
ALU_NOT, ALU_SHL, ALU_SHR, ALU_SLT = 16, 17, 18, 19

# Opcodes (TARA ISA opcode map). 12 = MUL and 27-31 are not implemented.
OP = dict(NOP=0, HLT=1, MOV=2, LIL=3, LIH=4,
          LDW=5, STW=6, LDB=7, STB=8,
          ADD=9, SUB=10, ADDI=11, AND=13, OR=14, XOR=15, NOT=16,
          SHL=17, SHR=18, SLT=19, BZ=20, BN=21, JMP=22, CALL=23,
          RET=24, PUSH=25, POP=26)

# ---------------------------------------------------------------------------
# 3. Word builder
# ---------------------------------------------------------------------------
def w(bus="NONE", **fields):
    """Pack one control word. Unnamed fields are 0."""
    word = BUS[bus] << POS["BUS_SRC"][0]
    for name, val in fields.items():
        lo, width = POS[name]
        if not 0 <= val < (1 << width):
            raise ValueError(f"{name}={val} does not fit in {width} bits")
        word |= val << lo
    return word


def field(word, name):
    lo, width = POS[name]
    return (word >> lo) & ((1 << width) - 1)


def addr(z, n, op, t):
    return (z << 10) | (n << 9) | (op << 4) | t


SAFE = w(STEP_RESET=1)              # every unused slot: go back to fetch

# ---------------------------------------------------------------------------
# 4. Fetch (identical for every opcode -- IR is stale during T0..T2)
#    RAM is synchronous: data appears after the edge where MEM_READ=1,
#    and MEM_READ also drives the RAM's OE, so keep it on in T2.
# ---------------------------------------------------------------------------
FETCH = [
    w("PC", MAR_LOAD=1),                                        # T0 MAR <- PC
    w(MEM_READ=1),                                              # T1 read
    w("MEM", MEM_READ=1, IR_LOAD=1, PC_LOAD=1, PC_CTRL=PC_PLUS2,
      IMM_LOAD=1, IMM_MODE=IMM_ZERO),            # T2 IR <- M, PC += 2, IMM <- 0 (for BZ/BN)
]
assert len(FETCH) == FETCH_LEN

# ---------------------------------------------------------------------------
# 5. Execute microcode: PROGRAM[opcode](z, n) -> list of words from T3 on.
#    Last word must have STEP_RESET=1 (or HALT=1).
# ---------------------------------------------------------------------------
PROGRAM = {}

def instr(name):
    def deco(fn):
        PROGRAM[OP[name]] = fn
        return fn
    return deco


@instr("NOP")
def _nop(z, n):
    return [w(STEP_RESET=1)]


@instr("HLT")
def _hlt(z, n):
    # Gated clock stops on this word, so the machine stays here.
    return [w(HALT=1)]


@instr("ADD")                       # Rd <- Ra + Rb   (one state)
def _add(z, n):
    return [w("ALU", A_SEL=A_RA, B_SEL=B_RB, ALU_SELECT=ALU_ADD,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]


@instr("LIL")                       # Rd <- zero-extended imm8
def _lil(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_ZX8),                     # T3 IMM <- 00:imm8
            w("IMM", WA_SEL=WA_RD, RF_WRITE=1, STEP_RESET=1)]    # T4 Rd <- IMM


@instr("LIH")                       # Rd <- imm8:Rd[7:0]  (low byte kept)
def _lih(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_00FF),                    # T3 IMM <- 0x00FF
            w("ALU", A_SEL=A_RD, B_SEL=B_IMM, ALU_SELECT=ALU_AND,
              WA_SEL=WA_RD, RF_WRITE=1),                         # T4 Rd <- Rd & 0x00FF
            w(IMM_LOAD=1, IMM_MODE=IMM_HI8),                     # T5 IMM <- imm8:00
            w("ALU", A_SEL=A_RD, B_SEL=B_IMM, ALU_SELECT=ALU_OR,
              WA_SEL=WA_RD, RF_WRITE=1, STEP_RESET=1)]           # T6 Rd <- Rd | IMM


@instr("ADDI")                      # Rd <- Rd + sign-extended imm8
def _addi(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_SX8),                     # T3 IMM <- sext(imm8)
            w("ALU", A_SEL=A_RD, B_SEL=B_IMM, ALU_SELECT=ALU_ADD,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]  # T4 Rd <- Rd + IMM


@instr("SUB")                       # Rd <- Ra - Rb   (one state)
def _sub(z, n):
    return [w("ALU", A_SEL=A_RA, B_SEL=B_RB, ALU_SELECT=ALU_SUB,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]

@instr("AND")                       # Rd <- Ra & Rb   (one state)
def _and(z, n):
    return [w("ALU", A_SEL=A_RA, B_SEL=B_RB, ALU_SELECT=ALU_AND,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]

@instr("OR")                        # Rd <- Ra | Rb   (one state)
def _or(z, n):
    return [w("ALU", A_SEL=A_RA, B_SEL=B_RB, ALU_SELECT=ALU_OR,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]

@instr("XOR")                       # Rd <- Ra ^ Rb   (one state)
def _xor(z, n):
    return [w("ALU", A_SEL=A_RA, B_SEL=B_RB, ALU_SELECT=ALU_XOR,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]

@instr("SLT")                       # Rd <- (Ra < Rb) signed   (one state)
def _slt(z, n):
    return [w("ALU", A_SEL=A_RA, B_SEL=B_RB, ALU_SELECT=ALU_SLT,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]

@instr("NOT")                       # Rd <- ~Ra   (one state)
def _not(z, n):
    return [w("ALU", A_SEL=A_RA, B_SEL=B_RB, ALU_SELECT=ALU_NOT,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]

# SHL/SHR are "SHL Rd, imm": the value is Rd itself and the shift amount
# is the imm8 field, so read Rd on port A and the immediate on B.
@instr("SHL")                       # Rd <- Rd << imm8
def _shl(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_ZX8),                     # T3 IMM <- imm8
            w("ALU", A_SEL=A_RD, B_SEL=B_IMM, ALU_SELECT=ALU_SHL,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]

@instr("SHR")                       # Rd <- Rd >> imm8 (logical)
def _shr(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_ZX8),                     # T3 IMM <- imm8
            w("ALU", A_SEL=A_RD, B_SEL=B_IMM, ALU_SELECT=ALU_SHR,
              WA_SEL=WA_RD, RF_WRITE=1, STATUS_WE=1, STEP_RESET=1)]

@instr("MOV")                       # Rd <- Ra
def _mov(z, n):
    return [w("RF", A_SEL=A_RA, WA_SEL=WA_RD, RF_WRITE=1, STEP_RESET=1)]


# ===========================================================================
# TH6
# F4 layout: op | rdata[10:8] (= RD field) | rbase[7:5] (= RA field) | off5
# ===========================================================================

@instr("LDW")                       # Rd <- mem[Rb + ext(off5)]   (worked example)
def _ldw(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_SXOFF5),                  # T3 IMM <- ext(off5)
            w("ALU", A_SEL=A_RA, B_SEL=B_IMM, ALU_SELECT=ALU_ADD,
              MAR_LOAD=1),                                       # T4 MAR <- Rb + IMM
            w(MEM_READ=1),                                       # T5 read (sync RAM)
            w("MEM", MEM_READ=1, WA_SEL=WA_RD, RF_WRITE=1,
              STEP_RESET=1)]                                     # T6 Rd <- mem


@instr("BZ")                        # if Rt == 0: PC <- target    (worked example)
def _bz(z, n):
    # IMM already holds 0 (loaded in fetch T2), so Rt + 0 sets the flags.
    words = [w(A_SEL=A_RD, B_SEL=B_IMM, ALU_SELECT=ALU_ADD,
               STATUS_WE=1)]                                     # T3 flags <- Rt
    if z:                                                        # T4: ROM address has new Z
        words.append(w(PC_LOAD=1, PC_CTRL=PC_BRANCH, STEP_RESET=1))
    else:
        words.append(w(STEP_RESET=1))
    return words


@instr("LDB")                       # Rd <- zero-extended byte at mem[Rb + off5]
def _ldb(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_SXOFF5),                  # T3 IMM <- off5
            w("ALU", A_SEL=A_RA, B_SEL=B_IMM, ALU_SELECT=ALU_ADD,
              MAR_LOAD=1),                                       # T4 MAR <- Rb + off5
            w(MEM_READ=1),                                       # T5 read
            w("MEM", MEM_READ=1, BYTE_MODE=1, WA_SEL=WA_RD,
              RF_WRITE=1, STEP_RESET=1)]                         # T6 Rd <- byte (by ADDR[0])


@instr("STW")                       # mem[Rb + off5] <- Rs (whole word)
def _stw(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_SXOFF5),                  # T3 IMM <- off5
            w("ALU", A_SEL=A_RA, B_SEL=B_IMM, ALU_SELECT=ALU_ADD,
              MAR_LOAD=1),                                       # T4 MAR <- Rb + off5
            w("RF", A_SEL=A_RD, MEM_WRITE=1, STEP_RESET=1)]      # T5 write Rs


@instr("STB")                       # byte at mem[Rb + off5] <- low byte of Rs
def _stb(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_SXOFF5),
            w("ALU", A_SEL=A_RA, B_SEL=B_IMM, ALU_SELECT=ALU_ADD,
              MAR_LOAD=1),
            w("RF", A_SEL=A_RD, MEM_WRITE=1, BYTE_WRITE=1,
              STEP_RESET=1)]                                     # only one byte written


@instr("BN")                        # if Rt < 0: PC <- target
def _bn(z, n):
    words = [w(A_SEL=A_RD, B_SEL=B_IMM, ALU_SELECT=ALU_ADD,
               STATUS_WE=1)]                                     # T3 flags <- Rt + 0
    if n:                                                        # T4 uses the new N
        words.append(w(PC_LOAD=1, PC_CTRL=PC_BRANCH, STEP_RESET=1))
    else:
        words.append(w(STEP_RESET=1))
    return words


@instr("JMP")                       # PC <- PC + rel11*2
def _jmp(z, n):
    return [w(PC_LOAD=1, PC_CTRL=PC_BRANCH, STEP_RESET=1)]


@instr("CALL")                      # R6 <- next PC ; PC <- target  (same clock edge)
def _call(z, n):
    return [w("PC", WA_SEL=WA_R6, RF_WRITE=1,
              PC_LOAD=1, PC_CTRL=PC_BRANCH, STEP_RESET=1)]


@instr("RET")                       # PC <- R6
def _ret(z, n):
    return [w("RF", **A_R6, PC_LOAD=1, PC_CTRL=PC_FROM_BUS, STEP_RESET=1)]


@instr("PUSH")                      # R7 <- R7 - 2 ; mem[R7] <- Rs
def _push(z, n):
    return [w(IMM_LOAD=1, IMM_MODE=IMM_TWO),                     # T3 IMM <- 2
            w("ALU", **A_R7, B_SEL=B_IMM, ALU_SELECT=ALU_SUB,
              WA_SEL=WA_R7, RF_WRITE=1, MAR_LOAD=1),             # T4 R7 and MAR <- R7 - 2
            w("RF", A_SEL=A_RD, MEM_WRITE=1, STEP_RESET=1)]      # T5 mem[R7] <- Rs


@instr("POP")                       # Rd <- mem[R7] ; R7 <- R7 + 2
def _pop(z, n):
    return [w("RF", **A_R7, MAR_LOAD=1,
              IMM_LOAD=1, IMM_MODE=IMM_TWO),                     # T3 MAR <- R7, IMM <- 2
            w(MEM_READ=1),                                       # T4 read
            w("MEM", MEM_READ=1, WA_SEL=WA_RD, RF_WRITE=1),      # T5 Rd <- mem
            w("ALU", **A_R7, B_SEL=B_IMM, ALU_SELECT=ALU_ADD,
              WA_SEL=WA_R7, RF_WRITE=1, STEP_RESET=1)]           # T6 R7 <- R7 + 2


# ---------------------------------------------------------------------------
# 6. Build the ROM
# ---------------------------------------------------------------------------
def build():
    rom = [SAFE] * ROM_WORDS
    length = {}
    for z in (0, 1):
        for n in (0, 1):
            for op in range(32):
                body = PROGRAM[op](z, n) if op in PROGRAM else [SAFE]
                steps = FETCH + body
                if len(steps) > 16:
                    raise ValueError(f"opcode {op}: {len(steps)} states > 16")
                for t, word in enumerate(steps):
                    rom[addr(z, n, op, t)] = word
                length[(z, n, op)] = len(steps)
    return rom, length


# ---------------------------------------------------------------------------
# 7. Checks
# ---------------------------------------------------------------------------
PC_FIELDS = {"PC_LOAD", "PC_CTRL"}

def check(rom, length):
    errors = []
    # 1. fetch identical everywhere
    for z in (0, 1):
        for n in (0, 1):
            for op in range(32):
                for t in range(FETCH_LEN):
                    if rom[addr(z, n, op, t)] != FETCH[t]:
                        errors.append(f"fetch T{t} differs at z={z} n={n} op={op}")
    # 2. each path ends with STEP_RESET/HALT, and nothing ends early
    for (z, n, op), L in length.items():
        for t in range(FETCH_LEN, L):
            wd = rom[addr(z, n, op, t)]
            ends = field(wd, "STEP_RESET") or field(wd, "HALT")
            if t == L - 1 and not ends:
                errors.append(f"op {op} z={z} n={n}: last state T{t} has no STEP_RESET/HALT")
            if t < L - 1 and ends:
                errors.append(f"op {op} z={z} n={n}: T{t} ends early, later states unreachable")
    # 3. never read and write memory together
    for a, wd in enumerate(rom):
        if field(wd, "MEM_READ") and field(wd, "MEM_WRITE"):
            errors.append(f"addr {a:#05x}: MEM_READ and MEM_WRITE both set")
    # 4. byte controls only with their memory operation
    for a, wd in enumerate(rom):
        if field(wd, "BYTE_WRITE") and not field(wd, "MEM_WRITE"):
            errors.append(f"addr {a:#05x}: BYTE_WRITE without MEM_WRITE")
        if field(wd, "BYTE_MODE") and field(wd, "BUS_SRC") != BUS["MEM"]:
            errors.append(f"addr {a:#05x}: BYTE_MODE without BUS=MEM")
    # 5. Z/N variants may differ only in PC fields
    mask = 0
    for name in PC_FIELDS:
        lo, width = POS[name]
        mask |= ((1 << width) - 1) << lo
    for op in range(32):
        for t in range(16):
            ref = rom[addr(0, 0, op, t)]
            for z, n in ((0, 1), (1, 0), (1, 1)):
                if (rom[addr(z, n, op, t)] ^ ref) & ~mask:
                    errors.append(f"op {op} T{t}: z/n variants differ outside PC fields")
    # 6. size and width
    if len(rom) != ROM_WORDS:
        errors.append(f"ROM has {len(rom)} words, expected {ROM_WORDS}")
    for a, wd in enumerate(rom):
        if wd >> WORD_BITS:
            errors.append(f"addr {a:#05x}: word wider than {WORD_BITS} bits")
    return errors


# ---------------------------------------------------------------------------
# 8. Write hex
# ---------------------------------------------------------------------------
def write_hex(rom, path):
    with open(path, "w") as fh:
        fh.write("v2.0 raw\n")
        for i in range(0, len(rom), 8):
            fh.write(" ".join(f"{x:x}" for x in rom[i:i + 8]) + "\n")


def main():
    out = sys.argv[1] if len(sys.argv) > 1 else "G36_th6_control_rom.hex"
    rom, length = build()
    errors = check(rom, length)
    for e in errors:
        print("FAIL:", e)
    if errors:
        sys.exit(1)
    write_hex(rom, out)
    print(f"all checks passed, wrote {out} ({ROM_WORDS} x {WORD_BITS} bits)")
    print("ROM splitter ends (LSB first):")
    for i, (name, width) in enumerate(FIELDS):
        lo, _ = POS[name]
        bits = f"{lo}" if width == 1 else f"{lo + width - 1}:{lo}"
        print(f"  end {i:2d}  bits {bits:>5}  {name}")


if __name__ == "__main__":
    main()
