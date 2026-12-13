# TARA16: A 16-bit Processor in Logisim

A 16-bit processor built in Logisim for CS2300 course . The design has a datapath, a ROM-based control unit, and a Python emulator used for verification. This README summarizes the final (TH6) stage, which adds memory access, branches, subroutines and a stack. See `TARA16_documentation.pdf` for the full report.

## Repository contents

| Path | Description |
|------|-------------|
| `TARA16.circ` | Main Logisim circuit (datapath, control unit, RAM) |
| `control_rom.hex` | Control ROM image, generated from the microcode |
| `TARA_emulator.py` | Python emulator for the TARA16 instruction set |
| `progs/` | Test programs and integration programs |
| `TARA16_documentation.pdf` | Full design report |

## Running the processor

1. Open `TARA16.circ` in Logisim.
2. Load `control_rom.hex` into the control ROM.
3. Load a program image from `progs/` into the RAM (through `main`).
4. Reset the simulation, set `RST = 1` for two ticks, then set `RST = 0`.
5. Run until `HLT` and compare the registers and memory with the expected values.

> Note: if registers show blue or red (floating or error) values at start-up, `RST` was not wired to both blocks or the two-tick reset step was skipped.

## Architecture

The design has two parts:

- **Datapath** (`datapath_cir`): PC, MAR, MDR, IR, decoder, `regfile8x16`, `alu16`, `status_reg`.
- **Control unit**: a ROM addressed by `Z`, `N`, `OPCODE` and `TSTATE`. Each instruction ends with `STEP_RESET`, which returns the step counter to fetch.

### Register conventions

| Register | Role |
|----------|------|
| R0 to R5 | General purpose |
| R6 | Link register (written by `CALL`, read by `RET`) |
| R7 | Stack pointer |

`R7` must be initialised to a valid, even, writable address before any stack operation. The stack grows downward by 2 bytes per word.

## Instruction set additions (TH6)

TH6 adds 11 instructions on top of the earlier datapath and control unit:

| Group | Instructions | New hardware |
|-------|--------------|--------------|
| Memory | `LDW`, `STW`, `LDB`, `STB` | Address formed on the ALU, byte-lane select, byte write enables |
| Control transfer | `JMP`, `BZ`, `BN` | Branch and jump unit: PC target adder, shifter, `PC_CTRL` mode |
| Subroutine | `CALL`, `RET` | Register-index mux, forced index 6 (R6) |
| Stack | `PUSH`, `POP` | Register-index mux, forced index 7 (R7), IMM mode for constant 2 |

| Instruction | Opcode | Execute-state summary (from T3) |
|-------------|--------|---------------------------------|
| `LDW` | 5 | T3: IMM = off5 (mode 4). T4: ALU adds RA and IMM, result into MAR. T5: `MEM_READ`. T6: bus = MEM, write RD, `STEP_RESET` |
| `STW` | 6 | T3: IMM = off5. T4: address into MAR as for `LDW`. T5: bus = RF (A = RD), `MEM_WRITE`, `STEP_RESET` |
| `LDB` | 7 | As `LDW`, with `BYTE_MODE = 1` in T6 |
| `STB` | 8 | As `STW`, with `BYTE_WRITE = 1` in T5 |
| `BZ` | 20 | T3: A = RD, B = IMM (0), ADD, `STATUS_WE`. T4: if Z, `PC_LOAD` with `PC_CTRL = 2`; always `STEP_RESET` |
| `BN` | 21 | As `BZ`, deciding on N |
| `JMP` | 22 | T3: `PC_LOAD`, `PC_CTRL = 2`, `STEP_RESET` |
| `CALL` | 23 | T3: bus = PC, write R6 (`WA_SEL = 1`), `PC_LOAD` with `PC_CTRL = 2`, `STEP_RESET` |
| `RET` | 24 | T3: bus = RF, A = R6, `PC_LOAD`, `PC_CTRL = 0`, `STEP_RESET` |
| `PUSH` | 25 | T3: IMM = 2. T4: R7 - 2 written to R7 and MAR. T5: RD written to memory, `STEP_RESET` |
| `POP` | 26 | T3: R7 to MAR, IMM = 2. T4: `MEM_READ`. T5: MEM to RD. T6: R7 + 2 written to R7, `STEP_RESET` |

### Memory interface

- **Effective address:** `Rb + ext(off5)`. The ALU adds the base register and the sign-extended 5-bit offset (IMM mode 4, range -16 to 15). The result goes into MAR from the **ALU result path**, not from the bus source used for data transfers.
- **RAM:** 2048 bytes, organised as 1024 words. The address is 10 bits: `ADDR[10:1]` goes to the RAM and `ADDR[0]` is kept for byte selection.
- **Byte order:** big-endian. An even address holds the high byte (bits 15:8) and an odd address holds the low byte (bits 7:0).
- **`LDB`:** the byte-read mux on MDR is selected by `BYTE_SELECT = NOT MAR[0]`. The byte is zero-extended to 16 bits.
- **`STB`:** `ram_word` is set to "Use byte enables" and a 16-bit mux copies the stored byte into both lanes. Only the enabled lane is written, so the neighbouring byte is never corrupted.

```
BE1 = NOT(BYTE_WRITE) OR NOT(ADDR[0])
BE0 = NOT(BYTE_WRITE) OR ADDR[0]
```

| `BYTE_WRITE` | `ADDR[0]` | `BE1` (15:8) | `BE0` (7:0) | Meaning |
|:-:|:-:|:-:|:-:|---------|
| 0 | x | 1 | 1 | `STW`: whole word written |
| 1 | 0 | 1 | 0 | `STB` to even address: high byte only |
| 1 | 1 | 0 | 1 | `STB` to odd address: low byte only |

### Branch and jump unit

- **Target address:** `target = PC_next + ext(rel) * 2`. Offsets count instructions while the PC counts bytes (2 bytes per instruction), so a left shift by 1 sits in front of the branch adder. The base is `PC_next` (the already-incremented PC). This must be identical in the hardware, the microcode and the assembler.
- **Offset fields:** `rel8` (bits 7:0) for `BZ` and `BN`, `rel11` (bits 10:0) for `JMP` and `CALL`, selected by `FORMAT[1]` and sign-extended before the shift.
- **`PC_CTRL`:** mode 0 loads from the bus, mode 1 is PC + 2, mode 2 (`BRANCH_TARGET`) loads from the branch adder.
- **`BZ` / `BN` in two states:** at T3, Rt passes through the ALU (Rt + 0) and `STATUS_WE` latches Z and N from Rt itself, so the branch never depends on an earlier operation's flags. At T4 the latched flag is part of the control ROM address, and the ROM emits either the branch-taken or the not-taken word. Fetch T2 also loads `IMM = 0` so the ALU can add 0 at T3.

### Link and stack paths

The register-file read index comes from a 4-input mux in front of port A, selected by `A_SEL1, A_SEL`. The write index is selected by `WA_SEL`, which also offers constants 6 and 7.

| `A_SEL1, A_SEL` | Index used | Used by |
|:-:|------------|---------|
| 0 | RA (base or source) | `LDW`, `STW`, `LDB`, `STB`, ALU instructions |
| 1 | RD (data, test or stack register) | `BZ`, `BN`, `STW` data, `PUSH` data |
| 2 | constant 6 (R6) | `RET` |
| 3 | constant 7 (R7) | `PUSH`, `POP` |

- **`CALL`** writes the already-incremented PC to R6 and loads the branch target on the same clock edge, so R6 receives the address of the next instruction.
- **`PUSH`** decrements first, then stores. **`POP`** loads first, then increments, mirroring `PUSH` exactly. The order matters, otherwise the stack is silently corrupted.
- **`POP R7`** is defined behaviour: R7 receives the popped value and is then incremented, leaving `mem[old R7] + 2` in R7.
- `IMM_MODE 6` supplies the constant `0x0002` for the stack pointer step.

## Control word (31 bits)

The control word grew from 30 to 31 bits in TH6. `A_SEL1` was added as bit 30, `BYTE_WRITE` (bit 26) is now used, and `BYTE_SELECT` was removed from the control word because the byte lane for loads is driven directly by the address.

| Bits | Field | Goes to |
|------|-------|---------|
| 2:0 | `BUS_SRC` | 3-to-8 decoder in `main` (none, PC, MDR, IR, IMM, RF, ALU, MEM) |
| 3 | `PC_LOAD` | `datapath_cir` |
| 5:4 | `PC_CTRL` | `datapath_cir` (0 bus, 1 PC + 2, 2 `BRANCH_TARGET`) |
| 6 | `MAR_LOAD` | `datapath_cir` |
| 7 | `MDR_LOAD` | `datapath_cir` |
| 8 | `IR_LOAD` | `datapath_cir` |
| 9 | `IMM_LOAD` | `datapath_cir` |
| 12:10 | `IMM_MODE` | `datapath_cir` (4 sign-ext off5, 5 zero, 6 constant 2) |
| 13 | `A_SEL` | `datapath_cir` (A-mux select bit 0) |
| 14 | `B_SEL` | `datapath_cir` |
| 15 | `RF_WRITE` | `datapath_cir` |
| 17:16 | `WA_SEL` | `datapath_cir` |
| 18 | `STATUS_WE` | `datapath_cir` |
| 23:19 | `ALU_SELECT` | `datapath_cir` |
| 24 | `MEM_READ` | `datapath_cir` |
| 25 | `MEM_WRITE` | `datapath_cir` |
| 26 | `BYTE_WRITE` | `ram_word` (used from TH6) |
| 27 | `BYTE_MODE` | `datapath_cir` |
| 28 | `STEP_RESET` | `t_state_counter` |
| 29 | `HALT` | NOT then AND clock gate in `main` |
| 30 | `A_SEL1` | `datapath_cir` (A-mux select bit 1, new in TH6) |

## Unimplemented opcodes

`MUL` (opcode 12) and opcodes 27 to 31 have no hardware. Their control ROM entry is just `STEP_RESET`, so the processor fetches, does nothing, and moves to the next instruction (a no-op).

TARA Studio does execute `MUL`, so a program containing `MUL` would give a different final state on the simulator and on this processor. No program checked against TARA Studio uses `MUL`; the multiplication program uses repeated addition instead.

## Verification

Unit tests, each run to `HLT`:

| Test | What it checks | Expected after `HLT` |
|------|----------------|----------------------|
| `T6_01_LDW_STW` | Word store and load, negative offset | R1 = 1235, R2 = 0040, R3 = 1234, R4 = 1235, PC = 0012 |
| `T6_02_LDB` | Big-endian byte loads | R1 = ABCD, R2 = 0060, R3 = 00AB, R4 = 00CD, PC = 000E |
| `T6_03_BZ_loop_JMP` | `BZ` taken at loop end, `JMP` back | R2 = 000F, PC = 000E |
| `T6_04_BN_taken_not_taken` | `BN` taken and not taken | R3 = FFFF, R5 = 0001, R6 = 0009, PC = 0010 |
| `T6_05_CALL_RET` | Link value and return | R1 = 006F, R6 = 0004, PC = 0008 |
| `T6_06_PUSH_POP` | Stack order, R7 restored | R1 = 0011, R2 = 0022, R3 = 0022, R4 = 0011, R7 = 0800, PC = 0012; mem[07FE] = 0011, mem[07FC] = 0022 |
| `T6_07_STB_high_low_byte` | Byte stores keep neighbour byte | R0 = 00AB, R1 = 1234, R2 = 0040, R3 = 00AB, R4 = 00CD, R5 = AB34, R6 = ABCD, PC = 0018; word at 0040 = ABCD |
| `T6_08_MUL_unimplemented` | `MUL` acts as a no-op | R1 = 0006, PC = 0008 |

Two TARA Studio conventions were checked:

| Convention | Hardware assumption | How it was checked |
|------------|---------------------|--------------------|
| PC-relative base | `PC_next` (already + 2) | `JMP` to the very next instruction should encode `rel11 = 0` |
| `off5` signed | Range -16 to 15 | `LDW R1, -1(R2)` should assemble |

### Integration programs

Each program is written and run in TARA Studio, assembled to hex, loaded into the RAM of this processor and run to `HLT`. The final registers and memory words are then compared with TARA Studio. Data sits at even addresses, R7 is initialised before any `PUSH` or `CALL`, and `MUL` is not used.

| # | Program | Instructions exercised |
|---|---------|------------------------|
| 1 | Register addition | `LIL`, `LIH`, `ADD` |
| 2 | Memory subtraction | `LDW`, `SUB`, `STW` |
| 3 | Determination of parity | `AND`, `SHR`, `BZ`, `JMP` |
| 4 | Multiplication by repeated addition | `ADD`, `ADDI`, `BZ` or `BN` loop |
| 5 | Sum of a 16-bit array | `LDW` with moving base, loop |
| 6 | Maximum of a 16-bit array | `LDW`, `SLT` or `SUB` then `BN`, loop |

## Design pitfalls worth knowing

- **MAR source:** the effective address must come from the ALU result path, not the data-transfer bus source.
- **PC-relative base:** it must be `PC_next` everywhere (hardware, microcode, assembler), or loops run one instruction too far or short.
- **`STB` and the neighbour byte:** `ram_word` must be in "Use byte enables" mode, with `BE1`/`BE0` reaching the correct ports.
- **`BZ` / `BN` flags:** `STATUS_WE` must be asserted at T3, otherwise the branch uses stale flags.
- **`CALL` link:** R6 must be written on the same edge as the PC load, otherwise the return address is off by 2.
