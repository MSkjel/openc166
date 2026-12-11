# Simulator and debugger

The plan is in [debugger-design.md](debugger-design.md). This page says how
to use what exists and where it stands.

## Quick start

```python
from openc166 import sim

s = sim.Simulator.from_file("ca663057.bin", board="5wy19")
s.symbols.load_ghidra("ca663057.symbols.json")   # optional
s.break_at(0x882D0)
print(s.cont())                # Stop(reason='breakpoint', id=1)
print(s.where(), hex(s.r[15]), s.sfr["SYSCON"], s.flag("Z"))
s.watch("PSW.Z", "change")     # bits, SFRs, symbols or addresses
s.step(); s.step_over(); s.step_out()
s.reverse_step()               # deterministic re-run from a snapshot
s.watch(0xE79E, "write"); s.reverse_continue()   # who last wrote 0E79EH?
for i in s.disassemble(count=5): print(hex(i.address), i.text)
snap = s.save(); s.cont(100000); s.load(snap)
```

Your own code, at source level:

```python
import openc166
from openc166 import sim

r = openc166.assemble_file("payload.a66")
s = sim.Simulator.from_result(r, board="c167")
s.break_at("payload.a66:42", condition=lambda m: m.r[4] > 3)
s.cont()
s.step_line(over=True)        # the next source line, over calls ("next")
s.step_line()                 # the next source line, into calls ("step")
```

`step_line()` steps until the PC leaves the code of the current source
line: the C line of a [line marker](compatibility.md#line-markers)
(`# 42 "main.c"`) when the code has one, else the assembly line. A C
line may be many instructions in several places; all of them count as the
line. A breakpoint, watchpoint or `request_stop()` ends the step early.
When a step returns into the middle of a caller's line, the rest of that
line runs too, so the step ends at the start of a line, as in gdb. Without
line information it steps one instruction. The core of it is
`oc166_sim_step_range()`, which steps while the PC stays in given address
ranges.

Command line:

```
openc166-sim disasm image.bin --base 0x80000 --start 0x88046 --count 40
openc166-sim disasm image.bin --base 0x80000 --source > image.a66   # reassembles byte for byte
openc166-sim run image.bin --board 5wy19 --instructions 5000000 --freeze-watchdog
openc166-sim serve image.bin --board 5wy19 --boot-mode --adc 1=0x2A0 --port 5555
openc166 -g payload.json payload.a66      # debug information for the debugger
```

`openc166-sim run` ends with the list of registers and addresses the
firmware touched that nothing models yet, grouped by register: that list
is the modelling to-do (design §3.5).

Ghidra: `python -m openc166.ghidra` is a back-end for Ghidra's Debugger;
see [ghidra.md](ghidra.md).

Editors: `python -m openc166.dap` is a Debug Adapter Protocol server;
[editors/vscode](../editors/vscode/README.md) registers it with VS Code
and shows a launch configuration. Step over and step into go by source
line (`step_line()`), or by instruction in the disassembly view. Step back
and reverse continue work from the toolbar; step back goes by instruction.

Ghidra symbols: run `tools/ghidra/ExportOpenc166Symbols.py` in Ghidra's
Script Manager; load the JSON with `Symbols.load_ghidra()` or the
`ghidraSymbols` launch argument. A CSV export of the Symbol Table window
also works.

## Status by milestone

| # | Milestone | State |
|---|---|---|
| 1 | Debug information | Done. Every byte of the examples maps to a line (python test). |
| 2 | Disassembler | Done. The whole 512 KB stock dump reassembles byte for byte; one data word at 20010H decodes as a `JMPR` that wraps inside its segment, which A166 cannot spell, and stays `DB`. |
| 3 | CPU core, bus, snapshots | Done except the hardware oracle (below). The stock reset path passes all its self-tests: error word 0000H. |
| 4 | Bootloader boots | Done, see "K-line and gkflasher" below. ASC0, CAPCOM and the ADC are modelled; gkflasher identifies the simulated ECU through `openc166-sim serve` (with the application; in boot mode the boot block refuses its memory read at gkflasher's security level, as a real ECU in boot mode would). |
| 5 | Debug core and DAP | Done: breakpoints, watchpoints, stepping, reverse execution, DAP, Ghidra symbols. Keil-syntax conditions are not done (conditions are Python). |
| 6 | Flash model and CAN | Flash done: the 5WY19's Am29F400BB answers the AMD command set (program, erase, autoselect, status polling) on the virtual clock. CAN not started: the controllers are logged storage. |
| 7 | Application runs | Mostly done. With the CAPCOM unit and the SSC stub the stock application runs its scheduler, services the watchdog and answers KWP2000 on the K-line; `gkflasher --id` identifies it through `openc166-sim serve`. GPT1, PWM, CAN and the ports are still logged storage; GPT2 is modelled. |
| 8 | Hardware snapshot | Not started. |

## K-line and gkflasher

`openc166-sim serve` runs the ECU and serves ASC0 at `rfc2217://localhost:5555`
(pyserial's network serial port; `--raw` gives a plain `socket://` stream
instead). gkbus takes that URL as a serial K-line port, unchanged, and so
does gkflasher:

```
openc166-sim serve ca663057.bin --board 5wy19 --adc 1=0x2A0 --port 5556
python3 gkflasher.py -p kline -i rfc2217://127.0.0.1:5556 --id
```

With the stock application this prints "Found! SIMK43 2.0 4mbit", the
calibration `ca663057` / `G7DCMQ1A`, the identification block (boot block
`KR77025242`, program `KR77025161`) and "Immo seems to be disabled".
(gkflasher reads `gkflasher.yml` from its working directory.)

The bridge acts as a K-line interface: the tester's bytes come back to it
as the bus echo, the ECU hears its own transmission, and a break from the
tester is a fast init. pyserial's RFC 2217 client waits for an
acknowledgement of break on and off, which stretches the 25 ms low and the
gap after it to about 75 ms each, too long for the 5WY19; so a break
shorter than 150 ms is replayed as the standard pattern (25 ms low, 25 ms
high, then the tester's next bytes). Simulated time is paced to real time
(a Release build of the library runs the 5WY19 at about 1.3x real time; a
Debug build is too slow for a live tester). Bytes the ECU sends at a baud
rate other than the tester's are dropped.

`--boot-mode` erases the application signature at 9FFF0H in the loaded
image, so `BL_validate_app_launch_or_download` (088000H) runs the boot
block's download loop instead of the application. `--adc 1=...` matters:
the loop resets the CPU while A/D channel 1 (the supply, presumably) reads
below 0C4H.

What the stock boot block does on the K-line, as the simulator shows it:

- It listens at 250 baud and takes the byte 0E0H as the wake-up: the 25 ms
  low of a fast init is a start bit and five zero bits at that rate. Then it
  switches to 10400 baud and expects StartCommunication within about 24 ms.
- It checks its own echo byte by byte while sending.
- It times the P2 delay before a response by sending a dummy byte at about
  250 kbaud (`S0BG = 2`), which a tester at 10400 baud does not receive.
- StartCommunication answers `C1 EF 8F`; StartDiagnosticSession 85H,
  AccessTimingParameters, ReadEcuIdentification (80H gives the
  `KR77025242--KR77025161--G7DCMQ1A...` block, 8CH the boot block version)
  and TesterPresent work.
- SecurityAccess answers 37H (time delay) for about 10 s after power-on.
  Level 01H uses the key gkflasher computes (for this image the seed 6A79H
  gives D9D7H, which the boot block compares with a copy in flash); level
  0FDH compares with a 4-byte key stored after its seed at 3F60H.
- ReadMemoryByAddress of flash needs level 0FDH: at level 01H, which
  gkflasher uses, it answers 33H. gkflasher's automatic identification
  (reading 4 bytes at 90040H, expecting `ca66`) therefore fails in boot
  mode and it offers its manual ECU list. At level 0FDH the same read
  returns `ca663057`.

### The application

With the application signature intact, the reset path calls the
application, which:

- runs its task scheduler from CAPCOM channel CC26 in compare mode 1 on
  T8 (fCPU / 128): the CC26 vector (0E8H) jumps to 0AB7B0H, which sets the
  main loop's flag (0FD64H.4) every fifth call;
- enables compare interrupts on CC4, CC11, CC19, CC21, CC26 and capture
  inputs on CC10, CC13, CC30 (crank and cam, presumably: nothing drives
  them yet), T1 and T8 overflows, ADC, SSC, PWM and CAN2 (XP1);
- talks to its driver chips on the SSC, about 600 words a second, with
  the chip select on P6.7;
- answers on the K-line like the boot block (its ReadEcuIdentification
  block lacks the VIN part), and at SecurityAccess level 01H, with
  gkflasher's key, lets ReadMemoryByAddress read 90040H: `ca663057`, which
  gkflasher's table takes for "SIMK43 2.0 4mbit".

## Boards

A board file in JSON says which chip, which devices on which chip
selects, the reset configuration and the default inputs;
[boards.md](boards.md) describes the format. `board=` and `--board` take a
built-in board or the path of a file:

- `5wy19`: C167CS-LM at 24 MHz (the firmware's baud-rate code divides
  24000000; the design doc said 25); an Am29F400BB flash on CS0, seen at 0
  and 80000H, with its command set; RAM in the CS2 window; the 74HC574
  latch in the CS3 window at 0A000H; XRAM1 (0E000H, 2 KB) and XRAM2
  (0C000H, 6 KB) and CAN1/CAN2 (0EF00H/0EE00H, logged storage) through
  XPERCON.
- `c167cs`, `c167cr`, `c167`, `c166`: the bare chip with the image as ROM
  on CS0.

Devices written in Python go on a chip select with `Simulator.attach()`;
they are not part of snapshots, so reverse execution does not replay them.
`read` and `write` serve the CPU and PEC transfers. The accesses that must
not have side effects (instruction fetch, PEC pointers, and `read()`/`write()`
from a script or the debugger) go to the optional `peek` and `poke`; without
them they read 0FFH and are ignored. A RAM in Python passes the same
functions for both, and code runs from it only with a `peek`.

### Findings on the 5WY19

- External RAM on CS2. The startup code moves the CS2 window to 90000H
  for a moment (`ADDRSEL2 = 0904H`, 64 KB), runs a data bus and march test
  over 91000H..93FFFH, and moves it back to 4 KB at 0FFF000H. Without RAM
  there the test sets bit 14 of its error word; with RAM, every test passes.
  So the board very likely has an external RAM chip, which the OpenGK parts
  list does not show. The application later maps CS2 at 50000H for a
  while (`ADDRSEL2 = 0504H`). In normal running 90000H..9FFFFH is flash
  (the calibration), as the Ghidra project maps it. The chip size is
  unknown; the model has 64 KB.
- `ADDRSEL1 = 1008H` (1 MB at 100000H) and `ADDRSEL4 = 0FFE0H` (4 KB at
  0FFE000H) are programmed but no access to them has been seen yet.

## What the core models, and how closely

- The ignored 4th byte of the `reg,#data8` forms (ADDB, ADDCB, SUBB, SUBCB,
  CMPB, XORB, ANDB, ORB, MOVB: opcodes 07H..77H, E7H) is ignored as on the
  chip: the manual writes them `op RR ## xx`, and Bosch compilers put 0FFH
  there. The assembler writes 00H; the disassembler decodes any value and,
  as for every instruction whose text would not reassemble to the same
  bytes, lists a non-zero byte as `DB`.
- The whole instruction set, decoded from `src/isa/c166.tbl`. Flags follow
  the instruction set manual; an instruction that writes PSW itself
  (`POP PSW`, `BCLR PSW.3`) keeps the value written, not its flag
  update. They are checked by unit tests, not yet against a real C167 (design §6: the MiniMon oracle is the next step).
  Where the manuals leave it open: a division that overflows leaves MDH:MDL
  as they were and sets Z and N from MDL; DIV 8000H by 0FFFFH sets V (UM
  §4.5 PSW, "result cannot be represented"; the ISM names only a zero divisor).
  BFLDL/BFLDH write a 1 of the data even where the mask is 0; the
  protected bits of UM Table 2-1, which take only the masked bits, are not
  modelled.
- Register banks in IRAM through CP; DPP paging; EXTR, EXTP(R), EXTS(R)
  and ATOMIC, which also block interrupts. The debugger steps a sequence as
  one unit.
- System stack with STKOV/STKUN traps. The circular stack of
  SYSCON.STKSZ is **not** modelled: SP moves freely.
- Hardware traps (NMI, stack, UNDOPC, PRTFLT, ILLOPA, ILLINA) with TFR; a
  class B trap aborts the instruction, but side effects already done stay.
- Interrupts by ILVL and GLVL, with PEC for levels 14 and 15. The interrupt
  table is the C167's (`c167_interrupts()`); the ESFR IC addresses of
  CC16..CC31, T7, T8, PWM and XP0..XP3 are from memory of the data sheet
  and should be checked against the firmware's vector use.
- IDLE (UM 20.1): the CPU stops while the peripherals and the watchdog run.
  A request of an enabled source (IR and IE, any ILVL) ends it whatever IEN
  and ILVL are: taken if the CPU can take it (its handler's RETI returns
  after IDLE), else execution goes on after IDLE with the request pending. A
  PEC transfer the CPU can take leaves it idle. The clock runs from event to
  event while idle, no further than the end of a run or a host timer's cycle,
  so inputs wake the CPU in the cycle they arrive. No wake-up delay beyond the
  interrupt entry (the UM gives none).
- SRST, EINIT, PWRDN, SRVWDT, DISWDT. Watchdog at fCPU/2 or /128 with
  WDTREL, and reset flags: power-on sets LHWR, SHWR, SWR; watchdog WDTR,
  SHWR, SWR; SRST SWR. EINIT clears SWR, SHWR, LHWR; SRVWDT clears WDTR.
  SYSCON's configuration bits lock at EINIT.
- Chip selects from ADDRSELx/BUSCONx (BUSACT), with ADDRSEL2 and 4 taking
  priority over 1 and 3.
- The on-chip mask ROM, when the board gives one (`irom`, see
  [boards.md](boards.md#on-chip-rom)), mapped by SYSCON.ROMEN and ROMS1.
- Time: 2 cycles per instruction word, +2 for a taken branch, MUL 10, DIV
  20. Bus wait states are off unless `oc166_sim_bus_waits` is set; then a
  data access outside IRAM and the SFRs costs its bus cycles (XBUS +2,
  external chip selects as BUSCONx gives them). Peripherals schedule events
  on this clock; nothing reads host time, so runs are reproducible.
- Execution profile (`oc166_sim_profile`, `Simulator.profile`): per
  instruction word of a code range, the instructions started there and the
  cycles they took (bus wait states and taken branches included, interrupt
  entries not; the time idle counts at the IDLE instruction). Exact counts, for coverage or a compiler's sample profile.
- Every SFR without a model is plain storage, and its first read and first
  write are logged with the PC. `stop_on_unmodelled` stops there.

## Peripherals

- **ASC0** in its asynchronous modes: frame timing from `S0BG` and
  `S0BRS`, the transmit buffer and shift register (`S0TBIR`, `S0TIR`),
  receive (`S0RIR`) with overrun and framing errors, loopback. Input from
  the host is a byte stream or a low pulse of a given length (a break),
  which the UART frames at its current baud rate when it samples the stop
  bit. Parity is not checked.
- **CAPCOM**: timers T0, T1, T7, T8 (`T01CON`, `T78CON`) with reload and
  overflow interrupts, in timer mode or in counter mode (edges on T0IN and
  T7IN, or GPT2 T6 overflows), and the channels CC0..CC31
  (`CCM0`..`CCM7`). Compare modes 0..3 interrupt at exact match times
  (mode 1 toggles the channel output, mode 3 sets it and the overflow
  clears it; modes 2 and 3 match once per period, again after a write to
  the timer or CCx); a count or a timer write equal to CCx is a match too.
  Compare outputs drive the port latch.
  Capture modes latch the timer on an input edge from a script
  (`capcom_edge`). Double-register compare mode: a bank 2 register
  (CC8..CC15, CC24..CC31) in mode 0 whose bank 1 partner is in mode 1
  toggles the partner's output too, once when both match together.
- **SSC** as SPI master: transfers timed from `SSCBR`, `SSCTIR` and
  `SSCRIR`, the reply from a script (`on_ssc(reply)`, given the word sent
  and port P6 for the chip selects) or 0000H. As a slave, the host clocks
  each word (`oc166_sim_ssc_slave`).
- **GPT2**: timers T5 and T6 in timer mode (`T5CON`, `T6CON`), counting
  fCPU / 2^(TxI + 2) up or down, with overflow/underflow interrupts
  (`T5IR`, `T6IR`) and the T6 reload from `CAPREL` (`T6SR`), which toggles
  `T6OTL`. A CAPIN edge captures T5 into `CAPREL` (`T5SC`, `CI`) and
  clears T5 with `T5CLR`; a T6 overflow clocks the CAPCOM timers in
  counter mode. Counter and gated modes and T5 clocked by T6 hold the
  timer; the external direction input is not modelled. The Bosch EDC15
  and ME7 boot ROMs run their scheduler from T6.
  As for the CAPCOM timers, `sfr["T6"]` shows the running count and
  `T5CON`/`T6CON` set from the debugger start or stop the timer.
- **A/D converter**: single, continuous and scan conversions of 10-bit
  values set from scripts (`set_adc`), 250 cycles each. Setting ADST
  while a conversion runs aborts it and starts again with the new ADCON,
  as the C167CR User's Manual describes. The inputs survive CPU resets;
  only the first power-on sets them to 200H.
- **Flash** on a chip select: the AMD command set, see
  [boards.md](boards.md#flash).
- **Ports** P2, P3, P4, P6, P7, P8: input pins driven by the host
  (`oc166_sim_pin`; read by the CPU where the pin is an input, edges routed
  to CAPCOM, T0IN, T7IN and CAPIN) and a log of the output latch changes
  (`oc166_sim_port_log`).
- Not yet: GPT1, PWM, CAN (logged storage).

Host input to ASC0 is logged with its arrival cycle, so reverse execution
replays it exactly. Loading a snapshot by hand, or sending new input after
going back, starts a new timeline: the input recorded after that point is
dropped.

## Speed

| | |
|---|---|
| Decode cache | Decoded instructions by physical address in 16-byte entries (handler, size, operands), the full decoding beside them; code in IRAM kept with the bytes it was decoded from. Writes forget the instructions they overlap; a remap, flash erase or snapshot load only marks the rest for a check of their bytes at the next use |
| Dispatch | Each decoded instruction names its handler: the general execution, or a direct implementation of its form and width (MOV(B), ALU, shifts, MOVBZ/MOVBS, MUL, jumps, bit operations, calls, returns, PUSH/POP, EXT sequences) with the same accesses, flags and cycles (tested against the general execution on random instructions) |
| Memory | The device at each 256-byte block cached until the chip selects change; RAM, and ROM or flash reading its array, read and written there directly; host reads and writes by blocks |
| Runs | `run_until_cycle` and `continue` run instructions in one loop, which an interrupt, trap, PWRDN, a possible breakpoint (marked in the decoded instruction) or a checkpoint ends; idle, the same loop moves the clock to the next event |
| Host timers | `oc166_sim_host_tick`, `oc166_sim_host_pwm`: periodic writes and interrupt requests applied inside `run_until_cycle`, where a run to their cycle would have stopped |

## Reverse execution

The debugger keeps a snapshot every `interval` instructions (20000 by
default, `set_history()`), thinning out the oldest beyond `limit`.
Reverse step restores the snapshot before the target and runs forward;
reverse continue replays each segment backwards looking for the last
breakpoint or watchpoint hit. Changing state by hand (registers, memory)
clears the history, because a replay would not repeat the change.
