# Protocol Emulator ASIC: verification report

> **In this repository:** the RTL is in `src/`, and `bash tb/run.sh` runs the block and system tests with Icarus Verilog.
> The other `scripts/` files, `constraints/`, `docs/reports/quartus/` and `archive/` named below belong to the development
> workspace and are not published here. Sections 1 to 11 are the report of 2026-12-11; section 12 has the results for the chip.

| | |
|---|---|
| Document | PE-VR-001 |
| Revision | 1.3 (2026-12-18) |
| Status | Issued for RTL revision 1.2 of PE-ARCH-001 (regression 30 / 30 and 88 / 88 PASS) |
| Verified design | `protocol_emulator_top` (14 files in `src/` plus `src/baud_rate_gen.v`, list `rtl.f`) |
| Depends on | PE-ARCH-001 rev 1.2 (normative spec), PE-PLAN-001 (checklist IDs U/S/I/B/X), PE-GAP-001 (gap IDs V1-V7), PE-ASM-001 (assembler) |
| Data sources | Regression and Quartus results of 2026-12-11 (re-run for this report); build history of the block-build / integration / protocol-test / review workflows |

## Revision history

| Rev | Date | Changes |
|---|---|---|
| 1.3 | 2026-12-18 | Section 13: 10BASE-T Ethernet firmware and its test. Section 14: formal verification plan and results. Sections 1 to 12 unchanged. |
| 1.2 | 2026-12-17 | Section 12.4: block and system tests also run with Icarus Verilog; reset start-up corrected in two testbenches. |
| 1.1 | 2026-12-16 | Section 12 added: the chip (SPI host port, 60 MHz, new protocols, layout). Sections 1 to 11 unchanged. |
| 1.0 | 2026-12-11 | First issue. Regression re-run by the author of this report (default seed and `SEEDS="1 2 3"`). |

## Contents

1. Scope and summary
2. Verification strategy
3. Environment
4. Testbench inventory
5. Checklist traceability matrix
6. Timing evidence (waveforms)
7. Bug history
8. Regression results
9. Synthesis and static timing results
10. Coverage gaps, inconsistencies found, future work
11. Sign-off statement
12. Addendum for the chip
13. Addendum: 10BASE-T Ethernet firmware
14. Formal verification

---

## 1. Scope and summary

This report records what has been verified about the Protocol Emulator ASIC RTL, how, and with what result. It
covers functional simulation of every block and of the full chip, the assembler, and the FPGA check build
(Quartus synthesis, fit and static timing). It does not cover physical design, power, or hardware bring-up.

| Item | Result |
|---|---|
| Simulation regression, default seed | **30 / 30 PASS** (26 system-folder testbenches, 3 `baud_rate_gen` IP testbenches, 1 assembler unit-test run) |
| Simulation regression, `SEEDS="1 2 3"` | **88 / 88 PASS** (29 simulations x 3 seeds + 1 assembler run) |
| Checklist coverage (PE-PLAN-001) | U1-U8, S1-S6, I1-I8, B1-B10, X1-X11: every row has at least one passing test (section 5) |
| Functional RTL bugs found and fixed | 19 (section 7), 4 more fixes for timing and lint, plus 10 specification clarifications |
| Quartus 20.1.1 Lite, EP4CE22F17C6 | Synthesis, fit and STA succeed. 6,129 logic elements (27 %), 3,249 registers, 2,048 memory bits, 85 pins. 0 latches, 0 combinational loops, 0 unconstrained paths |
| Timing at 100 MHz (`clk` 10 ns) | **Not met** on the C6 FPGA at the slow corners: Fmax 77.97 MHz, worst setup slack -2.826 ns (85 C). Met at the fast corner (+1.645 ns). Hold, recovery, removal and pulse width are met in all corners |
| Not done | Formal proofs, post-fit gate-level regression of revision 1.2, hardware bring-up, X16_PIN=1 at chip level (section 10) |

---

## 2. Verification strategy

Verification is layered. A layer is trusted only to the extent the layer above could not hide a defect in it.

| Layer | Purpose | Method | Where |
|---|---|---|---|
| L0 Static | Syntax, lint, Verilog-2001 compliance | `vlog -lint -vlog01compat -pedanticerrors` (ModelSim), reported 0 errors / 0 warnings for every block during the build | build reports |
| L1 Unit | Every block against its contract in PE-ARCH-001 section 12 | One self-checking testbench per block: directed vectors plus a cycle-accurate reference model (framers, buffer, IRQ, pin mux, BRG, supervisor) and exhaustive sweeps where the input space is small (CS arbiter 1,024 combinations, Clk_out arbiter 512, 1,024 wishbone addresses) | `tb/unit/tb_<module>.v` |
| L2 Corner | Boundaries, parameter variants (`BUS_W`, address widths, N_SRC, BUF_AW), reset and race cases, mutation-driven adversarial tests | `tb_<module>_corner.v` written by a reviewer who had not written the RTL or the first testbench | `tb/unit/tb_*_corner.v` |
| L3 Mutation | Proof that the testbenches can fail | Fault injection into copies of the RTL (`scripts/mutate.sh`); every surviving mutant was analysed as equivalent | build reports (section 7 notes) |
| L4 System | Whole chip, real firmware, protocol-level scoreboards | `tb_pe_regs` (host view, ISA, timing), `tb_pe_uart`, `tb_pe_spi`, `tb_pe_i2c`, `tb_pe_usb`: Wishbone host BFM plus an independent protocol BFM on the pads; firmware assembled by `peasm.py` | `tb/system/tb_pe_*.v`, `tb/models/` |
| L5 Tool | The assembler that produces the L4 firmware | 68 unit tests, including hand-computed 16-bit images of every instruction form and of the four documentation programs | `tools/test_peasm.py` |
| L6 Randomised | Remove author bias from stimulus | `$random` with a recorded seed, `+seed=N` override; `regress.sh SEEDS="..."` runs each simulation per seed | all tbs |
| L7 Implementation | No latches, no generated clocks, no loops, constrained I/O, timing | Quartus map / fit / STA with `constraints/protocol_emulator.sdc` | `docs/reports/quartus/` |
| L8 Gate-level | The post-fit netlist behaves as the RTL | Zero-delay simulation of the Quartus netlist running `tb_pe_regs` | `docs/reports/quartus/gate_level_rev1.0_vsim.txt` (revision 1.0 only, see section 10.2) |

Rules applied to every testbench:

1. **A check fails on X.** `CHECK(cond, msg)` in `tb/models/tb_utils.vh` is `if ((cond) !== 1'b1) ...`. An unknown
   value from an uninitialised flop or a missing reset therefore fails (checklist X7).
2. **Independent expectation.** The expected value comes from a model written separately from the RTL (closed-form
   BRG model, bit-reversed software CRC, queue model for the buffer, BFM-side decode of the pads) or from a literal in
   the specification, never from a signal inside the DUT. Protocol testbenches judge the pads only; some also probe
   internal strobes to *count* events (for example `rx_parity_err`), never to define the expected value.
3. **Non-vacuity.** A testbench must be shown to fail on a deliberately wrong DUT or wrong stimulus. The BFMs have a
   self-test section (`tb_pe_spi` [0], `tb_pe_i2c` BFM self-check, 15 violations deliberately produced and counted), and the
   unit testbenches were run against mutants (section 7).
4. **Seeded.** Each randomised testbench prints its seed at the start and accepts `+seed=N`.
5. **Pass criterion.** `msim.sh` returns success only if the log contains `PASS`, and contains none of `FAIL`,
   `** Error`, `** Fatal`.

---

## 3. Environment

### 3.1 Tools

| Tool | Version | Use |
|---|---|---|
| ModelSim Intel FPGA Edition (ASE) | 2020.1 (`C:/intelFPGA_lite/20.1/modelsim_ase/win32aloem`) | All RTL simulation (`vlog`, `vsim -c`). `SIM=icarus` selects Icarus Verilog in `sim.sh`, if installed |
| Quartus Prime Lite | 20.1.1 Build 720 | Synthesis, fit, STA, netlist writer (`quartus_map`, `quartus_fit`, `quartus_sta`, `quartus_eda`) |
| Python | 3.14 (`python -I`) | `peasm.py` assembler and its unit tests |
| Bash (Git Bash) | - | Scripts below |

### 3.2 Scripts

| Script | Function |
|---|---|
| `scripts/msim.sh <run> <tb_top> <files...>` | Generic ModelSim runner. One work library per run in `build/msim/<run>/`, so runs execute in parallel. Copies `.hex/.mem/.txt/.csv` into the run directory (for `$readmemh`). Include path `tb/models`. Plusargs from `$PLUSARGS`. Exit 0 only on the pass criterion of section 2 |
| `scripts/sim.sh <testbench> [run]` | Compiles `src/rtl.f` + `tb/tb.f`, adds `firmware/*.hex`, calls `msim.sh` |
| `scripts/regress.sh` | Full regression. Options `JOBS=N` (parallel simulations), `SEEDS="1 2 3"` (each simulation once per seed with `+seed=N`), `PYTHON=`. Logs in `build/regress/`. Prints a PASS/FAIL table, exit status 1 on any failure |
| `tools/peasm.py` | Assembler: `.pasm` to `.hex` (with `.lst` listing) |
| `tools/test_peasm.py` | Assembler unit tests (`python -I`) |

What `regress.sh` runs: every `tb_*` file listed in `tb/tb.f` through `sim.sh` (29 runs: 5 system, 21 block, 3 baud rate
generator) and `test_peasm.py`. Every simulation compiles the whole design in one library, so a duplicate module name or a
broken port anywhere fails all runs.

### 3.3 Bus-functional models and helpers (`tb/models/`)

| File | Role | Checking built in |
|---|---|---|
| `tb_utils.vh` | `CHECK`, `TB_SUMMARY` macros | X-safe compare (`!== 1'b1`) |
| `wb_host_bfm.vh` | Wishbone B4 host (one-wait-state timing of the top), `wb_write` / `wb_read`, address constants (`PE_*`), instruction encoders (`pe_i_nop/set/wait/xf/jmp/ld/mov/irq/ctl/call/ret/halt`), program loader, `pe_wait_halt` (polls `SUP_STATUS`, sets `pe_timed_out`), `wb_check_mask` | Timeout flag, which system tbs turn into a `CHECK` failure |
| `uart_bfm.v` | UART peer: decodes TX frames, drives RX frames with injectable parity / stop / glitch / rate offset | Bit time, parity, stop and start validity on every received frame |
| `spi_slave_bfm.v` | SPI slave on all four modes, MSB/LSB first, 1-16 bits | Bus monitor: SCLK only inside the CS window, SCLK at CPOL idle when CS asserts, edge counts, period; 7 instances, one per chip select, shared tri-state MISO |
| `i2c_target_bfm.v` | EEPROM-like I2C target with stretching, protocol checker and rogue master | START / STOP / repeated-START legality, SDA setup and hold, standard and fast-mode limits, NACK/ACK, arbitration source |
| `usb_ls_bfm.v` | Low-speed USB device and host-packet checker | SYNC, PID, CRC, stuffing, cell count, bit time, EOP (SE0 width, J after EOP), bus release and contention |

### 3.4 Firmware vectors (`firmware/`)

Each `.pasm` is assembled to `.hex` (and `.lst`). The `.hex` files are loaded over Wishbone by the testbench; the
engine is never preloaded, except `pm_init.hex`, which tests the `PM_INIT` path of `prog_mem`.

| Vector | Used by | Program |
|---|---|---|
| `uart_tx` | `tb_pe_uart` | `SET DAT=1`; loop `XF TX=FIFO` |
| `uart_rx` | `tb_pe_uart` | `CTL AUTORX_ON`; spin |
| `uart_fd` | `tb_pe_uart` | auto-RX on plus TX loop (full duplex) |
| `uart_brk` | `tb_pe_uart` | break of 13 and 25 bit times, each followed by a byte |
| `uart_rx_xf` | `tb_pe_uart` | engine-driven `XF RX=FIFO P=1` loop with `JMP RXERR` |
| `uart_rx_xf0` | `tb_pe_uart` [20] | `XF RX P=0` (FMT0) profile check |
| `uart_rx_push` | `tb_pe_uart` [22] | engine RX push colliding with auto-RX words |
| `spi_master` | `tb_pe_spi` | CS window, `XF TX=FIFO RX=FIFO` loop while TX FIFO not empty (entry 0 CPOL 0, entry 16 CPOL 1) |
| `spi_crc` | `tb_pe_spi` [8d] | `XF TX=FIFO CRC`, `XF TX=CRC`, `XF RX=DROP CRC` with residue check |
| `i2c_master` | `tb_pe_i2c` | start, address from ADR, write / read / repeated start, ACK/NACK handling, stop |
| `usb_fw` | `tb_pe_usb` | token, data and handshake send routines; data and handshake receive routines |
| `pm_init` | `tb_prog_mem` | preload words 0, 1, 126, 127 |

---

## 4. Testbench inventory

"CHECK sites" is the number of textual `CHECK(` call sites in the source (a lower bound on distinct assertions: a call site
inside a loop or task executes many times). "Dynamic checks" is given only where the testbench itself reports a number.

### 4.1 System testbenches (L4)

| Testbench | DUT | What it checks | CHECK sites | Dynamic figures (default seed) |
|---|---|---|---|---|
| `tb_pe_regs` | `protocol_emulator_top` | Reset values of every register (SUP, IRQ, BRG, 17 CFG, 12 PAD + IN_SEL / CLK_SRC / CS_CFG / PAD_IN, BUF); RW of every writable register, RO ignore writes; 128-word program memory read-back, `0x180-0x1FF` and unmapped read 0 with no aliasing; buffer host push / pop, overflow IRQ, TX to RX move, flushes, split re-applied by double flush; IRQ W1C / enable / ID / PEND; hand-encoded programs (LD, MOV, JMP X--/Y--/X==Y/X!=Y, CALL/RET, HALT IRQ); single step; RUN=0; halt policy; illegal-opcode fault; WAIT CYCLES / TICKS / CELLS timing; SET onto pads (push-pull, open-drain, invert, CS arbiter, CLK_SRC); WAIT PIN; JMP DAT_IN; soft reset incl. X/Y preload while GEN=0 (spec-01); clearing `LINE.auto_rx` while hunting and mid-frame (section [11]) | 21 | Sections [1]-[11]; WAIT CYCLES n=10 -> 13 cycles, n=30 -> 33; WAIT TICKS (R=5) 20 -> 99, 40 -> 203; WAIT CELLS 2 (CELL 16) -> 161 |
| `tb_pe_uart` | `protocol_emulator_top` + `uart_bfm` | U1-U8, interrupts, halt policy, FMT0 != FMT1 (X8), `stop_bits`=3 clamp (spec-05), auto-RX vs engine-push collision (spec-04). 22 sections | 91 | 3 bit-time settings measured; 96 frames in [22] with 89 auto words, 7 RX_OVERRUN pulses, 7 same-cycle collisions |
| `tb_pe_spi` | `protocol_emulator_top` + 7 x `spi_slave_bfm` | S1-S6, transfers longer than the FIFOs, XF stall on empty TX FIFO, XF RX overflow (X10), programmable CRC profiles on TX and RX (X9). Sections [0]-[9] | 76 | 369 bursts, 2,280 words exchanged |
| `tb_pe_i2c` | `protocol_emulator_top` + `i2c_target_bfm` | I1-I8, three bit rates, bulk transfer, BFM self-check | 64 | 108 START, 37 repeated START, 104 STOP, 132 address ACK, 4 NACK, 290 bytes written, 275 read, 46 stretches, 5 rogue events; bulk 224 B written and read back |
| `tb_pe_usb` | `protocol_emulator_top` + `usb_ls_bfm` | B1-B10, directed packets plus 30 random transactions with error injection | 3 (plus the task `ck` and the BFM judge) | 86 host packets judged, 44 device packets received, 78 random packets |

### 4.2 Unit and corner testbenches (L1, L2)

| Testbench | DUT | What it checks | CHECK sites |
|---|---|---|---|
| `tb_clk_out_arbiter` | `clk_out_arbiter` | Exhaustive: 512 combinations of `clk_src` and six other inputs; unselected-input immunity | 4 |
| `tb_cs_arbiter` | `cs_arbiter` | Exhaustive: 1,024 combinations of `cs_cfg` x `x_sel` x `cs_assert` x `cs_drive`, for N_CS = 7 and 4 | 6 |
| `tb_crc_unit` | `crc_unit` | CRC-16/USB (check value B4C8, USB data example 94DD, residue B001), CRC-5/USB (19, 02, residue 06), CRC-8/SMBUS; hold / init priority; 400 random width / poly / init / xor / reflect configurations against a bit-reversed software model, per bit on `crc`, `crc_out`, `crc_ok`; output stays inside the W-bit mask after a width reduction | 32 |
| `tb_irq_aggregator` | `irq_aggregator` | All 16 sources, sticky, W1C, enable, `IRQ_ID` priority, `IRQ_PEND`, level, set-vs-W1C race (set wins), 6,000-cycle random run against a model, N_SRC=8 / BUS_W=32 instance | 47 |
| `tb_irq_aggregator_corner` | `irq_aggregator` | N_SRC=1; BUS_W=64; event in the cycle of an enable write; all 256 source pairs give the lower index; no X after reset | 18 |
| `tb_msg_buffer` | `msg_buffer` | Cycle-accurate queue-model scoreboard on 12 signals, about 30,000 random cycles across 15 splits with random flush / split change / soft reset; literal status values; wrap-around; overflow / overrun pulses; clamp 0 / 16 / 17 / 100 / 0xFFFF / 0x8000; capacity of every split; no TX/RX aliasing; async reset mid-run; BUF_AW=3 instance | 102 |
| `tb_msg_buffer_corner` | `msg_buffer` | Soft reset plus double flush applies the split; soft reset held several cycles; supervisor-style flush sequence; BUS_W=32; BUF_AW=1 and 2; no X after reset; back-to-back push/pop; split write in the cycle of a double flush | 49 |
| `tb_pin_mux` | `pin_mux` | Reset values; register masking; push-pull / open-drain / invert / drive 0 / drive 1 truth tables; Hi-Z for fsel 0 and 13-15; CS0-CS6 routing on 128 patterns; exhaustive single-pad sweep (16 fsel x od x inv x 256 line patterns); 150 random configurations; synchroniser latency exactly 2 edges; IN_SEL select / invert / out of range; 400 random input trials | 89 |
| `tb_pin_mux_corner` | `pin_mux` | BUS_W=32 masking; 300 random writes with no register disturbing another; address boundaries 0x0B / 0x0C / 0x0F / 0x10; reads and strobe-less writes do not write; N_PADS=1 / N_CS=1 | 27 |
| `tb_prog_mem` | `prog_mem` | `INIT_FILE` preload (words 0, 1, 126, 127 on both ports), unlisted words X, empty `INIT_FILE`, BUS_W=32 zero-extension, write after preload | 13 |
| `tb_proto_cfg_regs` | `proto_cfg_regs` | Reset values, RW of all 17 registers, 200 random write/read mixes against a model, offsets 0x12-0xFF read 0, CRC_VAL read-only, `auto_rx` on / off pulses and priority over a host write | 20 |
| `tb_proto_cfg_regs_corner` | `proto_cfg_regs` | Reset wins over `auto_rx` pulse; aliased offsets with bits 5-7 set; walking-1 / walking-0 isolation; BUS_W=16 and 32; reset over a concurrent write; 3,000-cycle random model run | 26 |
| `tb_rx_framer` | `rx_framer` | UART 8N1 at R=1-3; parity none / even / odd x 1-2 stops x LSB / MSB; nbits 1-16; eight cell / sample-point pairs, single and majority; +-2 % rate offset; parity / framing / combined errors and recovery; false start; majority rejecting a one-tick glitch; hunt timeout; auto-RX back-to-back at 1.0 / +1 % / -1 %; abort and soft reset; sync capture | 89 |
| `tb_rx_framer_corner` | `rx_framer` | CELL=1 / `samp_t`=0, `samp_t` beyond the cell, D+/D- skew of -2..+2 clocks at packet start, SE0 while hunting is never a packet start; BUS_W 8 / 12 / 32 | 83 |
| `tb_step_decoder` | `prog_mem` + `step_decoder` | Reset values; every instruction; MOV functions 0-4 and reserved as NOP; every JMP condition taken / not taken with X-- / Y-- wrap; sticky flags; SET fields; WAIT TICKS / CELLS / CYCLES with exact cycle counts and tick periods 1-5; WAIT PIN, TXNE, TXIDLE, IRQCLR, RXIDLE; XF tx-only, sync and async (all sources, profiles, stalls, queued frames, arbitration abort, timeout, error modes); host X/Y writes (spec-01); CRC feeding (spec-03); per-cycle X/Z monitor on all control outputs; parameter variants PM_AW=8, N_PADS=4, BUS_W=32 | 8 (task `chk_eq` / `chk_true` wrap `CHECK`) |
| `tb_system_supervisor` | `system_supervisor` | `rst_n_sync` async assert and exactly 2-edge release; reset values; `SUP_ID`; `START_PC` truncation; W1 pulses of exact width and count; X / Y access; all STATUS bits; halt policy edge detect; reset mid-run | 57 |
| `tb_system_supervisor_corner` | `system_supervisor` | Reset-synchroniser glitch; pulse latency; combined RUN / STEP / FLUSH / ABORT writes; halt policy for each of 16 mask bits both directions; parameter sets (BUS_W, PM_AW) = (16,7), (32,9), (16,4), (24,8) | 49 |
| `tb_tx_framer` | `tx_framer` + `crc_unit` | UART formats with literal patterns over 8 (R, CELL) combinations; bit time = R x CELL clocks; SPI clock windows for all four settings; queued zero-gap frames; NRZI + stuffing; differential AUX; CRC chain (data, data, CRC; residue B001); clock stretching; arbitration (loss cycle, slot dropped, `no_arb` cases); abort; SET; 160 random configurations compared cycle by cycle against a reference model | 74 |
| `tb_tx_framer_corner` | `tx_framer` + `crc_unit` | K1-K19: promotion paths, abort line legality (K17), NRZI arbitration (K18), abort before the first tick (K19), BUS_W 8 / 32; 12 further mutants killed | 67 |
| `tb_wb_bus_decoder` | `wb_bus_decoder` | Every block base and limit; full sweep of all 1,024 addresses against an address-map model; unmapped read 0; exactly one `sel` per mapped access; ack exactly two cycles after the request; back-to-back and held requests; 1,500 random accesses; `stb` without `cyc` | 34 |
| `tb_wb_bus_decoder_corner` | `wb_bus_decoder` | Address-width and BUS_W sweeps (ADR_W, BUS_W) in (10,16), (12,16), (16,32), (9,16), (11,24); no X leakage from non-selected slaves; address change in the ack cycle; reset in the access cycle; ack never wider than one cycle | 25 |

### 4.3 IP and tool testbenches

| Testbench | DUT | What it checks | CHECK sites / size | Dynamic figures |
|---|---|---|---|---|
| `tb_baud_rate_gen` (`sim.sh tb_baud_rate_gen`) | `baud_rate_gen` (BUS_W=16, X16_PIN=0) | Every output (`x16_tick`, `baud_tick`, `baud_clk`, `baud_clk_n`, `sclk`, `sample_en`, `shift_en`) every cycle against a closed-form model for BRGr in {0,1,2,3,5,7,12,31,100,0x4000,0x7FFF}, BRGH 0/1, 4 CPOL/CPHA, 8 out-enable combinations, 40 random configurations; bus semantics (write beats read, deferred BRGr, latched CPOL/CPHA/BRGH, EN=0 clears counters); 3,000-op random bus test; 12 injected faults all caught | 44 | 260,620 cycles compared |
| `tb_baud_rate_gen_x16` | `baud_rate_gen` (X16_PIN=1) | Debug pins measured with `$realtime`: R in {1,3,5,7,9,15}, 50 % duty, phase against `x16_tick`, complement pin, off when EN=0 | 19 | deterministic |
| `tb_baud_rate_gen_corner` | `baud_rate_gen` | Model-free SPI leading / trailing edge check for all CPOL/CPHA/BRGH at R=1,3,7; BUS_W 7 / 8 / 32 and X16_PIN=1 compared every cycle with BUS_W=16; R=65535 with BRGH=1; fastest EN=0 / BRGr / EN=1 reprogramming | 35 | 412,237 cycles, 796 edges checked for alignment |
| `test_peasm.py` | `peasm.py` | Every mnemonic and operand form against a hand-computed table of spec section 7; all directives; error cases with line numbers; CLI outputs (hex, listing, `.vh`); seeded random round trips (400 iterations per form); fuzz of 4,000 garbage programs; exact images of the UART, SPI, I2C and USB programs of PE-ASM-001 | 68 unit tests | 68 tests OK |

---

## 5. Checklist traceability matrix

Source: PE-PLAN-001 section 2. "Evidence" gives measured values from the regression logs of this report or the build
records. Section references `[n]` are the numbered sections the testbench prints.

### 5.1 UART

| ID | Capability | Testbench / section | Evidence |
|---|---|---|---|
| U1 | Idle-high line, start bit, 5-16 data bits LSB-first | `tb_pe_uart` [1] [2] [4] [19]; unit: `tb_tx_framer` T2, `tb_rx_framer` [A] [B] | 256 random 8N1 bytes on TX (scoreboard) and RX; 9-format sweep 5-16 bits, parity, 1-2 stops, MSB first, at R=3/CELL=16 and R=5/CELL=13; literal bit patterns in `tb_tx_framer` |
| U2 | Parity even/odd generate and check | `tb_pe_uart` [4] [5]; unit: `tb_tx_framer`, `tb_rx_framer` [B] [E] | TX 8E1 / 8O1 checked by the BFM; 2 injected RX parity errors give exactly 2 `rx_parity_err` pulses, words still delivered (PARITY_ERR IRQ) |
| U3 | 1 or 2 stop bits; framing error | `tb_pe_uart` [6]; `tb_rx_framer` [E] | Bad first / last / all stop bits (8N1 and 8N2): FRAME_ERR pulses equal injected counts (2 / 2 and 3 / 3 in the protocol-test round) |
| U4 | Baud = Fclk / (R x CELL), error < 2 % | `tb_pe_uart` [1] [14] [15]; `tb_tx_framer` T3; `tb_baud_rate_gen` | Measured on the pad: R=3/CELL=16 -> 480 ns, R=5/CELL=13 -> 650 ns, R=27/CELL=32 -> 8,640 ns (864 clk, 115,740 baud, +0.469 % from 115,200). Edge-to-edge time = R x CELL cycles in `tb_tx_framer` |
| U5 | Start detect, mid-bit sampling, 3-sample majority | `tb_pe_uart` [10] [11] [16] [19]; `tb_rx_framer` [C] [D] [F] [G] | Glitch rejection on the idle line and inside data bits; +-2 % rate offset RX; majority on: 0 wrong of 64 words; majority off: wrong words appear (16 / 11 / 13 for seeds 1 / 2 / 3 in the protocol-test round), showing the test discriminates; programmable `samp_t` |
| U6 | Full duplex | `tb_pe_uart` [3] [13] [22] | 256 random bytes in each direction at once; pad0 to pad1 loopback 8E1 through the chip |
| U7 | Break (>= 12 zero bits) | `tb_pe_uart` [8] | TX break of 13 and 25 cell times measured exactly (6,240 ns and 12,000 ns); RX break gives FRAME_ERR with a zero word and recovery |
| U8 | RX overrun reported | `tb_pe_uart` [7] [22]; `tb_msg_buffer` | 12 frames into the 8-word RX region -> 4 RX_OVERRUN pulses; [22] collisions -> 7 pulses for 7 collisions |

### 5.2 SPI master

| ID | Capability | Testbench / section | Evidence |
|---|---|---|---|
| S1 | SCLK only during transfers, idle = CPOL | `tb_pe_spi` [2] [3] [4]; `tb_tx_framer` T4 | BFM bus monitor: no SCLK outside the CS window, CPOL idle at CS assert / deassert, exact SCLK edge count, measured period and active time; 369 bursts, 0 violations after the BFM self-test [0] |
| S2 | CPHA 0/1 data and sample placement | `tb_pe_spi` [2] [3] [4] | All four modes on every CS, CELL 4 / 10 / 16, R=1, 3, 5, 7, against a real slave BFM |
| S3 | Full-duplex MOSI / MISO in lockstep | `tb_pe_spi` [2] [8] [8b] | MOSI words at the slave equal TX words; RX FIFO equals the slave response; loopback, write-only and read-only frames |
| S4 | MSB/LSB first, 1-16 bit words | `tb_pe_spi` [5] [7] [8] | 12-bit words in all modes, both orders, CELL 16 and 4; random 1-16 bit words; FMT1 (P=1) profile with a wrong FMT0 |
| S5 | Chip select 1 of 7, active low/high, from X | `tb_pe_spi` [6]; `tb_cs_arbiter` | CS0-CS6 by `CS_CFG.target` and by `use_x` (X loaded from ADR, a different target programmed), both polarities, the six other slaves see nothing. Exhaustive arbiter test (1,024 combinations) |
| S6 | Multi-byte burst under one CS | `tb_pe_spi` [2] [8b] [8c] | 8-word bursts with one CS session per burst, zero gap between queued frames; bursts longer than the FIFOs (X10) |

### 5.3 I2C master

| ID | Capability | Testbench / section | Evidence |
|---|---|---|---|
| I1 | Open-drain SDA/SCL with pull-ups | `tb_pe_i2c` (all groups); `tb_pin_mux` | Idle bus reads 11; a monitor shows the DUT never drives a line high; `pad_oe` = 0 and both pads read 1 after every transaction |
| I2 | START, STOP, repeated START | `tb_pe_i2c` (write, read, write-then-read) | BFM totals: 108 START, 37 repeated START, 104 STOP, 0 protocol violations beyond the 15 deliberate ones |
| I3 | SDA changes mid SCL-low, sampled mid SCL-high | `tb_pe_i2c` rate groups | Setup / hold at about 99 kHz and 368 / 379 kHz with 0 violations; BFM presents read bits and ACK only in a window 2-5 ticks after the SCL rise, and the master still reads every bit correctly. The checker is shown to fire on illegal waveforms and with `stretch_en` = 0 |
| I4 | ACK/NACK read; ACK/NACK driven on reads | `tb_pe_i2c` NACK group | Wrong address (write, read, write-then-read) and NACKed data byte -> ENG_IRQ0, STOP still generated, TX FIFO unconsumed; master ACKs every read byte except the last |
| I5 | Address byte from AdReg | `tb_pe_i2c` | Random 7-bit address in ADR every transaction (`XF TX=ADR`) |
| I6 | Clock stretching | `tb_pe_i2c` stretching group; `tb_tx_framer` T8 | Stretch after address and after each byte, write and read: SCL low equals the stretch time (15,004 ns for 15 us), SCL high after release within one tick of nominal, data intact. `tb_tx_framer`: R=1,2,3,5 x hold 0-40 cycles, exact fall cycle |
| I7 | Arbitration-loss detect | `tb_pe_i2c` arbitration group; `tb_tx_framer` T9, `tb_tx_framer_corner` K18 | Rogue master pulls SDA low during a 1 (address byte, data bytes, last bit): ARB_LOST (IRQ 12) and ENG_IRQ2, lines released, no partial byte, next transaction recovers; rogue on a 0 bit gives no loss; 5 rogue events in the default run |
| I8 | "Comm Done" demo to a random address | `tb_pe_i2c` demo group | Address chosen from the seed (0x4A in the default run); target memory reads back `Comm Done` |

### 5.4 Low-speed USB

| ID | Capability | Testbench / section | Evidence |
|---|---|---|---|
| B1 | 1.5 Mb/s +- 1.5 % at 100 MHz | `tb_pe_usb` [1] | R=11, CELL=6: 660.000 / 660.000 ns min / max over every host packet (66 clk, +1.01 %) |
| B2 | Differential drive, J/K, low-speed polarity | `tb_pe_usb`; `usb_ls_bfm` | BFM decodes J/K from D-/D+ on every host packet, D- pull-up and D+ pull-down in the testbench; `tb_tx_framer` T6 differential AUX |
| B3 | NRZI encode/decode | `tb_pe_usb` [2] [3]; `tb_tx_framer` T6; `tb_rx_framer_corner` | BFM checks SYNC (KJKJKJKK) and PID on each of the 86 host packets; NRZI arbitration compares the driven level (K18) |
| B4 | Bit stuffing after 6 ones, destuff, stuff error | `tb_pe_usb` [4] [6]; `tb_tx_framer` T6 | OUT with 0xFF payload (stuff = 6 on the BFM line for the 3-byte payload packet); stuff-error case from the device gives STUFF_ERR; `stuff_n` 1, 3, 6, 7 in the unit test |
| B5 | SYNC, PID | `tb_pe_usb` [2]-[5] | Token, data, handshake, zero-length and 0xFF payload packets, random mix |
| B6 | CRC5 / CRC16 generate and check | `tb_pe_usb` [2] [3] [6]; `tb_crc_unit` | SETUP token `2D 00 10` with CRC5 field 02; SETUP data `80 06 00 01 00 00 40 00` with CRC16 `DD 94`; corrupted device CRC -> CRC_ERR IRQ and `JMP CRCBAD`; unit: 400 random profiles vs software model, residues B001 / 06 |
| B7 | EOP: SE0 two bit times then J; SE0 detect | `tb_pe_usb`; `tb_rx_framer_corner` [R] | SE0 1,290.0 ns and J 660.0 ns, identical min and max over all host packets; SE0 on the bus is never taken as a packet start |
| B8 | Receive with resync at +-1.5 % | `tb_pe_usb` [5] | Device packets at -1.5 %, 0 and +1.5 % rate offset received with good CRC; random offsets (e.g. 150 ppm case) |
| B9 | Response timeout | `tb_pe_usb` [6] | RX_TMO = 80 ticks: arm to TIMEOUT latency 872-873 clk (880 nominal); 5 timeouts in the default run |
| B10 | Bus turnaround (release lines) | `tb_pe_usb` | BFM checks bus release after each host packet and contention monitor on device packets; handshake receive after release |

### 5.5 Cross-cutting

| ID | Capability | Testbench / tool | Evidence |
|---|---|---|---|
| X1 | Host loads programs and configures everything over Wishbone | `tb_pe_regs` [1]-[3] [7]; `tb_wb_bus_decoder`; every system tb | All registers read and written over the bus; 1,024-address sweep; every protocol test loads its `.hex` over Wishbone |
| X2 | Every instruction has a directed test, encoding and cycle count | `tb_step_decoder`; `tb_pe_regs` [4] [5] [8]; `test_peasm.py` | 1,976 value checks in `tb_step_decoder`, every opcode and JMP condition; exact cycle counts (section 4.1); assembler against a hand-computed 16-bit table; 68 / 68 tests |
| X3 | Interrupt per error, masked, priority ID; supervisor auto-halt | `tb_irq_aggregator` (+corner), `tb_system_supervisor` (+corner), `tb_pe_regs` [6], `tb_pe_uart` [18] | Priority for all 256 source pairs, W1C, enable, ID; halt policy for each of the 16 mask bits; FRAME_ERR in `SUP_HALT_MASK` halts the engine and a restart resumes RX |
| X4 | Single clock domain, no generated clocks | Quartus (L7) | `check_timing`: `no_clock` 0, loops 0; one clock `clk`; 3,228 clock pins on `clk` (revision 1.0 netlist); no derived clocks. `X16_PIN` = 0 (default) has no negedge flop. Exception: `X16_PIN` = 1 debug waveform (section 10) |
| X5 | No latches | Quartus (L7) | `check_timing` latches 0 in the final netlist. The first-run warnings (10240, 10776 x 3) were benign and are removed from the source (section 7, asic-005 / 006) |
| X6 | Randomised regression with recorded seed | `regress.sh` | 88 / 88 PASS for seeds 1, 2, 3; every tb prints its seed and accepts `+seed=N` |
| X7 | Checks fail on X | `tb_utils.vh` | `CHECK` is `!== 1'b1`; full regression unchanged after the fix (section 7, verif-01) |
| X8 | FMT0 != FMT1 distinguished at system level | `tb_pe_uart` [20] [21] | Wrong-profile mutants fail; formats differ in parity, stop and bit order; `FMT0.rx_pkt` set as junk |
| X9 | Programmable CRC profiles, both profiles, TX and RX residue | `tb_pe_spi` [8d], `spi_crc.hex` | 10 non-default CRC8 / CRC16 profiles over `"123456789"` (reflect 0/1, init != xorout), TX CRC seen by the slave equals the catalogue value, `CRC_VAL` equals the raw register; RX residue check with a corrupted bit |
| X10 | Transfers longer than the FIFOs; XF stall on empty TX FIFO; XF RX overflow | `tb_pe_spi` [8c] | Host tops up the TX FIFO and drains the RX FIFO while the engine runs (duplex and write only); stall mid-burst with CS asserted and SCLK idle; overflow gives RX_OVERRUN and extra words dropped |
| X11 | Host X/Y preload while GEN=0; auto-RX vs engine push collision | `tb_pe_regs` [10], `tb_step_decoder`, `tb_pe_uart` [22] | X/Y written while halted survive GEN=1; 7 collisions give 7 RX_OVERRUN pulses over 96 frames |

---

## 6. Timing evidence (waveforms)

The waveforms below reproduce checked relations. Numbers are the measured values listed in section 5.

### 6.1 UART 8N1 byte `0xA5` at R=3, CELL=16 (U1, U4)

One bit cell = R x CELL = 48 clk = 480 ns at 100 MHz. LSB first: D0..D7 = 1,0,1,0,0,1,0,1.

```wavedrom
{ "signal": [
  { "name": "pad0 (TX)", "wave": "10101001011" },
  { "name": "cell",      "wave": "===========", "data": ["idle","start","D0","D1","D2","D3","D4","D5","D6","D7","stop"] }
],
  "head": { "text": "bit time 480 ns (48 clk)" } }
```

<!-- pdf: skip -->
```
        idle  start  D0   D1   D2   D3   D4   D5   D6   D7   stop
pad0 ──────┐      ┌────┐    ┌────┐         ┌────┐    ┌──────────
(TX)       └──────┘    └────┘    └─────────┘    └────┘
           |<-480->|   one cell = 480 ns (48 clk)
```

### 6.2 USB low-speed EOP (B7)

After the last data bit (K), the host drives SE0 (D- = D+ = 0) for 1,290 ns (about 2 bit times of 660 ns), then J for
660 ns, then releases both lines (J is held by the pull-up / pull-down). Cell = 660 ns.

```wavedrom
{ "signal": [
  { "name": "D-", "wave": "0001z" },
  { "name": "D+", "wave": "1000z" },
  { "name": "state", "wave": "====z", "data": ["K","SE0","SE0","J"] }
],
  "head": { "text": "SE0 1290 ns, J 660 ns" } }
```

<!-- pdf: skip -->
```
          K     SE0    SE0     J     release
D-   ─────┐                   ┌─────
          └───────────────────┘          (J = D- high, D+ low)
D+   ┌────┐
     ─────┘ └───────────────────────
     |660|  |<---- 1290 ns --->|660|
```

### 6.3 I2C arbitration loss (I7)

The master releases SDA for a 1 bit (open-drain, drive level 1). A rogue master holds SDA low. At the sample point the
framer sees `dat_in` = 0 while the driven level is 1 and the frame is a T=1 data cell, so it raises ARB_LOST and
releases both lines. A frame issued with `XF` T=0 (ACK slot, read data) never arbitrates (`no_arb`, section 7, VR-B13).
Probe line from the log: `ARB_LOST pulse: DAT drive lvl=1 oe=1 dat_in=0 rogue_sda=1`.

```wavedrom
{ "signal": [
  { "name": "SCL",        "wave": "0.1..0.1.." },
  { "name": "DAT drive",  "wave": "1........." },
  { "name": "rogue_sda",  "wave": "01......0." },
  { "name": "SDA (bus)",  "wave": "10......1." },
  { "name": "ARB_LOST",   "wave": "0...10...." }
],
  "head": { "text": "illustrative: relation of signals at the sample point" } }
```

<!-- pdf: skip -->
```
SCL         ____┌──────┐______┌──────
DAT drive   ────────────────────────   (released = 1)
rogue_sda   ____┌──────────────┐
SDA (bus)   ‾‾‾‾┘              └‾‾‾
sample point             ^
ARB_LOST    __________________┌┐_____   -> lines released, slot dropped
```

---

## 7. Bug history

Phases: **A** block build and adversarial review (7 parallel block flows); **B** integration of the top level;
**C** protocol system tests with a fix loop; **D** final review (specification, ASIC / synthesis, verification).
"Test" names the testbench section that fails without the fix. All bugs found by the testbenches or reviewers were
fixed; none is open.

### 7.1 RTL bugs (functional)

| ID | Ph | Found by | Block | Symptom | Root cause | Fix | Guarded by |
|---|---|---|---|---|---|---|---|
| VR-B01 | A | corner tb K17 | `tx_framer` | Abort produced a spurious clock edge when `ck_base` = 0; abort forced CLK when `ck_en` = 0 and AUX when `diff_en` = 0, overwriting engine-owned lines | Abort restored fixed levels without regard to which lines the frame owned | Abort returns CLK to `ck_base` only when `ck_en`, touches AUX only when `diff_en` | `tb_tx_framer_corner` K17a, K17c |
| VR-B02 | A | corner tb K17 | `tx_framer` | Abort with `diff_en` drove DAT = 1 and AUX = 1 (illegal SE1) | Abort set both lines to the idle level | AUX = ~DAT on abort when `diff_en` | K17b |
| VR-B03 | A | corner tb K8d, K19 | `tx_framer` | Abort changed lines when no frame had started (idle, or before the first tick), clobbering an engine START condition | Abort acted unconditionally | Lines change only if a frame had started | K8d, K19 |
| VR-B04 | A | corner tb K18 | `tx_framer` | With NRZI and `arb_en`, a logical 1 on a low line gave a false ARB_LOST; a toggle to level 1 against a pulled-low line was missed | Arbitration compared the logical data bit instead of the level driven on DAT | Compare driven DAT level with `dat_in` | K18a, K18b |
| VR-B05 | A | corner tb | `crc_unit` | `crc` / `crc_out` exceeded the W-bit mask after `width_m1` was reduced without re-init | Output not masked, contradicting the header | `crc = crc_r & mask` | `tb_crc_unit` mask check |
| VR-B06 | A | corner tb | `rx_framer` | Receiver stalled forever when `samp_t` (or `samp_t`+1 with majority) lay beyond the cell | Decision phase never reached | Clamp decision phase to `cell_len_m1`; majority phases derived from it | `tb_rx_framer_corner` (125 failures on the original RTL) |
| VR-B07 | A | corner tb | `rx_framer` | Decision phase 0 (`samp_t` = 0 or CELL = 1): every word corrupted (0xF0 received as 0xF8) | Start cell checked against the cell after it: off by one cell | Sample `dat_q` for phase 0 | `tb_rx_framer_corner` |
| VR-B08 | A | corner tb [D] [Q] [R] | `rx_framer` | A packet was missed in about 20 % of cases with 1 ns D+/D- skew at 100 MHz | Transient SE0 during D+/D- skew blocked edge detection; next chance was a garbage packet | `se0_pend` | [D], [Q] (skews -2..+2 at R=1-3); [R] |
| VR-B09 | A | corner tb | `msg_buffer` | `BUF_SPLIT` ignored when written and applied by `SUP_CTRL` FLUSH_TX \| FLUSH_RX with GEN=0 | Double flush while `soft_rst` was high did not re-apply the split (spec 8.2 / 10) | Double flush loads the split even when `soft_rst` is high | `tb_msg_buffer_corner` (5 failures before the fix); the old `tb_msg_buffer` expectation was wrong and was corrected |
| VR-B10 | A | system-level run | `step_decoder` | Sync `XF` with a CRC source narrower than the profile hung the engine in the XF forever | RX side used profile `nbits` / order while TX sent `crc_width_m1` bits in `crc_reflect` order | `rx_follow_tx` | corner case (1); reproduced with real framers and CRC unit |
| VR-B11 | A | corner tb | `step_decoder` | Any sample decision between two packet-mode arms completed a 1-bit word that was dropped with FRAME_ERR | `rx_nbits_m1` / `rx_lsb_first` were combinational from the current instruction (0 when not an rx XF) while `rx_framer` shifts with the live values | Five holding flops loaded at `rx_arm`, cleared by reset and soft reset | corner case (3) |
| VR-B12 | A | corner tb | `step_decoder` | `WAIT CELLS` reloaded from the live `cell_len_m1`: a mid-wait change altered the total (20 instead of 8 ticks up, 6 instead of 12 down) | Contradicted the header 'latched at issue' | `cl_q` latched at issue | corner case (2) |
| VR-B13 | C | `tb_pe_i2c` | `tx_framer` / `step_decoder` / top | ARB_LOST on every read-type frame with `LINE.arb_en` = 1 (IRQ_STATUS 0x1009); I2C firmware could not work around it | An `XF` T=0 frame is transmitted as all ones, and the framer could not tell 'release DAT to the target' from 'drive 1' | New `no_arb` per-frame input (`tx_no_arb = is_xf & ~xf_t`), captured with the frame and its slot; T=1 frames still arbitrate. Spec 1.1 / 12.1 | `tb_pe_i2c` I7 (5 scenarios), `tb_tx_framer` four arbitration cases, `tb_step_decoder` |
| VR-B14 | B/C | integration review | `wb_bus_decoder` / top | A host write to `0x180-0x1FF` would alias onto program words 0-127 (decoder mapped 256 words, memory has 128) | Decoder window wider than `prog_mem` | `PM_AW` parameter in the decoder: addresses at or above `0x100 + 2**PM_AW` are unmapped (read 0, write ignored, acked) | `tb_pe_regs` [3] |
| VR-B15 | B/C | integration observation | `rx_framer` / top | Clearing `LINE.auto_rx` (host write or `CTL AUTORX_OFF`) did not disarm a hunting auto-arm; `rx_busy` stayed high | No cancel path | `l_auto` flag, `word_auto` pulse: a hunting auto-arm is cancelled silently, a frame in progress completes and is still pushed | `tb_pe_regs` [11a] [11b]; `tb_rx_framer` [I] |
| VR-B16 | D | spec-01 | `step_decoder` | Host `SUP_X` / `SUP_Y` writes had no effect while GEN = 0 | Soft reset held every cycle overrode the write | `srst_q`: soft reset clears X/Y in its first cycle only; a host write always wins | `tb_pe_regs` [10]; `tb_step_decoder` `test_reset_run` (both FAIL with the fix reverted) |
| VR-B17 | D | spec-03 | `step_decoder` | The `XF` frame T=0, R=0, C=1 did not feed the CRC | `tx_crc_en` omitted the case | `tx_crc_en = is_xf & xf_c & ~use_crc & (xf_t \| ~xf_r)` | `tb_step_decoder` (reverting fails) |
| VR-B18 | D | spec-04 | top / `msg_buffer` path | An auto-RX word completing in the cycle of an engine RX push was silently lost | No collision accounting | Registered `auto_collide_q`; `rx_overrun_all` feeds the engine flag and IRQ bit 7 | `tb_pe_uart` [22]: 7 collisions, 7 overrun pulses over 96 frames (FAIL without the fix) |
| VR-B19 | D | spec-05 | top | FMT1 `stop_bits` = 3 (reserved) on the auto-RX path was not treated as 2 | XF path clamped, auto-RX path did not | Clamp 3 to 2 in the top | `tb_pe_uart` [21] (FAIL without the clamp) |

### 7.2 RTL changes for timing and lint (no functional change)

| ID | Source | Change | Result |
|---|---|---|---|
| VR-T01 | asic-001 | `crc_unit`: mask and reversed polynomial from `16'hFFFF >> ~width_m1` (no adder); `crc_sel` a plain register, `crc_init` strobe delayed one `clk` (spec 7, item 7); CRC word registered once in the top. `tx_framer`: parity bit computed at the parity cell, separate `select_first`, `f_nm1` replaces +1/-1 arithmetic, arbitration-loss effects applied last | Fmax 65.84 to 77.97 MHz; worst setup slack -5.189 to -2.826 ns (section 9). Unit tbs `tb_tx_framer`, `tb_tx_framer_corner` unchanged and passing |
| VR-T02 | asic-005 | `ir = 0;` at the top of the `pin_mux` read `always @*` | Quartus warning 10240 gone |
| VR-T03 | asic-006 | `q`, `nl`, `ckact` initialised in `tx_framer` | Warning 10776 x 3 gone |
| VR-T04 | asic-007 | Sized constants in `msg_buffer`; `id = i[3:0]` in `irq_aggregator` | Warning 10230 x 5 gone |
| VR-T05 | asic-008 | `$readmemh` in `prog_mem` and the `BUS_W` check in `baud_rate_gen` in `synthesis translate_off/on`; simulation-only `N_PADS <= 12` guard in `pin_mux` | No initial blocks in the synthesised netlist. CHANGELOG line added to `baud_rate_gen` |

### 7.3 Testbench and infrastructure defects

| ID | Ph | Defect | Fix |
|---|---|---|---|
| VR-V01 | A | `tb_tx_framer_corner` (pre-existing) failed 33 checks: `got[]` held 128 strobes only; tick index of K1 / K9 off by one | Larger array, `goto_tick` helper |
| VR-V02 | A | `tb_rx_framer_corner`: [G] expected a third word from 3 leftover bits; [I] kept pulsing `arm` after done; [C] expected no garbage when start coincides with arm; skew player used index 0 instead of `i` | Four corrections |
| VR-V03 | A | `tb_msg_buffer` wrote the wrong behaviour into its model ('soft_rst + both flushes: split unchanged') and never combined `soft_rst` with a flush | Model corrected, stimulus extended |
| VR-V04 | A | `tb_step_decoder`: `chk_eq({a,b,c},0,..)` concatenated 32-bit integers into a 32-bit argument, so only the last counter was checked | Replaced by sums |
| VR-V05 | C | `tb_rx_framer` [I] still required the old 'stay armed with `auto_en` low' behaviour | Updated to the cancel / finish semantics of VR-B15 |
| VR-V06 | D | verif-01: `CHECK` used `if (!(cond))`, which skips X | `if ((cond) !== 1'b1)`; whole regression unchanged |
| VR-V07 | D | verif-04: SPI tests used bursts of at most the FIFO depth; no host refill, no mid-burst stall, no RX overflow | `tb_pe_spi` [8c]: long bursts with host top-up / drain, stall on an empty TX FIFO with CS asserted, RX overflow. (The hand-off text was cut after 'preload 8, then to'; the three tests above are those the finding calls for.) |
| VR-V08 | D | Wrong-profile and CRC-profile gaps (checklist X8, X9) | `tb_pe_uart` [20] [21], `uart_rx_xf0`; `tb_pe_spi` [8d], `spi_crc` |
| VR-V09 | C | `sim.sh` Icarus branch lacked `-I common/tb_lib` and `vvp` plusargs | Fixed (branch cannot be run here, Icarus is not installed) |

### 7.4 Specification clarifications (spec-08 to spec-17)

All folded into PE-ARCH-001 revision 1.2 (section 16 change log). Section 3.1: `N_PADS` <= 12. Section 4: program memory window `0x100-0x17F`.
Section 5: BRG enable gating and latching. Section 6: FMT notes and the auto-RX subsection. Section 7: C semantics and accepted
engine behaviours 1-9. Section 8.2: `SUP_CTRL` / `SUP_STATUS` semantics, X/Y writes while halted or GEN = 0. Section 8.3: set wins over W1C.
Section 9: `PAD_IN`, CLK output enable. Section 10: buffer corner cases. Section 12: port blocks (`no_arb`, `word_auto`, BUS_W parameter, extra buffer
outputs, abort parking). New section 15: integration and ASIC notes (asic-011: Wishbone inputs synchronous to `clk`; asic-012: reset tree,
DFT and don't-touch; asic-013: 17 removed registers are harmless). PE-ASM-001 and PE-PLAN-001 rows X7-X11 updated.

### 7.5 Findings referenced but not itemised

Review identifiers that appear in the hand-off data only as architectural notes, with no separate fix recorded: asic-002
(second timing path class, section 9), asic-003 (`prog_mem` RAM inference with an asynchronous read port), asic-004 (pad
outputs are combinational), asic-009, asic-010 (`X16_PIN` = 1 adds two negedge flops and a gated clock waveform), spec-02,
spec-06, spec-07, verif-02, verif-03, verif-05 and later. Their outcome is recorded in spec section 15 where it applies.

### 7.6 Statistics

| Category | Count |
|---|---|
| Functional RTL bugs, phase A (block review) | 12 (VR-B01 to B12) |
| Functional RTL bugs, phases B / C (integration, protocol tests) | 3 (B13 to B15) |
| Functional RTL bugs, phase D (final review) | 4 (B16 to B19) |
| Timing / lint RTL changes | 5 (T01 to T05) |
| Testbench / infrastructure defects | 9 (V01 to V09) |
| Specification clarifications | 10 (spec-08 to spec-17) |
| Open bugs | 0 |

Mutation evidence recorded during the build: tx_framer, buffer, pin mux, BRG and supervisor / wb mutants (5, 5, 12, 11, 9 and more) were caught; surviving mutants in `step_decoder`
were analysed as equivalent (for example `cnt_q <= 1` vs `==1` in WAIT TICKS, where `cnt` is never 0). The mutation runner is `scripts/mutate.sh`; the mutated copies are in `archive/build_snapshots_2026-12-10.zip`.

---

## 8. Regression results

Command (from the workspace root, run for this report on 2026-12-11):

```
JOBS=6 bash scripts/regress.sh
SEEDS="1 2 3" JOBS=6 bash scripts/regress.sh
```

### 8.1 Default seed (30 runs)

```
regress: 30 runs, JOBS=6, SEEDS=''

RUN                                          RESULT
-------------------------------------------- ------
sys:tb_pe_regs                               PASS
sys:tb_pe_uart                               PASS
sys:tb_pe_spi                                PASS
sys:tb_pe_i2c                                PASS
sys:tb_pe_usb                                PASS
sys:tb_clk_out_arbiter                       PASS
sys:tb_crc_unit                              PASS
sys:tb_cs_arbiter                            PASS
sys:tb_irq_aggregator                        PASS
sys:tb_irq_aggregator_corner                 PASS
sys:tb_msg_buffer                            PASS
sys:tb_msg_buffer_corner                     PASS
sys:tb_pin_mux                               PASS
sys:tb_pin_mux_corner                        PASS
sys:tb_prog_mem                              PASS
sys:tb_proto_cfg_regs                        PASS
sys:tb_proto_cfg_regs_corner                 PASS
sys:tb_rx_framer                             PASS
sys:tb_rx_framer_corner                      PASS
sys:tb_step_decoder                          PASS
sys:tb_system_supervisor                     PASS
sys:tb_system_supervisor_corner              PASS
sys:tb_tx_framer                             PASS
sys:tb_tx_framer_corner                      PASS
sys:tb_wb_bus_decoder                        PASS
sys:tb_wb_bus_decoder_corner                 PASS
ip:baud_rate_gen                             PASS
ip:tb_baud_rate_gen_x16                      PASS
ip:tb_baud_rate_gen_corner                   PASS
asm:test_peasm                               PASS

REGRESSION PASS: 30 / 30
```

### 8.2 Three seeds (88 runs)

`SEEDS="1 2 3"`: `regress: 88 runs, JOBS=6, SEEDS='1 2 3'`, result **`REGRESSION PASS: 88 / 88`**. The assembler
test has no seed and runs once. Per run:

| Run | default seed | seed 1 | seed 2 | seed 3 |
|---|---|---|---|---|
| `sys:tb_pe_regs` | PASS | PASS | PASS | PASS |
| `sys:tb_pe_uart` | PASS | PASS | PASS | PASS |
| `sys:tb_pe_spi` | PASS | PASS | PASS | PASS |
| `sys:tb_pe_i2c` | PASS | PASS | PASS | PASS |
| `sys:tb_pe_usb` | PASS | PASS | PASS | PASS |
| `sys:tb_clk_out_arbiter` | PASS | PASS | PASS | PASS |
| `sys:tb_crc_unit` | PASS | PASS | PASS | PASS |
| `sys:tb_cs_arbiter` | PASS | PASS | PASS | PASS |
| `sys:tb_irq_aggregator` | PASS | PASS | PASS | PASS |
| `sys:tb_irq_aggregator_corner` | PASS | PASS | PASS | PASS |
| `sys:tb_msg_buffer` | PASS | PASS | PASS | PASS |
| `sys:tb_msg_buffer_corner` | PASS | PASS | PASS | PASS |
| `sys:tb_pin_mux` | PASS | PASS | PASS | PASS |
| `sys:tb_pin_mux_corner` | PASS | PASS | PASS | PASS |
| `sys:tb_prog_mem` | PASS | PASS | PASS | PASS |
| `sys:tb_proto_cfg_regs` | PASS | PASS | PASS | PASS |
| `sys:tb_proto_cfg_regs_corner` | PASS | PASS | PASS | PASS |
| `sys:tb_rx_framer` | PASS | PASS | PASS | PASS |
| `sys:tb_rx_framer_corner` | PASS | PASS | PASS | PASS |
| `sys:tb_step_decoder` | PASS | PASS | PASS | PASS |
| `sys:tb_system_supervisor` | PASS | PASS | PASS | PASS |
| `sys:tb_system_supervisor_corner` | PASS | PASS | PASS | PASS |
| `sys:tb_tx_framer` | PASS | PASS | PASS | PASS |
| `sys:tb_tx_framer_corner` | PASS | PASS | PASS | PASS |
| `sys:tb_wb_bus_decoder` | PASS | PASS | PASS | PASS |
| `sys:tb_wb_bus_decoder_corner` | PASS | PASS | PASS | PASS |
| `ip:baud_rate_gen` | PASS | PASS | PASS | PASS |
| `ip:tb_baud_rate_gen_x16` | PASS | PASS | PASS | PASS |
| `ip:tb_baud_rate_gen_corner` | PASS | PASS | PASS | PASS |
| `asm:test_peasm` | PASS | n/a | n/a | n/a |

Stimulus actually varied by the seed (from the logs of this run):

| Testbench | seed 1 | seed 2 | seed 3 |
|---|---|---|---|
| `tb_pe_spi` words exchanged (369 bursts each) | 2,265 | 2,268 | 2,286 (default seed 1511506142: 2,280) |
| `tb_pe_usb` host packets / device packets / random packets | 88 / 46 / 82 | 84 / 42 / 74 | 78 / 39 / 65 (default seed: 86 / 44 / 78) |
| `tb_step_decoder` value checks executed | 1,984 | 1,977 | 1,979 (default: 1,976) |
| `tb_rx_framer` words / done pulses | 1,236 / 1,315 | 1,199 / 1,278 | 1,219 / 1,298 (default: 1,212 / 1,291) |
| `tb_pe_uart` [22] frames / auto words / overrun pulses / collisions | 96 / 89 / 7 / 7 | 96 / 89 / 7 / 7 | 96 / 89 / 7 / 7 |
| `tb_pe_i2c` BFM totals | identical in all seeds (the random part is the target address and data values) | | |

`tb_clk_out_arbiter`, `tb_cs_arbiter`, `tb_prog_mem` and `tb_baud_rate_gen_x16` are exhaustive or deterministic, so their seed
runs repeat the same stimulus. The two assembler runs of this report report `Ran 68 tests ... OK`.

---

## 9. Synthesis and static timing results

Flow: Quartus Prime 20.1.1 Lite, device Cyclone IV E `EP4CE22F17C6`, top `protocol_emulator_top` (15 files of
`rtl.f`, parameters at defaults, `X16_PIN` = 0), project created by `scripts/synth.sh`, saved reports in `docs/reports/quartus/`, constraints
`constraints/protocol_emulator.sdc`.

### 9.1 Constraints

| Constraint | Value |
|---|---|
| Clock | `create_clock -period 10.000 clk` (100 MHz), `derive_clock_uncertainty` |
| False paths | from `rst_n` and `pad_in[*]` (both synchronised inside) |
| Input delay (Wishbone inputs) | 2.0 ns max, 0.0 ns min (assumed budget) |
| Output delay (`wb_dat_o`, `wb_ack_o`, `irq`, `pad_out`, `pad_oe`) | 2.0 ns max, 0.0 ns min (assumed budget) |

### 9.2 Resources (revision 1.2 RTL, final fit)

| Resource | Used | Available |
|---|---|---|
| Logic elements | 6,129 (synthesis estimate 7,343) | 22,320 (27 %) |
| Combinational functions | 4,886 | 22,320 (22 %) |
| Dedicated logic registers | 3,249 | 23,018 (14 %) |
| Memory bits / M9K | 2,048 / 1 | 608,256 (< 1 %) |
| Pins | 85 (1 clk, 1 rst, 3 + 10 + 16 + 16 + 1 + 1 Wishbone / irq, 12 x 3 pad) | 154 (55 %) |
| PLLs / multipliers | 0 / 0 | 4 / 132 |

Logic cells per module (fitter): `prog_mem` 2,675 (2,096 registers + 1 M9K); `msg_buffer` 668; `rx_framer` 415;
`pin_mux` 399; `tx_framer` 385; `proto_cfg_regs` 389; `wb_bus_decoder` 354; `step_decoder` 493; `crc_unit` 226;
`system_supervisor` 79; `baud_rate_gen` 69; `irq_aggregator` 68; `cs_arbiter` 11; `clk_out_arbiter` 3.

### 9.3 Timing, single clock `clk` 10 ns

| Metric | Rev 1.0 RTL | Rev 1.2 RTL |
|---|---|---|
| Restricted Fmax (slow 85 C) | 65.84 MHz | 77.97 MHz |
| Setup slack / TNS, slow 85 C | -5.189 ns / -1,037.879 | -2.826 ns / -246.698 |
| Setup slack / TNS, slow 0 C | -3.626 ns / -482.683 | -1.733 ns / -71.743 |
| Setup slack, fast 0 C | +1.444 ns | +1.645 ns |
| Hold slack (slow 85 / slow 0 / fast 0) | +0.343 / +0.298 / +0.179 | +0.343 / +0.298 / +0.179 |
| Recovery slack (slow 85 / slow 0 / fast 0) | +7.216 / +7.523 / +8.354 | +7.020 / +7.359 / +8.222 |
| Removal slack (slow 85 / slow 0 / fast 0) | +1.898 / +1.694 / +1.104 | +2.067 / +1.847 / +1.209 |
| Minimum pulse width (slow 85 / slow 0 / fast 0) | +4.571 / +4.594 / +4.375 | +4.570 / +4.591 / see `pe.sta.summary` |

Remaining unmet setup paths at 100 MHz (spec section 15): (a) paths to the pads (`x_q` through the CS arbiter / pin mux to
`pad_out` / `pad_oe`, about 5 ns of logic plus about 4.2 ns FPGA I/O buffer, inside the assumed 2 ns output budget);
(b) the engine's combinational fetch / decode loop (program memory read 2.5 ns, decode, live Rx / Tx frame fields into the
framers; register-to-register slack about -1.7 to -2.4 ns). Both are RTL depth, not library effects. Registering the pad
outputs and the engine-to-framer command bus is the planned next step (cost: one clock of latency).

### 9.4 Check results

| Check | Result |
|---|---|
| `quartus_map` / `quartus_fit` / `quartus_sta` | 0 errors; 20 / 4 / 5 warnings in the final run (first run: 29 map warnings) |
| `check_timing` | `no_clock` 0, loops 0, latches 0, partial I/O delay 0, `no_input_delay` 13 (`rst_n` and `pad_in[11:0]`, intentionally false-pathed), `no_output_delay` 0 |
| Unconstrained paths | 0 |
| Inferred latches | 0 in the netlist. The first run reported 10240 (`pin_mux` `ir`) and 10776 x 3 (`tx_framer` task variables): benign, source fixed (VR-T02, T03) |
| Combinational loops | 0 |
| Remaining map warnings | 13046 x 2, 13048, 13047 x 15 (BRG internal tri-state bus converted to logic), 276020 (`prog_mem` RAM inferred with pass-through logic), 18236 (informational) |
| Fitter | 169085 (no pin locations for 85 pins: expected, no assignments given), 292013 (LogicLock licence, informational) |
| Registers removed | 17 (Tx framer `kind` encoding, unused top bit of buffer split registers): harmless (asic-013) |
| Clocking | `clk` drives all flops; `rst_n_sync` is used only as an asynchronous clear (promoted to a global net); no derived or generated clocks; no negedge flop at `X16_PIN` = 0 |

### 9.5 Gate-level check (revision 1.0 netlist)

The post-fit Verilog netlist (zero delay, SDF annotation removed) was simulated running `tb_pe_regs`: PASS, all sections.
The other system testbenches could not be run on the netlist because they reference DUT internals hierarchically
(for example `dut.rx_word_valid` in `tb_pe_uart`). The check was not repeated for revision 1.2 (section 10.2).

---

## 10. Coverage gaps, inconsistencies and future work

### 10.1 Coverage gaps

| # | Gap | Impact | Proposed closure (stage) |
|---|---|---|---|
| G1 | No formal proof of any property. Candidates: FIFO never over/underflows, `rst_n_sync` release, one-hot `sel` in the decoder, arbiters never drive two sources, framer `idle` / `done` / `ready` handshake, engine never executes an unmapped opcode | Corner cases rely on directed tests and mutation | SymbiYosys with Yosys on the Verilog-2001 RTL; PE-GAP-001 V7 (Roadmap Stage 7) |
| G2 | No functional coverage model: no covergroups or coverage database, coverage is argued by directed sections and statement counts | No measured code or functional coverage numbers | Enable ModelSim coverage (`vsim -coverage`) in a licensed edition, or Verilator coverage; add cross-coverage of FMT x TIM x LINE (Roadmap Stage 6) |
| G3 | System tests exercise the top only at default parameters (`BUS_W` 16, `PM_AW` 7, `BUF_AW` 4, `N_PADS` 12, `N_CS` 7). Parameter variants are covered at unit level (`BUS_W` 8 / 12 / 24 / 32 / 64, address widths, `BUF_AW` 1-3) | A parameter-dependent top-level wiring error would not be seen | Add a top-level parameter sweep run (e.g. `BUF_AW`=3, `PM_AW`=6) |
| G4 | `X16_PIN` = 1 verified only on the BRG alone (`tb_baud_rate_gen_x16`, corner tb differential instance); never synthesised or simulated through the top | The one allowed exception to the single-clock rule is unchecked at chip level | Add a regress run with `-GX16_PIN=1` on `tb_pe_regs`, and a Quartus run with the option |
| G5 | Slave modes (SPI slave, I2C target, USB device) are not in the regression (PE-ARCH-001 section 14, item 3) | Only master / host personalities are proven | Write firmware using `WAIT PIN` + `XF` and BFM masters (cocotb stage) |
| G6 | Non-default clock frequencies for USB (96 / 72 / 48 MHz, spec section 14 item 4) are not simulated | Exact-rate claim unproven | Parameterise `tb_pe_usb` clock period |
| G7 | `WAIT TICKS` / `WAIT CELLS` are measured exactly only in `tb_step_decoder`; at chip level `tb_pe_regs` checks absolute windows because the BRG tick phase is free running | Chip-level cycle accuracy of long waits relies on the unit test | Acceptable; note in sign-off |
| G8 | Timing after fit is verified only at zero delay (no SDF back-annotation) | No gate-level timing violations or glitch checks | Back-annotated gate simulation once the ASIC library is chosen |
| G9 | Only the Wishbone single-beat classic protocol is exercised; the host is assumed synchronous to `clk` | No metastability or clock-ratio testing of the host port (spec section 15, item 1) | Add a synchroniser or asynchronous bridge at integration |
| G10 | Several unit tbs have no watchdog (they are straight-line); `regress.sh` has no wall-clock timeout | A DUT hang in a future change stalls the regression instead of failing it | Add `timeout` to the `bash -c` call in `regress.sh` |
| G11 | Pass criterion of `msim.sh` is text-based (`PASS`, absence of `FAIL`) | A testbench that never prints its summary fails, but a message containing `FAIL` in a log line from a BFM would also fail | Acceptable; keep BFM messages free of the word `FAIL` (they print `VIOLATION`) |
| G12 | No power, area (ASIC) or hardware results | | Stages after RTL: see 10.3 |

### 10.2 Inconsistencies found between RTL, tests and documents (RTL not changed)

| # | Observation | Where | Suggested resolution |
|---|---|---|---|
| C1 | **Stale gate-level evidence.** The gate-level `tb_pe_regs` PASS (`docs/reports/quartus/gate_level_rev1.0_vsim.txt`, 2026-12-10 20:08) is on the revision 1.0 netlist; revision 1.2 changed `crc_unit`, `tx_framer`, `step_decoder` and the top | `docs/reports/quartus/gate_level_rev1.0_vsim.txt` | Re-run `quartus_eda` and the gate-level simulation for revision 1.2 before sign-off |
| C2 | **Program memory implementation.** PE-ARCH-001 section 14, item 1 says the memory is flop-based (2,048 flops). Quartus implemented `prog_mem` as 2,096 registers **and** one M9K RAM (2,048 bits, with pass-through logic, warning 276020; the asynchronous second read port could not be inferred) | `02_architecture_spec.md` section 14.1 vs `pe.fit.rpt` | State in section 14 or 15 that the FPGA build duplicates the array (flops for the engine read, RAM for the host port) and that the ASIC cost is the flop array |
| C3 | **Checklist revision.** PE-PLAN-001 rows X7-X11 were added after the document was issued as 1.0 (2026-12-10) and the revision header was not updated. PE-GAP-001 still lists V1-V7 as open | `01_completion_plan_and_checklist.md`, `00_gap_analysis.md` | Bump PE-PLAN-001 to 1.1 with a change entry; add a 'closed by' column to PE-GAP-001 referencing this report |
| C4 | **Section 13 of the spec is outdated.** It names only five system testbenches and the unit tbs generically; there are 26 testbenches, five BFMs, the regression script and the corner / mutation layers described here | `02_architecture_spec.md` section 13 | Replace section 13 with a reference to PE-VR-001 |
| C5 | **Stray file** `ip/baud_rate_gen/tb.f`. Closed 2026-12-15: moved to `archive/old_layout/` | - | None |
| C6 | **IP version.** The verified RTL is `baud_rate_gen` V3, which was never released (only v1.0.0 was, now in `archive/baud_rate_gen_v1.0.0/`) | `src/baud_rate_gen.v` | With the flat layout (2026-12-15) a release is a git tag: tag V3 once the repository has a first commit |
| C7 | **Design rule vs option.** Spec design rule 4 and checklist X4 say no internally generated clocks; `X16_PIN` = 1 adds two negedge flops and a gated waveform (documented exception in rule 1, asic-010) | `baud_rate_gen.v`, spec section 1 | Keep `X16_PIN` = 0 for tape-out; see G4 |
| C8 | **Width limits vs 'every module parametric on BUS_W'.** `tx_framer` frames only `data[15:0]` (wider is truncated, narrower zero-extended); `rx_framer` does not support BUS_W = 1; `msg_buffer` `BUF_STATUS` count fields are 5 bits (BUF_AW > 4 truncates); `pin_mux` N_PADS <= 12 and N_CS <= 7 (fixed register map) | block headers | Documented in headers and spec 3.1; the system minimum BUS_W is 16 so no defect, but the sentence in spec section 1 rule 2 should say so |
| C9 | **Hierarchical references in system tbs.** `tb_pe_uart` and others probe `dut.<signal>`; they cannot run on a post-fit netlist | `tb_pe_uart.v` line 93 | Provide a probe-free build option of each protocol tb for gate-level use |
| C10 | **Host RUN race (by design).** A `RUN` write issued while `eng_running` is still 1 (1-3 cycles after a policy halt request) is dropped without a flag (`run_start` needs `~eng_running`) | `system_supervisor.v` | Software must poll `SUP_STATUS.halted` before restarting. Add to the programming guide |
| C11 | **Firmware contract.** `rx_framer` drops a packet-mode word completing while not armed and raises `frame_err`; programs must re-arm within one bit cell. A UART async `XF` RX stalls forever while auto-RX is on | spec section 7 accepted behaviours | Documented; keep in the programming guide |
| C12 | **BRG ports left open.** `baud_tick`, `sample_en`, `shift_en` are unconnected by design; Quartus removes 15 registers with lost fan-out | top, asic-013 | No action; the BRG IP is shared with other uses |

### 10.3 Future work mapped to the roadmap

Stage numbers are those the workspace documents cite (PE-GAP-001, PE-ARCH-001). The FPGA and Tiny Tapeout activities have
no stage number in the workspace documents; they are placed after Stage 11 and must be confirmed against the project roadmap.

| Activity | Closes | Roadmap stage | Entry condition | Exit criterion |
|---|---|---|---|---|
| Formal properties with SymbiYosys (FIFO safety, reset synchroniser, decoder one-hot, arbiter exclusion, framer handshakes; bounded model check, then k-induction where possible) | G1, PE-GAP-001 V7 | Stage 7 | Install SymbiYosys / Yosys; RTL is Verilog-2001 and lint clean | All listed properties proven or bounded to a stated depth; counterexamples added to the regression |
| cocotb environment: Python reference models and scoreboards for the four protocols, constrained-random programs through `peasm.py`, coverage with `cocotb-coverage` | G2, G5, G6 | Stages 1 and 6 | ModelSim or Verilator with the cocotb VPI/DPI bridge | Same checklist rows passing in both environments, functional coverage report with targets per row |
| Pad-output and command-bus registering to meet 100 MHz | Section 9.3 | Stage 5 (ASIC-friendly RTL) | Decision to accept one clock of pad latency | Setup slack >= 0 at slow 85 C on `EP4CE22`; `regress.sh` unchanged except cycle counts in `tb_pe_regs`, `tb_pe_spi`, `tb_pe_i2c` scoreboards |
| Program memory as SRAM macro | C2 | Stage 10 | Library or macro chosen | Memory read latency documented; `tb_prog_mem` and `tb_step_decoder` re-run with the macro model |
| Gate-level regression of the final netlist (zero delay, then SDF) | C1, C9, G8 | After Stage 5 | Probe-free tbs, final netlist | `tb_pe_regs`, `tb_pe_uart`, `tb_pe_spi`, `tb_pe_i2c`, `tb_pe_usb` PASS on the netlist |
| Terasic DE0-Nano FPGA bring-up (the board carries a Cyclone IV E EP4CE22F17C6, the device used for the check build) | G12 | After Stage 11 (to be confirmed) | Pin assignments for the 85 chip pins (check board GPIO count first), host front-end (Wishbone master in a soft CPU, or the existing RV32I core), `PM_INIT` firmware image from `peasm.py` | Loopback tests on real pins: UART to a USB-serial adapter, SPI to a flash or sensor, I2C to an EEPROM, low-speed USB to a hub or analyser; regression firmware reused unchanged |
| Tiny Tapeout flow (Yosys / OpenLane, restricted I/O: serial host bridge in front of the Wishbone port, pad count reduced) | G8, G12 | After Stage 11 (to be confirmed) | Area fit of about 6,100 LEs worth of logic plus a 2,048-bit program memory on the chosen number of tiles; I/O mapping decided | Synthesis and gate-level simulation in the flow, timing at the flow clock, DRC / LVS clean |
| Tag `baud_rate_gen` v3.0.0 | C6 | Stage 11 housekeeping | User approval (CLAUDE.md rule on versions) | Tag exists; regression 30 / 30 and 88 / 88 re-run |

---

## 11. Sign-off statement

For PE-ARCH-001 revision 1.2 and the RTL files listed in `rtl.f`:

1. All 30 default-seed regression runs and all 88 three-seed runs pass (section 8).
2. Every row of the four protocol checklists and the cross-cutting rows X1-X11 is backed by at least one passing test
   (section 5). Three rows rest partly on build-time evidence that was not re-run for this report: the mutation results of
   section 7, the gate-level run (C1), and the FPGA synthesis counts of section 9, which were read from the existing report files.
3. No functional bug is open. Remaining deviations are the 100 MHz timing shortfall on the FPGA check build (section 9.3) and the items of section 10.
4. The design is **not** signed off for tape-out: formal proofs, a revision 1.2 gate-level run, timing closure at the target
   library and a released `baud_rate_gen` are outstanding (section 10).

---

## 12. Addendum for the chip (rev 1.1, 2026-12-16)

Sections 1 to 11 describe the emulator core at specification rev 1.2 and stay as issued. This section covers what was added for
tape-out: `baud_rate_gen` v4 (no internal tri-state bus), `spi_wb_bridge`, the chip top, and six protocol programs.

### 12.1 Results

| Check | Result |
|---|---|
| ModelSim regression (`regress.sh`, default seed) | 31 / 31; with `SEEDS="1 2 3"` 91 / 91 |
| SPI bridge unit test | PASS with the default seed and seeds 1, 2, 3 and 11, about 1.28 million checks each |
| Fault injection on the bridge | 7 of 8 caught; the eighth does not change behaviour |
| Yosys `check -assert` | 0 problems, 0 latches, 0 tri-state cells |
| cocotb at the chip pins, RTL, 60 MHz | 33 / 33: `test_core` 5, `test_protocols` 14, `test_debug` 9, `test_signalling` 5 |
| cocotb on the netlist after layout | 33 / 33 on the final netlist, zero delay |
| Layout: timing, DRC, LVS, antenna | Setup +0.40 ns (slow) and hold +0.022 ns (fast) are the worst slacks at 60 MHz; 0 DRC, 0 LVS, 0 antenna errors. 28,322 cells, 38 % utilisation, about 16 mW estimated. Warnings: 76 slew and 55 load limits exceeded |
| Tiny Tapeout precheck | All 10 checks pass, on the GDS whose netlist passed the 33 tests. Reports: `docs/reports/asic/` |

### 12.2 Measured at the pins

| Protocol | Measured |
|---|---|
| SPI | 5.000 MHz, all 4 modes |
| I2C | 395.5 kHz, low at least 1500 ns, high at least 1000 ns |
| USB low speed | Bit 666.7 ns, end-of-packet SE0 1366.7 ns |
| JTAG, SWD | 3.75 MHz |
| WS2812 | High 417 ns (0) and 833 ns (1), latch about 319 us |
| 1-Wire | Reset 557 us, read sample at 10.9 us |
| DMX512 | Break 100 us, mark after break 16.2 us |
| PS/2 | 10 to 16.7 kHz |

### 12.3 Bugs found in this phase

| ID | Found by | Symptom | Cause | Fix | Guarded by |
|---|---|---|---|---|---|
| VR-B20 | Review of the bridge draft | MISO changed right after the host's 16th rising edge | Read data was loaded on the sampling edge | Load on the falling edge | `tb_spi_wb_bridge` |
| VR-B21 | Gate-level run: all 5 SPI tests failed, the same tests passed on RTL | Short low pulse on CS when its driver turned on | `tx_framer` reset the CS line to level 1 (selected) with the driver off | Reset level 0 (spec rev 2.1) | `tb_tx_framer` reset checks; gate-level SPI tests |

VR-B21 cannot show in RTL simulation, because the level and the output enable change at the same instant there. A first fix in the
firmware was dropped: `tb_pe_spi` failed because it released CS for one clock between bursts.

### 12.4 Closed, changed and open points

| Item | State |
|---|---|
| G5 targets (SPI, I2C, USB device) | Open |
| G8, G12 back-annotated timing, ASIC area | Area and static timing now exist. The gate-level run has no delays |
| G9 host port synchronous to `clk` | Closed: the bridge synchronises SCK, CS and MOSI; clock ratios are swept in its test |
| G1 formal, G2 coverage, G10 wall-clock timeout | Open |
| First I2C clock after a stretch | 2450 ns, about 408 kHz. High time (950 ns) and low time are legal. The test leaves this one period out of the rate check |
| USB end of packet | 2 clocks longer than two bit times, inside the 1250 to 1500 ns window |
| `tb_spi_wb_bridge.v` | Holds two modules, against the one-module-per-file rule |
| Simulators | The chip tests run in WSL (Icarus, cocotb), not in `regress.sh`. Since 2026-12-17 all 30 testbenches also pass with Icarus. `tb_system_supervisor` and `tb_proto_cfg_regs_corner` first failed there: they held `rst_n` low from time 0, which gives no falling edge in Icarus, and checked the reset before the first clock. They now drive a real edge; no check was changed |

---

## 13. Addendum: 10BASE-T Ethernet firmware (rev 1.3, 2026-12-18)

The tape-out plan (PE-PLAN-002, section 8) and the v1 write-up list 10 Mb/s Ethernet as out of reach: a Manchester half-bit is 50 ns, only
3 clocks at 60 MHz. This section records a test of that statement. No RTL was changed.

### 13.1 How it fits the engine

| Item | Setting |
|---|---|
| Bit timing | R = 1 (one tick per clock), CELL = 3: one cell is one half-bit of 50 ns, one bit is 100 ns. Exact at 60 MHz |
| Manchester code | The host codes each byte into one 16-bit word: bit i becomes cells (~b, b), sent LSB first. The same method as `ws2812.pasm`: the ISA has no shift or logic instructions |
| Frame check sequence | CRC-32, computed by the host. The CRC unit is at most 16 bits wide |
| Line pair | TD+ = DAT, TD- = AUX with `LINE.diff_en` (AUX = ~DAT). Idle is both low |
| Preamble | 7 words from `ADR` (0x6666, the code of 0x55); the host pushes only the SFD and the frame |
| Receive | Packet receiver, no NRZI, resync on every edge, so the half-bit grid follows the sender. The end of the frame (TP_IDL high, then both lines low) is the SE0 condition, which gives EOP. Words of 8 samples: with 16, the part of the last word that EOP discards could hold FCS bits; with 8 it holds only TP_IDL samples for any TP_IDL of 250 ns or more |
| Program | `firmware/ethernet_10bt.pasm`, 50 words. Half duplex: link pulses every 15.99 ms, transmit from the TX FIFO, receive into the RX FIFO with 0x0000 as end marker (never a valid sample word) |

### 13.2 Test

`tb/system/tb_pe_eth.v` with the link-partner model `tb/models/eth10_bfm.v`. The model checks every edge on the DUT's TD pair
against the 50 ns grid, so a gap of one clock anywhere in a frame fails. It also checks that the pair is differential, the
preamble and SFD, whole bytes, the FCS, TP_IDL and the inter-frame gap. Towards the DUT it sends Manchester frames with a set
clock offset and random edge jitter. The test bench clock is 16.666 ns, which is 40 ppm fast.

| ID | Check | Result (default seed) |
|---|---|---|
| E1 | Link pulses | Width 100.0 ns; spacing 15.9856 ms, the firmware count of 959 175 clocks (802.3: 8 to 24 ms) |
| E2 | Transmit | 64, 448, 313, 462 and 1518 bytes, and two frames queued back to back (gap 10.1 us, at least 9.6 us). Every edge within 0.004 ns of the grid, TP_IDL 333.3 ns, FCS correct |
| E3 | Receive | 8 frames of 64 to 1518 bytes at 0, +100 and -100 ppm, 4 ns edge jitter, TP_IDL 250 to 350 ns. Host decode and FCS check return the exact bytes |
| E4 | Link pulse from the partner | Nothing stored; the hunt timeout returns the engine to idle |
| E5 | Half duplex | Receive, then transmit at once; no TX_OVERFLOW, RX_OVERRUN or fault |

Seeds 1 and 2 also pass. Negative check: with the preamble word changed by one bit (`ADR` = 0x6667) the model reports the error
at once.

One problem was found in the test, not in the design. At first the model sent its frame while the DUT was still in its own
inter-frame gap, when the firmware does not listen, and the frame was lost. An 802.3 station defers for 9.6 us after the
carrier ends; the model now does the same.

### 13.3 What this does not show

| Limit | Detail |
|---|---|
| **Host port bandwidth** | This is the main limit. Transmit needs one FIFO word every 48 clocks (800 ns) for the whole frame; receive delivers one word every 24 clocks. The chip's SPI host port moves at most one 16-bit word per 160 clocks (SCK at most clk / 10). With the TX region at 15 words and filled before the start, the transmit FIFO runs dry after about 21 bytes behind the SFD; the shortest Ethernet frame is 64. Receive overruns after about 9 bytes. **On the Tiny Tapeout chip, Ethernet does not work through the SPI port.** It needs a host on the Wishbone bus at clock speed, such as the FPGA build or a later revision with a faster host port |
| Line interface | The pads are logic levels. 10BASE-T needs a line driver and a transformer for TD, and a receiver with squelch for RD |
| Clock | 802.3 allows 100 ppm. The receive side was tested at plus and minus 100 ppm. The transmit rate is the board clock's |
| Protocol | Half duplex only: no collision detection, no link-integrity state machine, no auto-negotiation. The firmware does not listen during its own 9.6 us inter-frame gap or during the 9 clocks of a link pulse |

---

## 14. Formal verification (rev 1.3, 2026-12-18)

Section 10 lists formal proofs (G1) as open. This section gives the plan and what was done.

### 14.1 Plan

**Goal.** Prove each block's contract from PE-ARCH-001 for every input sequence. Simulation tries chosen cases; a proof covers
all of them.

**Method.**

1. One harness per block, plus one for the whole `protocol_emulator_top`. The properties use the block's ports only; the RTL is not
   changed, and nothing is added to it. Yosys accepts neither `bind` nor hierarchical references, so internal signals cannot be
   named.
2. Where a rule involves state, the harness holds a reference model, written from the spec rather than copied from the RTL. For
   example, the buffer model is a shift register, while the RTL uses circular pointers.
3. Unbounded proofs with PDR (ABC) or k-induction. BMC is used only where a bounded result is stated as bounded.
4. Every harness has `cover` statements. They show that the assumptions still allow the interesting cases, so a pass is not
   empty.
5. Mutation check: a copy of each block gets one realistic bug, and the proof must fail. This shows that every harness can see
   a bug.

**Tools.** SymbiYosys 0.71, Yosys 0.71, ABC PDR, Bitwuzla 0.9.1, in WSL (installed by `scripts/asic/setup_wsl.sh`).
`bash scripts/formal.sh` runs every job and copies the logs to `build/formal/`. The harnesses and job files are in `tb/formal/`,
which is not listed in `tb.f`. The mutation check is `scripts/local/formal_mutants.sh`. Like all of `scripts/`, both scripts stay
on this computer.

**Done when** every harness is proven without a bound, at the chip's parameters or at smaller ones with a reason given; every
cover is reached; and every harness catches its mutant. One item falls short of this: the buffer at the chip's depth of 16
(14.5).

| Harness | Block | Properties (spec) | Proof |
|---|---|---|---|
| `fv_crc_unit` | CRC unit | Equal to the formulas of 12.3 for every width 1 to 16, both bit orders, any polynomial, init and data sequence | Unbounded |
| `fv_baud_rate_gen` | BRG | Tick every R = 2 BRGr + 1 clocks, the first one R clocks after enable; no tick while off; `baud_tick` only on a tick; register readback (5, 8.1) | Unbounded at BUS_W 8; 48-clock BMC at 16 |
| `fv_msg_buffer` | Buffer | Counts, flags, head word, every register read and the four event pulses equal a model of section 10: split, clamping, priorities, full and empty judged before the edge | Unbounded at depth 4 and 8; depth 16 bounded to 16 clocks (14.5) |
| `fv_irq_aggregator` | IRQ | Sticky status, a set wins over W1C, `irq` = OR of status and enable, `IRQ_ID` = lowest pending source (8.3) | Unbounded |
| `fv_wb_bus_decoder` | Bus decoder | Ack exactly one clock after each access, never two; at most one select; windows and offsets; unmapped reads return 0 (4) | Unbounded |
| `fv_system_supervisor` | Supervisor | Reset synchronizer; every control pulse exactly once, from its write; `run_start` only when halted; the halt policy fires once per rising condition (8.2, 15) | Unbounded |
| `fv_spi_wb_bridge` | SPI host port | Wishbone master rules; one write per complete data word, with its data and address (`INC` included); one read per request; a word cut short by CS_n does nothing (17.3) | Unbounded at 16 and 8 bits |
| `fv_tx_framer` | Tx framer | `done` in the exact cycle that start + data + parity + stop cells of CELL ticks give, for any tick pattern; queued frames without gap; DAT changes only at phase `dout_t`; the framer never changes an output enable or CS; AUX = ~DAT with `diff_en` (5, 12.1) | Unbounded |
| `fv_rx_framer` | Rx framer | Handshakes in every mode (`done`, `word_valid`, `word_auto`, errors, `busy` after abort); synchronous receive gives its word after exactly nbits strobes, in the right bit order (12.2) | Unbounded |
| `fv_step_decoder` | Engine | For any program: an illegal opcode stops with fault and PC on that word; HALT stops on the next word; no side effect unless the engine executes; halt and soft reset stop it at once; never pops an empty FIFO, starts a frame without a free slot, or arms a busy receiver; PC still while halted (7, 8.2) | Unbounded |
| `fv_protocol_emulator_top` | Whole block | For any program, configuration and pad input: the host bus never hangs or double-acks; `SUP_ID` and unmapped reads; pads with fixed functions (Hi-Z, drive 0 and 1, push-pull and open-drain, invert) follow section 9 whatever the engine does | Unbounded; 24-clock BMC as a cross-check |

**Out of scope for this round** (simulation covers them): the decoded content of asynchronous and packet receive, stuffing,
NRZI, arbitration and clock-stretch timing, `WAIT` cycle counts and `XF` field mapping. Liveness is also out of scope: the
engine may wait forever by design, for example in `WAIT PIN`.

### 14.2 Results

`bash scripts/formal.sh` on 2026-12-18: **28 / 28 tasks PASS** (11 harnesses).

| Harness | Task | Kind | Engine | Result | Seconds |
|---|---|---|---|---|---|
| `fv_crc_unit` | prove | Unbounded | ABC PDR | PASS | 1 |
| `fv_baud_rate_gen` | prove8 | Unbounded, BUS_W 8 | ABC PDR | PASS | 31 |
| `fv_baud_rate_gen` | bmc16 | 48 clocks, BUS_W 16 | Bitwuzla | PASS | 3 |
| `fv_msg_buffer` | prove2 | Unbounded, depth 4 | ABC PDR | PASS | 32 |
| `fv_msg_buffer` | prove3 | Unbounded, depth 8 | ABC PDR | PASS | 977 |
| `fv_msg_buffer` | bmc4 | 16 clocks, depth 16, one data bit | ABC BMC3 | PASS | 528 |
| `fv_irq_aggregator` | prove | Unbounded | ABC PDR | PASS | 0 |
| `fv_wb_bus_decoder` | prove | Unbounded | ABC PDR | PASS | 1 |
| `fv_system_supervisor` | prove | Unbounded | ABC PDR | PASS | 1 |
| `fv_spi_wb_bridge` | prove16 | Unbounded, 16-bit words | ABC PDR | PASS | 96 |
| `fv_spi_wb_bridge` | prove8 | Unbounded, 8-bit words | ABC PDR | PASS | 39 |
| `fv_spi_wb_bridge` | bmc8 | 80 clocks, 8-bit words | Bitwuzla | PASS | 7 |
| `fv_tx_framer` | prove | Unbounded | ABC PDR | PASS | 28 |
| `fv_rx_framer` | prove | Unbounded | ABC PDR | PASS | 3 |
| `fv_step_decoder` | prove | Unbounded | ABC PDR | PASS | 1 |
| `fv_protocol_emulator_top` | prove | Unbounded | ABC PDR | PASS | 11 |
| `fv_protocol_emulator_top` | bmc | 24 clocks | Bitwuzla | PASS | 44 |

Each harness also has a `cover` task (Bitwuzla); all 11 PASS, in 0 to 30 s.

All covers are reached. Times are from one run with `JOBS=10` on the WSL computer (20 threads).

### 14.3 Mutation check

`bash scripts/local/formal_mutants.sh`: **13 of 13 mutants caught.** Each mutant puts one bug into a copy of one RTL file; the
workspace RTL is not touched.

| Mutant | Harness | Bug put in | Result |
|---|---|---|---|
| m01 | `fv_crc_unit` | Reflected CRC takes its feedback from the wrong bit | Caught |
| m02 | `fv_baud_rate_gen` | Tick period R + 1 instead of R | Caught |
| m03 | `fv_msg_buffer` | A host push into a full TX region is not dropped | Caught |
| m04 | `fv_irq_aggregator` | W1C wins over a new event in the same cycle | Caught |
| m05 | `fv_wb_bus_decoder` | A held strobe is acked twice | Caught |
| m06 | `fv_system_supervisor` | RUN = 1 restarts a running engine | Caught |
| m07 | `fv_spi_wb_bridge` | Every read data word pops one more word | Caught |
| m08 | `fv_tx_framer` | A queued frame does not start at the end tick (gap) | Caught |
| m09 | `fv_rx_framer` | Synchronous receive takes one bit too many | Caught |
| m10 | `fv_step_decoder` | An illegal opcode executes as NOP | Caught |
| m11 | `fv_step_decoder` | XF starts a frame while the Tx slot is full | Caught |
| m12 | `fv_protocol_emulator_top` | An open-drain pad drives a 1 | Caught |
| m13 | `fv_protocol_emulator_top` | The chip acks a held strobe twice | Caught |

### 14.4 Findings

| ID | Found by | What | State |
|---|---|---|---|
| F1 | `fv_spi_wb_bridge`, counterexample at clock 1 | SPI mode 3 (SCK idles high). If CS_n goes low within about 2 clocks after `rst_n` is released, while SCK is high, the bridge counts a phantom first bit. Its SCK synchronizer resets to 0, so the high SCK looks like a rising edge. The first command word is then shifted by one bit. Section 17.3 asks for CS_n high for at least 5 clocks only between frames; it says nothing about reset | RTL not changed. The harness now assumes CS_n high for 5 clocks after reset release. **Open: settle in the spec** (one sentence in 17.3), or reset the synchronizer to the SCK pin level |

No other design bug was found. All other failures during this work were in the harnesses or the tool flow: a CRC model bit
select out of range, a cover that asked for a second write, and `x` constants that ABC does not accept. They were fixed in the
harnesses and job files, not in the RTL.

### 14.5 Limits of these proofs

| Limit | Why it is acceptable, or what is left |
|---|---|
| Properties at the ports only | Yosys accepts neither `bind` nor hierarchical references. Internal invariants are found by PDR itself |
| Smaller parameters | BRG proven at BUS_W 8, because the 16-bit counter is too wide for PDR; BMC at 16. Depths 4 and 8 of the buffer are proven with all 16 data bits. At the chip's depth of 16, PDR did not converge in about an hour, even with one free data bit per word (no control decision of the buffer reads a stored word, so one bit shows a word that is lost, repeated, reordered or read from the wrong slot). Depth 16 is therefore checked only for the first 16 clocks. The RTL is one parametric description, so the depth-4 and depth-8 proofs test the same code |
| Assumptions | Tx framer: timing fields constant during a frame, stuffing, arbitration and stretch off, `stop_bits` at most 2. SPI bridge: the timing table of 17.3, and F1. Chip top: the host waits for the synchronized reset. Every other input is free |
| `x` values | In the chip-top PDR run, every `x` (case defaults, out-of-range bit selects) is replaced by a value that may change every clock. This only adds behaviours, so a pass still holds. Mutants m12 and m13 show that this proof still fails on a bug |
| Not covered | The items marked out of scope in 14.1. The proofs say nothing about the netlist after layout; the gate-level cocotb run (section 12) covers that |
