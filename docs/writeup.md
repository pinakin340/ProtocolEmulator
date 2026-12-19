# Degrees of Freedom:- A Report on a Programmable Protocol Emulator ASIC (V1)

[pinakin340](https://github.com/pinakin340) (GitHub), December 2026

## Problem Statement:

The statement of the problem was as follows:

**_"Design an open-source, general-purpose protocol emulator ASIC."_**

The chip should start with UART, SPI and I2C, and should be reprogrammable enough to support new protocols after fabrication. Putting a UART block, an SPI block and an I2C block on one die does not count as a solution.

## Abstract:

Debugging and reverse engineering of hardware often requires a device that can speak whichever protocol the target speaks, including the ones which were not known when the device was made. The usual way to achieve this is to take a small RISC-like core and write a program that toggles the pins at the correct time. This report presents a different approach. A serial protocol is first broken down into its fundamental degrees of freedom, such as the duration of a bit, the positions of events inside the bit and the order of the frames. Each of these is then given its own piece of hardware which can be controlled independently. Since a protocol is only a combination of these settings, the same chip can hypothetically generate any serial protocol whose settings lie within its range.

V1 was designed around UART, SPI, I2C and low-speed USB. Six more protocols were then added using only programs and register settings, without any change in the hardware. The layout was completed in the IHP 130nm CMOS5L process and meets timing at 60MHz in all three corners.

## Introduction:

Consider a debug probe connected to an unknown board. On one connector there is a UART console, on another there is an I2C temperature sensor and the microcontroller itself is accessed over SWD. Each of these needs a different number of wires, a different speed and a different idea of what a "start" looks like. A fixed UART controller is of no use on the SWD pins. Hence the engineer either carries three separate tools or uses a device whose protocol can be changed after it has been manufactured.

Such a device is called a protocol emulator. The difficult part of designing one is flexibility. A chip that supports four protocols using four blocks is easy to design, but it becomes useless as soon as a fifth protocol is needed.

In order to solve this, one must first decide what "programmable" means. Three interpretations were considered before starting the design:

1. **Configuration pins or bits:** Where a set of switches such as "start sequence enable" or "parity enable" is combined in different ways to give different protocols. It is small and fast, but it can only produce what its switches allow.
2. **A RISC core optimised for I/O:** Where a program is written for every protocol and the processor drives the pins. It is very flexible, but every bit on the line costs instructions.
3. **A combination of both:** Where everything that is repetitive and timing-critical is a setting, and only the order of events is a program.

This chip follows the third interpretation. The reasoning behind this choice, and the way in which the settings were chosen, is discussed in the following sections.

## The RISC Based Approach:

Two commonly used examples of programmable I/O are the PRU cores in TI's Sitara processors and the PIO blocks in the RP2040. The PRU system consists of 32-bit RISC cores that have direct access to the I/O pins. The PIO is much smaller. It has four state machines per block and only nine instructions, so it is not a RISC core in the strict sense. Both of them however work on the same principle: a stream of instructions decides what happens on the pin, and the time taken by those instructions decides when it happens.

In order to understand what this costs, I ran a UART transmitter on an RV32I core before starting with the architecture. The program sends the word "HELLO" by writing to a single output bit. The part that sends one bit is shown below.

```
bit_loop:  andi  t2, a0, 1       # take the lowest bit
           sw    t2, 0(t0)       # drive the Tx pin
           srli  a0, a0, 1       # next bit
           addi  t1, t1, -1      # one bit less to send
           addi  t3, x0, 5       # load the delay
delay:     addi  t3, t3, -1      # wait for the bit to end
           bne   t3, x0, delay
           bne   t1, x0, bit_loop
```

The core executes one instruction per clock and every bit takes exactly 16 clocks. It can be seen that out of these 16 clocks, only 6 do useful work. The remaining 10 are spent in the delay loop, waiting for the bit to end. A frame of 10 bits thus keeps the processor busy for 160 clocks to send a single byte.

The wasted clocks are not the main problem. The bigger problem is that the timing and the function of the program are tied to each other:

- **Any change in function disturbs the timing.** If a parity bit has to be added, the loop needs extra instructions to calculate it. The bit then becomes longer, and hence the delay has to be tuned again.
- **Every path must take the same time.** If the program takes one branch for a 1 and another for a 0, both of them must be padded to equal lengths, otherwise the line will jitter.
- **The bit period moves in coarse steps.** Here a bit takes 6 + 2N clocks, where N is the delay count. The length of the instructions decides which baud rates are possible.
- **Complex line coding does not fit.** A low-speed USB bit at 1.5Mb/s lasts only 40 clocks at 60MHz. Within these 40 clocks the core has to pick the bit, count the ones for bit stuffing, apply NRZI coding, update the CRC and drive two pins together.

The common solution is to make the core faster, or to add more cores. However this only gives more instructions per bit. The nature of the problem remains the same. As such, it was concluded early in the project that the final architecture should not be a standard RISC core, but should contain only those components that protocol generation actually needs.

In order to find these components, one must first know what a protocol is made of.

## Breaking a Protocol into its Degrees of Freedom:

On paper, UART and SPI look like very different protocols. One has a clock line and the other does not, one has start and stop bits and the other has a chip select. But if we look only at the Tx line, both of them do the same thing. They hold the line at some level for a fixed time, and then move on to the next level. The differences lie in how long a level is held, how many bits are grouped together and what surrounds the group.

The same comparison was made for I2C and USB. In each case the differences could be assigned to one of a small number of independent questions. These are the degrees of freedom of a serial protocol:

1. **Bit duration:** Where the length of one bit on the line is decided. It also covers the case when the other device is allowed to stretch it.
2. **Event positions:** Where the instants inside a bit are decided, that is, when the data changes, when the clock rises and falls and when the input is sampled.
3. **Frame structure:** Where the bits are grouped. This includes the number of bits, the bit order, the start bit, the parity and the stop bits.
4. **Line coding:** Where a logical bit is converted into a level on the line. NRZI, bit stuffing, differential signalling and the CRC belong here.
5. **Line state:** Where each line is driven high, driven low or released, independent of any data. An I2C start condition is an example of this.
6. **Pin mapping:** Where each line is connected to a physical pin, along with its electrical behaviour (push-pull, open drain or inverted).
7. **Sequence:** Where the order of the frames and line states is decided, along with the reaction to an error or a missing response.

The important property of this list is that each item can be changed without affecting the others. Changing the baud rate does not change the parity. Changing the parity does not change the pin. Thus each degree of freedom can be given to a separate block, and no block has to know which protocol is running.

A protocol then becomes a single point in this space. The four protocols that V1 was designed around are shown below, with the actual settings used at 60MHz. The bit duration is written as R x CELL, which is explained in the next section.

| Degree of freedom | UART, 115200 baud | SPI mode 0, 5MHz | I2C, 400kHz | USB low speed, 1.5Mb/s |
|---|---|---|---|---|
| Bit duration | 65 x 8 clocks | 1 x 12 clocks | 15 x 10 clocks | 5 x 8 clocks |
| Event positions (in ticks) | Data at 0, sample at 4 | Data at 0, clock rises at 6, sample at 6 | Data at 2, clock rises at 6, sample at 8 | Data at 0, sample at 4 |
| Frame structure | 8 bits LSB first, start, 1 stop | 8 bits MSB first | 8 bits MSB first | 8 bits LSB first |
| Line coding | None | None | None | NRZI, stuffing after 6 ones, differential, CRC5 and CRC16 |
| Line state | Idle high | Clock idles low, CS around the burst | Start, repeated start, stop | Two lines low for end of packet |
| Pin mapping | 1 pin per direction, push-pull | 4 pins, push-pull | 2 pins, open drain | 2 pins, released between packets |
| Sequence | Send frames while data is available | CS on, frames, CS off | Start, address, acknowledge, data, stop | Sync, PID, data, CRC, end of packet |

If the list is complete and each item has enough range, then any serial protocol can be generated by finding its point in the table. This is the hypothesis on which the chip is based. It can not be proven by testing four protocols that were known beforehand. For this reason, it was tested separately using protocols that the hardware was not designed for, which is discussed under "Testing the Hypothesis".

## Scope:

The scope of V1 is limited to a single engine that runs one protocol at a time, acting as the controller of the bus. The chip is given 24 signal pins and 8x4 tiles by the Tiny Tapeout shuttle, and it is configured by an external host. Working as a target device (for example an SPI slave) is possible in principle using the same instructions, but it has not been tested and hence is not claimed here.

## System Architecture:

The diagram below compares the two approaches. The upper half is the UART bit from the RISC core discussed earlier. The lower half shows how the seven degrees of freedom are distributed over the hardware.

![Figure 1: One UART bit on a RISC core, and the same task split into degrees of freedom](figures/risc_vs_degrees_of_freedom.svg)

It can be seen that in the RISC core everything passes through one instruction stream, while on this chip the degrees of freedom are handled by separate blocks working at the same time. The program is needed only for the seventh one. Since the program no longer generates the bit timing, the time taken by an instruction does not disturb the bits inside a frame.

The architecture consists of 12 blocks and a message buffer. Each block has one job. The connections between them are as shown below.

![Figure 2: Top-level block diagram of the engine](figures/system_block_diagram.svg)

The host CPU in the diagram is connected through a standard bus(Wishbone). On the chip, an SPI port takes its place, as there are not enough pins for a parallel bus.

Every block works on the rising edge of one 60MHz system clock. The baud rate generator does not create a clock for the other blocks. It gives out a tick, which is a pulse one clock wide, and the blocks use it as an enable. This is done to avoid multiple clock domains inside the chip, since they make timing analysis difficult and bring in metastability problems.

Each degree of freedom and its hardware is now discussed one by one.

### Bit Duration: Baud Rate Generator

The baud rate generator contains a counter which is compared against a programmable value, and produces one tick every R clocks. The value of R is derived from the baud rate register(BRGr) as:

**R = 2 x BRGr + 1**

The LSB is fixed to 1, so R is always odd. This was originally done so that a 50% duty clock could be generated from the counter. An odd divider alone however can not reach every baud rate. In order to solve this, a bit is not made of a fixed 16 ticks as in a conventional UART. It is made of a programmable number of ticks called CELL, which can be anywhere from 1 to 32. The duration of a bit is then given by:

**Bit duration = R x CELL x (clock period)**

For example, low-speed USB needs 60MHz / 1.5MHz = 40 clocks per bit. With R = 5 and CELL = 8 this is achieved exactly. A UART at 115200 baud needs 520.8 clocks, and 65 x 8 = 520 gives an error of 0.16%.

In some protocols, the duration of the bit is not fully in our control. An I2C target may hold the clock line low when it needs more time. In such a case the framer ignores the ticks for as long as it has released the clock line but still reads it as low. Hence the high time is counted only from the moment when the line has actually gone high, and no program is needed to handle it.

### Event Positions: The Bit Cell

Inside a bit, the ticks are counted from 0 to CELL - 1. This count is called the phase. Four registers hold the phase at which something happens:

- **dout_t:** The data line takes its new value.
- **cka_t:** The clock line goes to its active level.
- **cki_t:** The clock line goes back to its idle level (0 means at the end of the bit).
- **samp_t:** The input is sampled.

![Figure 3: The four events inside one bit](figures/bit_cell_timing.svg)

![Figure 4: The same bit for four protocols](figures/bit_cell_protocols.svg)

Figure 4 uses 16 ticks per bit (6 for USB) for clarity. At 60MHz the chip uses the values given in the earlier table, but the order of the events remains the same.

The four SPI modes are a good example of why this is useful. In mode 0 the data changes at the start of the bit and the clock rises in the middle of it. In mode 1 the clock rises at the start and falls in the middle. These look like two different behaviours, but here the only difference is in the values of cka_t and cki_t. Modes 2 and 3 are the same two cases with the idle level of the clock inverted.

I2C requires that the data line changes only when the clock is low. Thus dout_t is moved a few ticks after the clock falls, while samp_t is placed inside the high period. UART has no clock line at all, so the clock is switched off and only samp_t is used.

When receiving an asynchronous signal, the receiver does not know where the bit starts. The Rx framer waits for the falling edge of the start bit and sets its phase to 0 at that instant. From then on, samp_t falls in the middle of every bit. For UART, a majority of three samples around this point can be used in order to reject noise. For USB, the phase is corrected at every transition on the line, so that a small difference between the two clocks does not add up over a long packet.

### Frame Structure: Tx and Rx Framers

The Tx framer receives a word of up to 16 bits along with a description of the frame, and sends it out bit by bit. It adds the start bit, the parity and the stop bits by itself if they are enabled. The Rx framer does the reverse and reports a parity or framing error if the received frame breaks the rules.

The description is stored in a format register. There are two such registers, and each transfer instruction selects one of them. This is useful in protocols where two kinds of frames are mixed. For example, in JTAG one format is used for the instruction register and the other for the data register.

A gap between two frames would be a timing error in some protocols. In order to prevent this, the Tx framer has one slot in which the next frame can wait. As soon as the last bit of the current frame ends, the waiting frame starts on the same tick. As such, the program has the duration of an entire frame to prepare the next one.

### Line Coding: NRZI, Bit Stuffing and CRC

The coding is applied between the frame and the line. With NRZI enabled, a 1 keeps the previous level and a 0 inverts it. With stuffing enabled, the framer counts consecutive ones and inserts a 0 after a programmable number of them (6 for USB). With the differential mode enabled, a second line always carries the inverse of the first. Each of these can be switched on separately.

The CRC unit accepts any polynomial up to 16 bits wide. Every data bit is fed to it while it is being transmitted or received, so the CRC is ready by the time the last bit is sent. An interesting use of this was found while implementing SWD, which needs one parity bit over 32 bits of data. A CRC of width 1 with the polynomial x + 1 is the same thing as a parity bit. Hence the same unit could be used without adding any hardware.

### Line State and Pin Mapping: Engine Lines and Pin Mux

Inside the chip there are four logical lines: DAT, AUX, CLK and CS. Each of them has a level and an output enable, that is, each can be driven high, driven low or released. The framers control them during a frame, and the program controls them outside of it.

The pin mux then connects these lines to the 12 available pads. Each pad has its own setting for which line it carries, whether it is open drain and whether it is inverted. In the open drain mode, the pad is only ever pulled low. A 1 releases it and lets the external resistor pull it up, as required by I2C. Two small arbiters decide which signal is sent as the clock and which of the seven chip selects is active. Every input passes through two flip flops before it is used, since the external signals are asynchronous to the system clock.

Since the program only knows about the logical lines, the same program can be used on a board with different wiring.

### Sequence: Program Memory and Step Decoder

The last degree of freedom is the order in which things happen. It can not be reduced to a setting, because it contains decisions. For example, an I2C controller must stop if the address was not acknowledged. For this reason the sequence is a program. It is stored in a memory of 128 words, each 16 bits wide, and executed by the step decoder.

The step decoder is the part of the chip that resembles a processor. It has a program counter, two registers (X and Y) and a link register for one level of subroutine. It does not have an ALU (apart from a decrement used for counting), a register file or a data memory, as none of the four protocols needed them. The most important instructions are:

| Instruction | Action |
|---|---|
| `XF` | Transfers one complete frame. It can send, receive or do both together |
| `SET` | Drives any of the four lines high or low, or releases them |
| `WAIT` | Waits for a time, a pin level, the framer or the host |
| `JMP` | Jumps on a condition such as an error, a bad CRC, a timeout or a counter |
| `CALL`, `RET` | Enters and leaves a subroutine |
| `CTL`, `IRQ`, `HALT` | Resets the CRC or the error flags, informs the host, stops |

The main difference from a RISC core lies in the `XF` instruction. One instruction does the work of an entire frame, and not that of a single pin change. The program runs once per frame and the hardware runs once per tick.

## Putting it Together:

The complete UART transmitter is given by:

```
        SET  DAT=1        ; idle level
loop:   XF   TX=FIFO      ; wait for a byte and send it as a frame
        JMP  loop
```

The engine executes two instructions per byte, whatever the baud rate. If even parity is needed, one field in the format register is changed. The program remains the same and the bit duration is not affected. This is in direct contrast with the RISC version, where the delay loop would have to be tuned again.

A protocol such as I2C needs more from the sequence. The start condition is not a data bit, since the data line falls while the clock is high. It is created using `SET` and `WAIT`:

```
bus_start:  SET  DAT=Z, CLK=Z    ; both lines released
            WAIT CELLS 1         ; bus free time
            WAIT PIN 1, 1        ; wait for the clock line to be high
            WAIT PIN 0, 1        ; wait for the data line to be high
            SET  DAT=0           ; START: data falls while the clock is high
            WAIT CELLS 1         ; hold time
            SET  CLK=0           ; the framer takes over from here
            RET
```

As soon as the bus is idle, the data line is pulled low. After one bit duration the clock is also pulled low and the address can be sent using a single `XF`. The acknowledge bit is then read as a frame of 1 bit in which the data line is released. If it is read as high, the program jumps to a routine that generates the stop condition and informs the host.

An earlier idea was to store the start and stop sequences as 16-bit patterns in registers, one bit per tick. This was replaced by `SET` and `WAIT` because a pattern covers only one line and has a fixed length. A repeated start in I2C or the end of packet in USB can not be described by it.

## Supporting Systems:

The blocks below do not generate the protocol, but are needed to use the chip:

- **Host port:** Where an external microcontroller loads the program, writes the settings and exchanges the data. It is a plain SPI port with 16-bit words and works up to 6MHz. During every command the chip replies with 0x5045 ("PE" in ASCII), so the first transfer already shows whether the wiring is correct.
- **Message buffer:** Where 16 words of data are stored. The split between the transmit and the receive part can be configured.
- **System supervisor:** Where the engine is started, halted or executed one step at a time. It can also be configured to halt the engine when a chosen error occurs.
- **Interrupt aggregator:** Where 16 events, such as a timeout or a CRC error, are collected and reported on a single pin.
- **Assembler:** Where a text program is converted into the words that are loaded in the program memory. It is a Python script and is not a part of the chip.

## Testing the Hypothesis:

The four protocols used to define the degrees of freedom can not be used to check whether the list is complete. Hence six other protocols were implemented after the engine had been designed and verified. The rule was that the engine RTL must not be changed for any of them. Each one was tested at the pins of the chip against a simulated device that checks the timing and the data.

| Protocol | Program size | How it maps to the degrees of freedom | Measured at the pins |
|---|---|---|---|
| JTAG | 71 words | TMS is a line state that changes between frames. TDI and TDO are one frame in both directions | 3.75MHz |
| ARM SWD | 63 words | Releasing the data line turns the direction around. The parity is a CRC of width 1 | 3.75MHz |
| WS2812 LEDs | 8 words | Each data bit is written as three short bits: 110 or 100 | 833ns / 417ns high |
| 1-Wire | 34 words | The single data wire is driven by the clock line, so the read pulse is generated by cka_t and cki_t | Reset 557us, sample at 10.9us |
| DMX512 | 10 words | The break is a line state followed by UART frames with 2 stop bits | Break 100us |
| PS/2 keyboard | 6 words | The clock stretching mechanism is used to follow the clock of the keyboard | 10 to 16.7kHz |

All six of them worked without any change in the hardware. It is noteworthy that PS/2 and 1-Wire use the hardware in ways that were not intended. In PS/2 the keyboard owns the clock, which is the opposite of what the Tx framer was designed for. But since stretching is a property of the bit duration and not of I2C, it could be used here as well. This would not have been possible if it had been built inside an I2C block.

### Where the hypothesis breaks

There are also protocols which V1 can not generate. In each case, the reason is a degree of freedom whose range is too small:

- **CAN:** It inserts a stuff bit after five equal bits of either value. The stuffing hardware counts only ones, and hence a run of zeros is not handled. This is a gap in the line coding.
- **10Mbit Ethernet:** Its Manchester code needs a level change every 50ns, which is only 3 clocks at 60MHz. This is a limit of the bit duration.
- **Protocols that calculate on the data:** There are no shift or logic instructions. In WS2812 for instance, the host has to convert each data bit into three. A RISC core would do this by itself, and this remains the main advantage of the RISC approach.

Thus the statement that the chip can generate any protocol is true only in a hypothetical sense. The breakdown itself appears to be correct, as none of the protocols considered so far needed an eighth degree of freedom. The range of the existing seven however is limited in V1.

## Verification:

A protocol emulator has many settings that can be combined in many ways, and hence it is not possible to write a test for every case by hand. The verification was therefore built around one question: what could be wrong without any test noticing it? It was done in three layers, each of which looks for a different kind of mistake.

| Layer | What is tested | Simulator | Result |
|---|---|---|---|
| Blocks and engine | Each block alone, then the engine running UART, SPI, I2C and USB (30 testbenches, and the tests of the assembler) | ModelSim, Icarus | 31 of 31 pass |
| Chip pins | The final chip at 60MHz, loaded through the SPI host port as a real host would do, with all ten protocols | cocotb with Icarus | 33 of 33 pass |
| Netlist after layout | The same 33 tests on the gates produced by the layout | cocotb with Icarus | 33 of 33 pass |

The netlist run does not include the wire delays. Those are covered by static timing analysis instead.

### How the tests find mistakes

- **Independent expected values:** The expected result never comes from a signal inside the design. It comes from the specification or from a model written separately, for example a queue for the message buffer and a software CRC for the CRC unit. For the protocols, a simulated device on the pins decodes the line and checks the rules of the bus, such as the setup time in I2C or the stuffing in USB.
- **Random tests:** The data, the settings and the timing are randomised within their legal limits. The message buffer is compared with its model on about 30,000 random cycles, and USB runs 30 random transactions in which errors are injected. Every randomised test prints its seed, so a failure can be repeated exactly. The complete set was also run with three other seeds.
- **Exhaustive tests:** Where the number of cases is small, all of them are tried. This was done for the chip select arbiter (1,024 combinations), the clock arbiter (512) and the bus decoder (all 1,024 addresses).
- **Testing the tests:** A test that can not fail proves nothing. In order to check this, faults were put into copies of the RTL on purpose and the tests were run again. The faults that were not caught were studied one by one and did not change the behaviour. For the SPI host port for instance, 7 out of 8 faults were caught and the eighth had no effect.
- **Unknown values fail:** A check passes only if its result is exactly 1. A flip flop without a reset gives an unknown value(X), and hence it fails the check instead of being skipped.

### Running the tests

All of the tests run on open-source tools. Icarus Verilog, Python and cocotb are sufficient:

```
bash tb/run.sh          # blocks and engine
cd test && make         # chip pins
```

### What is not verified

There are no formal proofs and no measured coverage numbers. The target roles(SPI, I2C and USB device) are not tested, and the chip has not been run on an FPGA. The complete list of gaps, along with every bug and the test that now guards it, is given in the [verification report](06_verification_report.md).

### Bugs found

A total of 21 functional bugs were found and fixed. Three of them are discussed here as they are useful to know about.

**USB packets being lost:** In simulation, about 20% of the packets were missed when D+ and D- were 1ns apart. While the first line has already changed and the second one has not, both of them are low for an instant. This is the same state as an end of packet, and hence the receiver did not recognise it as the start of a new one. This never shows up if the test signals are perfectly aligned.

**False loss of arbitration in I2C:** During a read the controller releases the data line and the target pulls it low. The framer could not distinguish between "I am sending a 1" and "I have released the line", and so it reported that another controller had taken over the bus. A separate signal had to be added in order to mark the frames which only listen.

**A short pulse on chip select:** All of the SPI tests passed on the RTL, but all five of them failed on the netlist. After reset, the chip select line held the level "selected" behind a disabled driver. When the driver was turned on, the pad showed this level for an instant. In RTL both signals change at the same time and hence the pulse has no width. The reset value was changed so that the line is not selected by default, which protects every program.

## Layout Results:

The layout was done with the Tiny Tapeout flow in the IHP 130nm CMOS5L process. It occupies 8x4 tiles with a die size of 1724um * 711um. There are 28,322 standard cells with a utilisation of 38%. Out of these, 3,277 are flip flops and 2,048 of them belong to the program memory. I.e. more than 60% of the flip flops are used only to store the program.

The obtained slack at 60MHz (a period of 16.67ns) is as follows:

| Corner | Setup slack | Hold slack |
|---|---|---|
| Fast (1.32V, -40 deg celsius) | 10.19ns | 0.022ns |
| Typical (1.20V, 25 deg celsius) | 6.61ns | 0.161ns |
| Slow (1.08V, 125 deg celsius) | 0.40ns | 0.404ns |

Thus the timing is met in all three corners. The DRC, LVS and antenna checks are clean and all 10 of the Tiny Tapeout prechecks pass. The estimated power is 16mW in the typical corner.

The first complete layout had failed the setup check by 5.95ns in the slow corner. This was attributed to long wires being driven by chains of the smallest buffers. The tool had estimated the wire loads to be lower than they actually were, and hence it did not see a problem before routing. The design was asked to meet a larger margin before routing, due to which stronger cells were selected. The area increased by less than 2%.

It is also noted that the margin in the slow corner is small and changes from build to build. A change in a single reset value moved it from 2.09ns to 0.40ns. Besides this, 76 pins exceed the slew limit of the library and 55 exceed the load limit. These are treated as warnings by the flow, and their delay is included in the results above.

## Use of AI:

AI(Claude, through Claude Code) was used heavily in this project, so it is important to state clearly what came from where.

**The idea and the architecture are mine.** This includes the decision to not use a RISC core, the idea of breaking a protocol into its degrees of freedom and controlling each of them separately, and the division of the chip into 12 blocks with one job each. The decision against a RISC core and the block division are recorded in my own design notes, which were written before the engine RTL. The notes describe the baud rate generator with its registers, the Tx and Rx framers, the program memory with its step decoder, the configuration registers, the split message buffer, the arbiters and the pin mux.

**AI was used for the following:**

- **Research:** Collecting and summarising information on the protocols, on existing solutions such as the PIO and the PRU, and on the requirements of the competition and the layout flow.
- **Detailed specification:** My notes left several details open, such as the instruction encodings, the register map, the timing inside a bit and the line coding needed for USB. AI was used to review the notes, list these gaps and work out the details within the architecture.
- **RTL and testbenches:** Most of the Verilog and the tests were written by AI from the specification.
- **Scripts and programs:** The assembler, the regression and layout scripts and the protocol programs were written by AI. The layout flow was also run with its help.
- **Documentation:** The documents were drafted by AI, including this report, which follows my own writing style and is based on my notes and the results of the project.

AI generated code can not be trusted just because it looks correct. For this reason the specification was written first, and whenever the code and the specification did not match, the specification was settled before changing the code. The testbench of the host port was written from the specification by an AI agent that had not seen the design, so that the same misunderstanding could not be present in both. New chip tests were required to fail on something that was broken on purpose before they were accepted.

AI also made mistakes. In one case an old timing number was reported as the current one. In another, a layout run was reported as successful although it had failed timing. Both were found by reading the actual reports and not the summary.

## Conclusion and Future Work:

In conclusion, the chip shows that protocol generation does not need a general-purpose processor. By breaking a protocol into seven degrees of freedom and giving each of them its own hardware, four planned and six unplanned protocols were generated by the same engine, using programs that fit in 128 words. The chip has been verified in simulation and its layout meets timing at 60MHz. It has not yet been tested on an FPGA or in silicon.

Future work within the scope of the project includes:

- Bit stuffing on runs of zeros as well as ones, so that CAN can be supported.
- Shift and logic instructions, so that simple data conversion does not need the host.
- A second engine, so that the chip can run two protocols together or act as a bridge between them.
- SRAM for the program memory, as it currently takes up more than half of the flip flops.
- Target modes for SPI and I2C.
- Testing on an FPGA with real devices.
- Formal proofs of the buffer and the control logic.
