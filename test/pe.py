"""Host side of the protocol emulator for cocotb: SPI host port, registers, program loading, pads.

Everything goes through the chip pins, as it would on the demo board; no internal signal is used, so
the same tests run on the RTL and on the gate-level netlist. Register map: docs/02_architecture_spec.md.
"""
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Timer, First, ClockCycles

REPO = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(REPO / "tools"))
import peasm  # noqa: E402

CLK_HZ = 60_000_000
T_PS = 16_666                       # clock period used in simulation (even number of ps)
BIT_T = 6                           # host SPI: SCK high and low time in clk periods (spec: >= 5)

# word addresses
SUP_CTRL, SUP_STATUS, SUP_START_PC, SUP_HALT_MASK, SUP_ID, SUP_X, SUP_Y = range(0x00, 0x07)
IRQ_STATUS, IRQ_ENABLE, IRQ_ID, IRQ_PEND = range(0x10, 0x14)
BRG_BAUD, BRG_CTRL = 0x20, 0x21
FMT0, FMT1, TIM0, TIM1, LINE, CRC0_CFG, CRC0_POLY, CRC0_INIT, CRC0_XOR, CRC0_RES, ADR, RX_TMO, \
    CRC1_CFG, CRC1_POLY, CRC1_INIT, CRC1_XOR, CRC1_RES, CRC_VAL = range(0x30, 0x42)
PAD0, IN_SEL, CLK_SRC, CS_CFG, PAD_IN = 0x50, 0x5C, 0x5D, 0x5E, 0x5F
BUF_TXDATA, BUF_RXDATA, BUF_STATUS, BUF_SPLIT = range(0x60, 0x64)
PROG = 0x100

# SUP_CTRL bits
GEN, RUN, STEP, FLUSH_TX, FLUSH_RX, ABORT = 1, 2, 4, 8, 16, 32
# IRQ_STATUS bits
I_HALT, I_E0, I_E1, I_E2, I_E3, I_TXE, I_RXA, I_OVR, I_PAR, I_FRM, I_STF, I_CRC, I_ARB, I_TMO, \
    I_FAULT, I_TOV = (1 << n for n in range(16))
# pad function codes; add OD and / or INV
HIZ, DAT, AUX, CLK, CS0, CS1, CS2, CS3, CS4, CS5, CS6, LOW, HIGH = range(13)
OD, INV = 0x10, 0x20


def fmt(nbits, lsb_first=1, parity=0, stop=0, start=0, rx_async=0, rx_pkt=0):
    return (nbits - 1) | lsb_first << 4 | parity << 5 | stop << 7 | start << 9 | rx_async << 10 | rx_pkt << 11


def tim0(cell, dout_t=0, samp_t=None):
    return (cell - 1) | dout_t << 5 | (cell // 2 if samp_t is None else samp_t) << 10


def tim1(cka_t=0, cki_t=0, ck_base=0, ck_en=0, stretch=0):
    return cka_t | cki_t << 5 | ck_base << 10 | ck_en << 11 | stretch << 12


def line(nrzi=0, stuff=0, diff=0, se0=0, arb=0, maj=0, resync=0, idle=1, auto_rx=0):
    return nrzi | stuff << 1 | diff << 4 | se0 << 5 | arb << 6 | maj << 7 | resync << 8 | idle << 9 | auto_rx << 10


class PE:
    """One chip on the bench."""

    def __init__(self, dut):
        self.dut = dut
        self._oe = 0
        self._val = 0xFF
        self._in = 0xF
        self._pull = 0xFF

    # ---- bench -------------------------------------------------------------------------
    async def start(self):
        d = self.dut
        d.ena.value = 1
        d.spi_sck.value, d.spi_cs_n.value, d.spi_mosi.value = 0, 1, 0
        d.ext_oe.value, d.ext_val.value, d.ext_in.value = 0, 0xFF, 0xF
        d.pull.value = self._pull
        d.rst_n.value = 0
        cocotb.start_soon(Clock(d.clk, T_PS, unit="ps").start())
        await ClockCycles(d.clk, 10)
        d.rst_n.value = 1
        await ClockCycles(d.clk, 10)
        return self

    async def us(self, t):
        await Timer(round(t * 1e6), unit="ps")

    def drive(self, pad, val):
        """Test side of a pad: 0 / 1 drives it, None releases it. PAD8-11: the input pin."""
        if pad >= 8:
            b = 1 << (pad - 8)
            self._in = self._in & ~b if val == 0 else self._in | b
            self.dut.ext_in.value = self._in
            return
        b = 1 << pad
        if val is None:
            self._oe &= ~b
        else:
            self._oe |= b
            self._val = self._val | b if val else self._val & ~b
        self.dut.ext_val.value = self._val
        self.dut.ext_oe.value = self._oe

    def pull(self, pad, up):
        """Board resistor of PAD0-7: up (default) or down."""
        b = 1 << pad
        self._pull = self._pull | b if up else self._pull & ~b
        self.dut.pull.value = self._pull

    def pad(self, n):
        """Handle of the wire of pad n (for edges); PAD8-11: the output pin."""
        return getattr(self.dut, f"p{n}")

    def level(self, n):
        """Level of pad n as 0 / 1; raises if it is X (drive conflict)."""
        return int(self.pad(n).value)

    # ---- host SPI ----------------------------------------------------------------------
    async def _xfer(self, words):
        d, half, rx = self.dut, Timer(BIT_T * T_PS, unit="ps"), []
        d.spi_cs_n.value = 0
        await half
        for w in words:
            r = 0
            for i in range(15, -1, -1):
                d.spi_mosi.value = (w >> i) & 1
                await half
                r = r << 1 | (1 if str(d.spi_miso.value) == "1" else 0)
                d.spi_sck.value = 1
                await half
                d.spi_sck.value = 0
            rx.append(r)
        await half
        d.spi_cs_n.value = 1
        await half
        assert rx[0] == 0x5045, f"SPI link check: got {rx[0]:04x}"
        return rx[1:]

    async def wr(self, addr, *words, inc=True):
        """Write words to consecutive addresses (inc) or all to one address."""
        await self._xfer([0x8000 | inc << 14 | addr, *words])

    async def rd(self, addr, n=None, inc=True):
        """Read one register (n = None) or a list of n words."""
        k = n or 1
        r = await self._xfer([inc << 14 | addr] + [1] * (k - 1) + [0])
        return r if n else r[0]

    async def push(self, *words):
        """Fill the transmit buffer. The chip drops these words while SUP_CTRL.GEN = 0 (before run())."""
        await self.wr(BUF_TXDATA, *words, inc=False)

    async def rx_count(self):
        return (await self.rd(BUF_STATUS)) >> 5 & 0x1F

    async def pop(self, n=None):
        return await self.rd(BUF_RXDATA, n, inc=False)

    async def drain(self):
        n = await self.rx_count()
        return await self.pop(n) if n else []

    # ---- set-up and run ------------------------------------------------------------------
    async def load(self, source, verify=True):
        """Assemble firmware/<source> and write it to program memory. Returns the label table."""
        path = REPO / "firmware" / source
        prog = peasm.assemble(path.read_text(), filename=str(path))
        words = list(prog.words)
        await self.wr(PROG, *words)
        if verify:
            assert await self.rd(PROG, len(words)) == words, "program memory read-back"
        return prog.symbols

    async def brg(self, r, ctrl=1):
        """Start the tick generator: one tick every r clocks (r odd)."""
        assert r & 1
        await self.wr(BRG_CTRL, 0)
        await self.wr(BRG_BAUD, (r - 1) // 2)
        await self.wr(BRG_CTRL, ctrl)

    async def pads(self, funcs, dat_in=15, aux_in=15, clk_in=15):
        """funcs: {pad number: function code}."""
        for p, f in funcs.items():
            await self.wr(PAD0 + p, f)
        await self.wr(IN_SEL, dat_in | aux_in << 4 | clk_in << 8)

    async def run(self, pc=0, x=None, y=None):
        await self.wr(SUP_CTRL, GEN)
        if x is not None:
            await self.wr(SUP_X, x)
        if y is not None:
            await self.wr(SUP_Y, y)
        await self.wr(SUP_START_PC, pc)
        await self.wr(IRQ_STATUS, 0xFFFF)
        await self.wr(SUP_CTRL, GEN | RUN)

    async def stop(self):
        await self.wr(SUP_CTRL, GEN)

    async def wait_irq(self, mask, timeout_us=2000):
        """Wait for the IRQ pin with the sources in mask enabled, clear them, return IRQ_STATUS."""
        await self.wr(IRQ_ENABLE, mask)
        if str(self.dut.irq.value) != "1":
            t = Timer(round(timeout_us * 1e6), unit="ps")
            if await First(RisingEdge(self.dut.irq), t) is t:
                st = await self.rd(IRQ_STATUS)
                raise AssertionError(f"no interrupt in {timeout_us} us, IRQ_STATUS={st:04x} "
                                     f"SUP_STATUS={await self.rd(SUP_STATUS):04x}")
        st = await self.rd(IRQ_STATUS)
        await self.wr(IRQ_STATUS, st & mask)
        return st


async def start(dut):
    return await PE(dut).start()
