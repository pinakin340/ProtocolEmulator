"""Protocols at the chip pins at 60 MHz: SPI controller, I2C controller, low-speed USB host.

The firmware is the existing firmware/*.pasm. Every bus model below is written independently of the RTL: it
watches the pad wires only and measures time from the pin edges, never from an internal signal.
"""
from bisect import bisect_right

import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, Timer, First, Event
from cocotb.utils import get_sim_time

import pe
from pe import *  # noqa: F401,F403

CLK_NS = 1000 / 60                        # the real clock period; the simulation clock is rounded to T_PS


def now():
    return get_sim_time(unit="ps")


def ns(ps):
    """Simulation picoseconds as real nanoseconds at exactly 60 MHz."""
    return ps / pe.T_PS * CLK_NS


def bits_lsb(v, n):
    return [(v >> i) & 1 for i in range(n)]


async def feed(p, *words):
    """Fill the TX FIFO. It only accepts words once GEN = 1, so set that first."""
    await p.wr(SUP_CTRL, GEN)
    await p.push(*words)


async def wait_halt(p, *models):
    """Wait for the engine to halt; if that fails, a failed bus model is the more useful error."""
    try:
        return await p.wait_irq(I_HALT)
    except AssertionError:
        for m in models:
            if m.done():
                m.result()
        raise


# ======================================================================================================
# SPI
# ======================================================================================================
SPI_R, SPI_CELL = 1, 12                    # 12 clocks per bit: SCLK 5 MHz
SPI_MISO_DELAY = 15_000                    # ps, clock to output of the target


class SpiTarget:
    """SPI target on CS0 (pad3), SCLK (pad2), MOSI (pad0), MISO (pad1). Mode = 2 * CPOL + CPHA."""

    def __init__(self, p, mode, nbits, lsb, resp):
        self.p, self.cpol, self.cpha = p, mode >> 1, mode & 1
        self.nbits, self.lsb, self.resp = nbits, lsb, resp
        self.mosi, self.t_lead, self.t_trail, self.errors = [], [], [], []
        self.n_s = self.n_d = self.word = 0

    def _idx(self, k):
        return k if self.lsb else self.nbits - 1 - k

    async def _set_miso(self, v):
        await Timer(SPI_MISO_DELAY, unit="ps")
        self.p.drive(1, v)

    def drive_next(self):
        w, k = divmod(self.n_d, self.nbits)
        self.n_d += 1
        v = (self.resp[w] >> self._idx(k)) & 1 if w < len(self.resp) else 0
        cocotb.start_soon(self._set_miso(v))

    def sample(self):
        k = self.n_s % self.nbits
        self.n_s += 1
        self.word |= self.p.level(0) << self._idx(k)
        if k == self.nbits - 1:
            self.mosi.append(self.word)
            self.word = 0

    async def run(self):
        p, csn, sclk = self.p, self.p.pad(3), self.p.pad(2)
        await FallingEdge(csn)
        self.idle_at_cs_fall = p.level(2)
        if self.cpha == 0:
            self.drive_next()              # first bit must be on MISO before the first SCLK edge
        expect = 1 - self.cpol             # the first edge is the leading one
        while True:
            e, c = sclk.value_change, RisingEdge(csn)
            if await First(e, c) is c:
                break
            lv = p.level(2)
            if lv != expect:
                self.errors.append(f"SCLK edge to {lv}, expected {expect}")
            expect = 1 - lv
            leading = lv == 1 - self.cpol
            (self.t_lead if leading else self.t_trail).append(now())
            if leading == (self.cpha == 0):
                self.sample()
            else:
                self.drive_next()
        self.idle_at_cs_rise = p.level(2)
        p.drive(1, None)
        return self


async def spi_setup(p, mode, nbits, lsb):
    cpol, cpha = mode >> 1, mode & 1
    half = SPI_CELL // 2
    f = fmt(nbits, lsb_first=lsb)
    await p.brg(SPI_R)
    await p.wr(FMT0, f, f, tim0(SPI_CELL, 0, half),
               tim1(cka_t=half if cpha == 0 else 0, cki_t=0 if cpha == 0 else half, ck_base=cpol, ck_en=1), line())
    await p.wr(CS_CFG, 0)
    await p.pads({0: DAT, 2: CLK, 3: CS0}, dat_in=1)
    await p.load("spi_master.pasm")


async def spi_case(dut, mode, nbits, lsb, tx, resp):
    p = await pe.start(dut)
    await spi_setup(p, mode, nbits, lsb)
    tgt = cocotb.start_soon(SpiTarget(p, mode, nbits, lsb, resp).run())
    await feed(p, *tx)
    await p.run(pc=16 if mode >> 1 else 0)
    await wait_halt(p, tgt)
    t = await tgt
    assert not t.errors, t.errors
    assert t.idle_at_cs_fall == mode >> 1, "SCLK is not at its idle level when CS goes active"
    assert t.idle_at_cs_rise == mode >> 1, "SCLK is not at its idle level when CS is released"
    assert t.mosi == tx, f"target saw {[hex(x) for x in t.mosi]}, chip sent {[hex(x) for x in tx]}"
    assert await p.drain() == resp, "chip received the wrong words"
    n = nbits * len(tx)
    assert len(t.t_lead) == len(t.t_trail) == n, f"{len(t.t_lead)} SCLK pulses, expected {n}"
    L, T = t.t_lead, t.t_trail
    inword = [i for i in range(n - 1) if (i + 1) % nbits]                 # pulse pairs inside one word
    per = [ns(L[i + 1] - L[i]) for i in inword]
    half = [ns(T[i] - L[i]) for i in range(n)] + [ns(L[i + 1] - T[i]) for i in inword]
    gaps = [ns(L[i + 1] - T[i]) for i in range(n - 1) if not (i + 1) % nbits]
    f_mhz = 1e3 / (sum(per) / len(per))
    dut._log.info(f"SPI mode {mode}: SCLK {f_mhz:.3f} MHz, half period {min(half):.1f} .. {max(half):.1f} ns, "
                  f"gap between words {min(gaps, default=0):.1f} .. {max(gaps, default=0):.1f} ns")
    assert 4.9 <= f_mhz <= 5.1, f"SCLK {f_mhz:.3f} MHz"
    assert all(abs(h - 100) <= CLK_NS for h in half), "SCLK high / low time is not half a bit"
    assert await p.rd(IRQ_STATUS) & (I_OVR | I_FAULT) == 0


TX8 = [0xA5, 0x3C, 0xFF, 0x00, 0x81]
RX8 = [0x5A, 0xC3, 0x00, 0xFF, 0x7E]


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def spi_mode0(dut):
    """SPI mode 0 (CPOL 0, CPHA 0), 8 bit MSB first, full duplex burst of five words at 5 MHz."""
    await spi_case(dut, 0, 8, 0, TX8, RX8)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def spi_mode1(dut):
    """SPI mode 1 (CPOL 0, CPHA 1), 8 bit MSB first, full duplex burst of five words at 5 MHz."""
    await spi_case(dut, 1, 8, 0, TX8, RX8)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def spi_mode2(dut):
    """SPI mode 2 (CPOL 1, CPHA 0), 8 bit MSB first, full duplex burst of five words at 5 MHz."""
    await spi_case(dut, 2, 8, 0, TX8, RX8)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def spi_mode3(dut):
    """SPI mode 3 (CPOL 1, CPHA 1), 8 bit MSB first, full duplex burst of five words at 5 MHz."""
    await spi_case(dut, 3, 8, 0, TX8, RX8)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def spi_16bit_lsb_first(dut):
    """SPI mode 1, 16 bit words LSB first, full duplex, both directions checked."""
    await spi_case(dut, 1, 16, 1, [0x1234, 0x8001, 0xBEEF], [0xA55A, 0x0F0F, 0x7FFE])


# ======================================================================================================
# I2C
# ======================================================================================================
I2C_R, I2C_CELL = 15, 10                   # 150 clocks per bit: 400 kHz
I2C_DOUT, I2C_SAMP = 2, 8                  # SDA changes 2 ticks after the SCL fall, sampled in the high phase
I2C_CKA = 6                                # SCL low for 6 of 10 ticks: 1.5 us low, 1.0 us high
T_LOW, T_HIGH, T_SU_DAT, T_HD_STA, T_SU_STO, T_BUF = 1300, 600, 100, 600, 600, 1300     # ns, fast mode
I2C_SDA_DELAY = 300_000                    # ps, the target changes SDA this long after the SCL fall


class I2CTarget:
    """I2C target at 7 bit address addr7 on SDA = pad0, SCL = pad1. Sees only the wires.

    A write is a pointer byte and then data; a read returns the bytes from the pointer. stretch maps
    (bytes done, bits done) at an SCL fall to the time in ps the target holds SCL low.
    """

    def __init__(self, p, addr7=0x50, mem=None, ptr=0, stretch=None):
        self.p, self.addr7, self.ptr = p, addr7, ptr
        self.mem = list(mem) if mem else [0] * 256
        self.stretch = stretch or {}
        self.events, self.errors, self.stopped = [], [], False
        self.rises, self.falls, self.stretched, self.releases = [], [], [], []
        self.in_txn = False
        self.nbits = self.nbytes = self.byte = 0
        self.t_sda = self.t_start = self.t_stop = self.t_rise = None
        self.tx_active = self.ack_next = False
        self.state = "idle"

    def err(self, msg):
        self.errors.append(f"{ns(now()) / 1000:.3f} us: {msg}")

    async def _drive(self, pad, v, delay):
        await Timer(delay, unit="ps")
        self.p.drive(pad, v)

    async def _stretch(self, hold):
        await Timer(50_000, unit="ps")
        self.p.drive(1, 0)
        self.stretched.append(hold)
        await Timer(hold, unit="ps")
        self.p.drive(1, None)
        self.releases.append(now())

    def sda(self, v):
        """Pull SDA low (0) or release it (1), shortly after now."""
        cocotb.start_soon(self._drive(0, None if v else 0, I2C_SDA_DELAY))

    async def run(self):
        p = self.p
        sda, scl = p.level(0), p.level(1)
        while True:
            await First(p.pad(0).value_change, p.pad(1).value_change)
            if self.stopped:
                return
            await Timer(1, unit="ps")          # both wires have settled; simultaneous edges are seen together
            a, c, t = p.level(0), p.level(1), now()
            if a != sda and c != scl:
                self.err("SDA and SCL changed together")
            if c != scl:
                (self.on_rise if c else self.on_fall)(t, a)
            if a != sda:
                self.on_sda(t, a, c)
            sda, scl = a, c

    def on_sda(self, t, a, scl):
        if scl == 0:
            self.t_sda = t                     # data change while SCL is low
            return
        if self.nbits not in (0, 1):
            self.err(f"{'START' if a == 0 else 'STOP'} inside a byte (after {self.nbits} bits)")
        if a == 0:                             # START
            if self.t_stop is not None and ns(t - self.t_stop) < T_BUF:
                self.err(f"bus free time {ns(t - self.t_stop):.0f} ns")
            if self.t_rise is not None and self.in_txn and ns(t - self.t_rise) < T_HD_STA:
                self.err(f"repeated START set-up {ns(t - self.t_rise):.0f} ns")
            self.events.append("S")
            self.in_txn, self.state, self.t_start = True, "addr", t
            self.nbits = self.nbytes = self.byte = 0
            self.tx_active = False
        else:                                  # STOP
            if self.t_rise is not None and ns(t - self.t_rise) < T_SU_STO:
                self.err(f"STOP set-up {ns(t - self.t_rise):.0f} ns")
            self.events.append("P")
            self.in_txn, self.state, self.t_stop = False, "idle", t
            self.nbits = 0
            self.tx_active = False
            self.sda(1)

    def on_rise(self, t, a):
        self.rises.append(t)
        self.t_rise = t
        if self.t_sda is not None and ns(t - self.t_sda) < T_SU_DAT:
            self.err(f"SDA set-up {ns(t - self.t_sda):.0f} ns before SCL rise")
        if not self.in_txn:
            return
        if self.nbits < 8:
            self.byte = self.byte << 1 | a
            self.nbits += 1
            if self.nbits == 8:
                self.ack_next = self.decide()
            return
        self.nbits = 0                         # the acknowledge clock
        self.nbytes += 1
        name = {"addr": "A", "wptr": "W", "wdata": "W", "rdata": "R"}.get(self.state)
        if name:
            self.events.append(f"{name}{self.byte:02X}:{'NACK' if a else 'ACK'}")
        if self.state == "addr":
            self.state = "ignore" if not self.matched else ("rdata" if self.rw else "wptr")
            self.tx_active = self.matched and self.rw == 1
        elif self.state == "wptr":
            self.ptr, self.state = self.byte, "wdata"
        elif self.state == "wdata":
            self.mem[self.ptr] = self.byte
            self.ptr = (self.ptr + 1) & 0xFF
        elif self.state == "rdata" and a == 1:
            self.tx_active, self.state = False, "ignore"
        self.byte = 0

    def decide(self):
        """After 8 bits: does the target acknowledge?"""
        if self.state == "addr":
            self.matched = (self.byte >> 1) == self.addr7
            self.rw = self.byte & 1
            return self.matched
        return self.state in ("wptr", "wdata")

    def on_fall(self, t, a):
        self.falls.append(t)
        if self.t_start is not None and self.in_txn and len(self.events) and self.events[-1] == "S" \
                and ns(t - self.t_start) < T_HD_STA:
            self.err(f"START hold {ns(t - self.t_start):.0f} ns")
        if not self.in_txn:
            return
        hold = self.stretch.get((self.nbytes, self.nbits))
        if hold:
            cocotb.start_soon(self._stretch(hold))
        if self.nbits == 8:
            self.sda(0 if self.ack_next else 1)    # acknowledge, or release SDA for the master's acknowledge
            self.ack_next = False
        elif self.tx_active:
            if self.nbits == 0:
                self.cur = self.mem[self.ptr]
                self.ptr = (self.ptr + 1) & 0xFF
            self.sda((self.cur >> (7 - self.nbits)) & 1)
        else:
            self.sda(1)

    def scl_stats(self):
        """Low times, high times and periods of the SCL pulses in ns."""
        lows = [ns(r - max(f for f in self.falls if f < r)) for r in self.rises if any(f < r for f in self.falls)]
        highs = [ns(f - max(r for r in self.rises if r < f)) for f in self.falls if any(r < f for r in self.rises)]
        per = [ns(b - a) for a, b in zip(self.rises, self.rises[1:])]
        after = [ns(b - a) for a, b in zip(self.rises, self.rises[1:])
                 if any(0 <= a - rel < 200_000 for rel in self.releases)]    # the pulse that starts at a stretch release
        return lows, highs, per, after


async def no_high_drive(dut, bad, stop):
    """The chip may only pull SDA / SCL low: uio_oe & uio_out must never both be 1 on pad0 / pad1."""
    while not stop:
        await First(dut.uio_oe.value_change, dut.uio_out.value_change)
        try:
            if int(dut.uio_oe.value) & int(dut.uio_out.value) & 3:
                bad.append(f"{ns(now()) / 1000:.3f} us: chip drives an I2C line high")
        except ValueError:
            bad.append(f"{ns(now()) / 1000:.3f} us: X on pad drive")


async def i2c_setup(p, cka=I2C_CKA, stretch=1):
    f = fmt(8, lsb_first=0)
    await p.brg(I2C_R)
    await p.wr(FMT0, f, f, tim0(I2C_CELL, I2C_DOUT, I2C_SAMP), tim1(cka_t=cka, ck_en=1, stretch=stretch),
               line(arb=1, idle=0))
    await p.pads({0: DAT | OD, 1: CLK | OD}, dat_in=0, clk_in=1)
    await p.load("i2c_master.pasm")


async def i2c_run(dut, p, tgt, pc, adr, y, tx=()):
    """Run one firmware entry with the target model watching; returns IRQ_STATUS."""
    bad, stop = [], []
    cocotb.start_soon(no_high_drive(dut, bad, stop))
    model = cocotb.start_soon(tgt.run())
    await p.wr(ADR, adr)
    if tx:
        await feed(p, *tx)
    await p.run(pc=pc, y=y)
    st = await wait_halt(p, model)
    await p.us(10)
    stop.append(1)
    tgt.stopped = True
    assert not bad, bad
    assert not tgt.errors, tgt.errors
    assert p.level(0) == 1 and p.level(1) == 1, "bus not idle at the end"
    return st


def i2c_timing(dut, tgt):
    lows, highs, per, after = tgt.scl_stats()
    run = [x for x in per if x < 3000 and x not in after]
    f_khz = 1e6 / (sum(run) / len(run))
    dut._log.info(f"I2C SCL {f_khz:.1f} kHz, low >= {min(lows):.0f} ns, high >= {min(highs):.0f} ns, "
                  f"shortest period {min(per):.0f} ns, {len(tgt.rises)} clocks, after a stretch: {after}")
    per = [x for x in per if x not in after]      # a stretched clock is not a clock at the nominal rate
    assert min(lows) >= T_LOW, f"SCL low time {min(lows):.0f} ns < {T_LOW}"
    assert min(highs) >= T_HIGH, f"SCL high time {min(highs):.0f} ns < {T_HIGH}"
    assert min(per) >= 2500, f"SCL period {min(per):.0f} ns: faster than 400 kHz"
    assert 380 <= f_khz <= 400, f"SCL {f_khz:.1f} kHz"


def pattern_mem():
    return [(i * 7 + 3) & 0xFF for i in range(256)]


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def i2c_write(dut):
    """I2C write of a pointer and three bytes at 400 kHz; target memory, ACKs, bus rules and SCL timing checked."""
    p = await pe.start(dut)
    await i2c_setup(p)
    tgt = I2CTarget(p, 0x50)
    st = await i2c_run(dut, p, tgt, pc=0, adr=0x50 << 1, y=3, tx=[0x20, 0x11, 0x22, 0x33])
    assert st & I_E1 and not st & (I_E0 | I_E2), f"IRQ_STATUS {st:04x}"
    assert tgt.events == ["S", "AA0:ACK", "W20:ACK", "W11:ACK", "W22:ACK", "W33:ACK", "P"], tgt.events
    assert tgt.mem[0x20:0x23] == [0x11, 0x22, 0x33]
    assert tgt.mem[0x23] == 0 and tgt.mem[0x1F] == 0
    i2c_timing(dut, tgt)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def i2c_read(dut):
    """I2C read of four bytes: target data arrives in the RX FIFO, last byte NACKed, STOP follows."""
    p = await pe.start(dut)
    await i2c_setup(p)
    mem = pattern_mem()
    tgt = I2CTarget(p, 0x50, mem, ptr=0x40)
    st = await i2c_run(dut, p, tgt, pc=1, adr=0x50 << 1 | 1, y=3)
    assert st & I_E1 and not st & (I_E0 | I_E2), f"IRQ_STATUS {st:04x}"
    want = mem[0x40:0x44]
    assert tgt.events == ["S", "AA1:ACK"] + [f"R{b:02X}:{'NACK' if i == 3 else 'ACK'}" for i, b in enumerate(want)] \
        + ["P"], tgt.events
    assert await p.drain() == want
    i2c_timing(dut, tgt)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def i2c_write_pointer_repeated_start_read(dut):
    """I2C write pointer, repeated START, read three bytes, with no STOP in between."""
    p = await pe.start(dut)
    await i2c_setup(p)
    mem = pattern_mem()
    tgt = I2CTarget(p, 0x50, mem)
    st = await i2c_run(dut, p, tgt, pc=2, adr=0x50 << 1, y=2, tx=[0x30, 0x50 << 1 | 1])
    assert st & I_E1 and not st & (I_E0 | I_E2), f"IRQ_STATUS {st:04x}"
    want = mem[0x30:0x33]
    assert tgt.events == ["S", "AA0:ACK", "W30:ACK", "S", "AA1:ACK", f"R{want[0]:02X}:ACK", f"R{want[1]:02X}:ACK",
                          f"R{want[2]:02X}:NACK", "P"], tgt.events
    assert await p.drain() == want
    i2c_timing(dut, tgt)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def i2c_nack_wrong_address(dut):
    """I2C write to an address nobody has: the chip sees NACK, stops the transaction and releases the bus."""
    p = await pe.start(dut)
    await i2c_setup(p)
    tgt = I2CTarget(p, 0x50)
    st = await i2c_run(dut, p, tgt, pc=0, adr=0x51 << 1, y=2, tx=[0x10, 0xAA, 0xBB])
    assert st & I_E0 and not st & (I_E1 | I_E2), f"IRQ_STATUS {st:04x}"
    assert tgt.events == ["S", "AA2:NACK", "P"], tgt.events      # nobody acknowledged, the chip stopped
    assert tgt.mem == [0] * 256, "data reached a target that was not addressed"
    assert await p.rx_count() == 0


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def i2c_clock_stretching(dut):
    """The target holds SCL low (6 us before an ACK, 5 us inside a byte): the chip waits and still meets the timing."""
    p = await pe.start(dut)
    await i2c_setup(p)
    tgt = I2CTarget(p, 0x50, stretch={(0, 8): 6_000_000, (2, 3): 5_000_000})
    st = await i2c_run(dut, p, tgt, pc=0, adr=0x50 << 1, y=2, tx=[0x08, 0xC3, 0x3C])
    assert st & I_E1 and not st & (I_E0 | I_E2), f"IRQ_STATUS {st:04x}"
    assert tgt.stretched == [6_000_000, 5_000_000], tgt.stretched
    assert tgt.mem[0x08:0x0A] == [0xC3, 0x3C]
    lows = tgt.scl_stats()[0]
    assert max(lows) >= 5900, f"longest SCL low {max(lows):.0f} ns: the stretch was not honoured"
    i2c_timing(dut, tgt)
    mem = pattern_mem()                        # the same again for a read, which stretches inside the first byte
    tgt2 = I2CTarget(p, 0x50, mem, ptr=0x60, stretch={(1, 5): 5_000_000, (2, 0): 4_000_000})
    st = await i2c_run(dut, p, tgt2, pc=1, adr=0x50 << 1 | 1, y=2)
    assert st & I_E1 and not st & (I_E0 | I_E2), f"IRQ_STATUS {st:04x}"
    assert await p.drain() == mem[0x60:0x63]
    i2c_timing(dut, tgt2)


# ======================================================================================================
# USB low speed
# ======================================================================================================
USB_BIT_PS = round(1e12 / 1.5e6)
USB_BIT_NS = 1e3 / 1.5
J, K, SE0 = (1, 0), (0, 1), (0, 0)         # (D-, D+)
PID_OUT, PID_IN, PID_SETUP, PID_DATA0, PID_DATA1, PID_ACK = 0xE1, 0x69, 0x2D, 0xC3, 0x4B, 0xD2


def crc5(bits):
    c = 0x1F
    for b in bits:
        fb = ((c >> 4) & 1) ^ b
        c = (c << 1) & 0x1F
        if fb:
            c ^= 0x05
    return c ^ 0x1F


def crc16(data):
    c = 0xFFFF
    for byte in data:
        for i in range(8):
            fb = (c & 1) ^ ((byte >> i) & 1)
            c >>= 1
            if fb:
                c ^= 0xA001
    return c ^ 0xFFFF


def token_body(addr, endp):
    b = bits_lsb(addr | endp << 7, 11)
    return b + [(crc5(b) >> (4 - i)) & 1 for i in range(5)]


def data_body(payload, crc=None):
    crc = crc16(payload) if crc is None else crc
    return [b for x in payload for b in bits_lsb(x, 8)] + bits_lsb(crc, 16)


async def usb_send(p, pid, body):
    """Device side: SYNC, PID, body as NRZI with bit stuffing at 1.5 Mb/s, EOP, then release."""
    raw, ones = [], 0
    for b in bits_lsb(0x80, 8) + bits_lsb(pid, 8) + body:
        raw.append(b)
        ones = ones + 1 if b else 0
        if ones == 6:
            raw.append(0)
            ones = 0
    s = J
    for b in raw:
        if b == 0:
            s = K if s == J else J
        p.drive(0, s[0])
        p.drive(1, s[1])
        await Timer(USB_BIT_PS, unit="ps")
    p.drive(0, 0)
    p.drive(1, 0)
    await Timer(2 * USB_BIT_PS, unit="ps")
    p.drive(0, 1)
    p.drive(1, 0)
    await Timer(USB_BIT_PS, unit="ps")
    p.drive(0, None)
    p.drive(1, None)


def usb_decode(tr):
    """tr = [(t_ps, state)] from the first non-J state to the J after the SE0. Independent NRZI / stuffing decoder."""
    r = {"err": []}
    err = r["err"]
    states = [s for _, s in tr]
    if tr[0][1] != "K":
        err.append("packet does not start with K")
    if "0" not in states:
        err.append("no SE0")
        return r
    i0 = states.index("0")
    if i0 + 1 >= len(tr) or tr[i0 + 1][1] != "J":
        err.append("SE0 is not followed by J")
        return r
    pre = tr[:i0]
    ts = [t for t, _ in pre]
    if len(ts) < 7:
        err.append("fewer than 6 SYNC edges")
        return r
    T = (ts[6] - ts[0]) / 6                    # bit time from the six SYNC transitions
    r["T_ps"] = T
    r["se0_ps"] = tr[i0 + 1][0] - tr[i0][0]
    err += [f"state {s} inside the packet" for _, s in pre if s not in "JK"]
    for t in ts:
        x = (t - ts[0]) / T
        if abs(x - round(x)) > 0.05:
            err.append(f"edge at {x:.3f} bit times is off the bit grid")
    r["se0_start"] = (tr[i0][0] - ts[0]) / T      # in bit times; a whole number if the last bit is exactly one bit long
    raw, prev = [], "J"
    for n in range(round(r["se0_start"])):
        s = pre[bisect_right(ts, ts[0] + (n + 0.5) * T) - 1][1]
        raw.append(1 if s == prev else 0)
        prev = s
    bits, ones, nstuff = [], 0, 0
    for b in raw:
        if ones == 6:
            if b != 0:
                err.append("stuffing violation: seventh 1")
            ones, nstuff = 0, nstuff + 1
            continue
        bits.append(b)
        ones = ones + 1 if b else 0
    r["bits"], r["nstuff"] = bits, nstuff
    if bits[:8] != bits_lsb(0x80, 8):
        err.append(f"bad SYNC {bits[:8]}")
    return r


class UsbMon:
    """Records every change of D- (pad0) / D+ (pad1) with its time and decodes each packet at its EOP."""

    def __init__(self, p):
        self.p, self.trace, self.pkts, self.ev, self.mark = p, [], [], Event(), 0
        self._add(now(), self.state())
        cocotb.start_soon(self._run())

    def state(self):
        v = (str(self.p.pad(0).value), str(self.p.pad(1).value))
        return {("1", "0"): "J", ("0", "1"): "K", ("0", "0"): "0", ("1", "1"): "1"}.get(v, "?")

    def _add(self, t, s):
        if self.trace and self.trace[-1][0] == t:
            self.trace.pop()
        if not self.trace or self.trace[-1][1] != s:
            self.trace.append((t, s))

    async def _run(self):
        p = self.p
        while True:
            await First(p.pad(0).value_change, p.pad(1).value_change)
            t = now()
            await Timer(1, unit="ps")
            before = self.trace[-1][1]
            self._add(t, self.state())
            if before == "0" and self.trace[-1][1] == "J":
                i = next(i for i in range(self.mark, len(self.trace)) if self.trace[i][1] != "J")
                self.pkts.append(usb_decode(self.trace[i:]))
                self.mark = len(self.trace)
                self.ev.set()

    async def packet(self, n):
        while len(self.pkts) <= n:
            self.ev.clear()
            await self.ev.wait()
        return self.pkts[n]


async def usb_setup(p):
    p.pull(1, 0)                               # D+ pulled down by the host, D- pulled up by the low-speed device
    await p.brg(5)
    await p.wr(FMT0, fmt(8, lsb_first=1, rx_async=1, rx_pkt=1))
    await p.wr(TIM0, tim0(8, 0, 4))
    await p.wr(LINE, line(nrzi=1, stuff=6, diff=1, se0=1, resync=1, idle=1))
    await p.wr(RX_TMO, 80)
    await p.pads({0: DAT, 1: AUX}, dat_in=0, aux_in=1)
    await p.load("usb_fw.pasm")
    await p.us(2)


def check_packet(pk, pid, body, name):
    assert not pk["err"], f"{name}: {pk['err']}"
    t_ns = ns(pk["T_ps"])
    se0 = ns(pk["se0_ps"])
    assert abs(t_ns / USB_BIT_NS - 1) <= 0.015, f"{name}: bit time {t_ns:.1f} ns, {USB_BIT_NS:.1f} nominal"
    assert 1250 <= se0 <= 1500, f"{name}: EOP SE0 {se0:.1f} ns, low speed needs 1250 .. 1500 ns (2 bit times)"
    assert pk["bits"][8:] == bits_lsb(pid, 8) + body, f"{name}: packet content {pk['bits'][8:]}"
    assert pid >> 4 == ~pid & 15, "test PID byte"
    print(f"PKT {name}: bit {t_ns:.1f} ns, SE0 {se0:.1f} ns, SE0 starts at {pk['se0_start']:.3f} bit times, stuffed {pk['nstuff']}")
    return t_ns, se0


async def usb_reply(p, mon, n, pid, body):
    """Device: answer host packet number n 2 bit times after its EOP."""
    await mon.packet(n)
    await Timer(2 * USB_BIT_PS, unit="ps")
    assert int(p.dut.uio_oe.value) & 3 == 0, "chip still drives D- / D+ 2 bit times after its EOP"
    await usb_send(p, pid, body)


async def usb_out_case(dut, tok, datapid, payload):
    p = await pe.start(dut)
    await usb_setup(p)
    mon = UsbMon(p)
    addr, endp = 0x15, 0xA
    await feed(p, tok, addr | endp << 7)
    await p.wr(ADR, 0)
    await p.run(pc=0x00)
    await wait_halt(p)
    t_ns, se0 = check_packet(await mon.packet(0), tok, token_body(addr, endp), "token")
    ack = cocotb.start_soon(usb_reply(p, mon, 1, PID_ACK, []))
    await feed(p, datapid, *payload)
    await p.wr(ADR, 2)
    await p.run(pc=0x10, x=len(payload))
    st = await wait_halt(p, ack)
    await ack
    check_packet(await mon.packet(1), datapid, data_body(payload), "data")
    assert mon.pkts[1]["nstuff"] > 0, "the payload was meant to force bit stuffing"
    check_packet(await mon.packet(2), PID_ACK, [], "ack (model's own packet, through the decoder)")
    assert st & I_E0 and not st & (I_E1 | I_E2 | I_E3 | I_CRC | I_STF), f"IRQ_STATUS {st:04x}"
    assert await p.drain() == [PID_ACK]
    assert await p.rd(SUP_X) == 0x80
    dut._log.info(f"USB bit {t_ns:.1f} ns, EOP SE0 {se0:.1f} ns, {mon.pkts[1]['nstuff']} stuffed bits in the data packet")


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def usb_setup_data0_ack(dut):
    """USB host: SETUP token, DATA0 with stuffed bits, device ACK; NRZI, stuffing, CRC5, CRC16, EOP decoded."""
    await usb_out_case(dut, PID_SETUP, PID_DATA0, [0xFF, 0xFF, 0x00, 0xFE, 0x7F, 0x01])


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def usb_out_data1_ack(dut):
    """USB host: OUT token, DATA1 with stuffed bits, device ACK."""
    await usb_out_case(dut, PID_OUT, PID_DATA1, [0x80, 0xFF, 0xFF, 0x3F])


async def usb_in_case(dut, crc_flip):
    p = await pe.start(dut)
    await usb_setup(p)
    mon = UsbMon(p)
    addr, endp = 0x2A, 0x5
    payload = [0xFF, 0x3F, 0x80, 0xA5]
    body = data_body(payload, crc16(payload) ^ crc_flip)
    dev = cocotb.start_soon(usb_reply(p, mon, 0, PID_DATA1, body))
    await feed(p, PID_IN, addr | endp << 7)
    await p.wr(ADR, 1)
    await p.run(pc=0x00)
    st = await wait_halt(p, dev)
    await dev
    t_ns, se0 = check_packet(await mon.packet(0), PID_IN, token_body(addr, endp), "IN token")
    check_packet(await mon.packet(1), PID_DATA1, body, "device data (through the decoder)")
    assert mon.pkts[1]["nstuff"] > 0
    assert not st & (I_E2 | I_E3 | I_FAULT | I_OVR), f"IRQ_STATUS {st:04x}"
    crc = crc16(payload) ^ crc_flip            # the chip keeps the CRC bytes it received, good or bad
    assert await p.drain() == [PID_DATA1] + payload + [crc & 0xFF, crc >> 8]
    return st, p


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def usb_in_data1_good_crc(dut):
    """USB host: IN token, device sends DATA1 with a good CRC16 and stuffed bits; the chip flags it good."""
    st, p = await usb_in_case(dut, 0)
    assert st & I_E0 and not st & (I_E1 | I_CRC), f"IRQ_STATUS {st:04x}"
    assert await p.rd(SUP_X) == 0x80


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def usb_in_data1_bad_crc(dut):
    """USB host: IN token, device sends DATA1 with a corrupted CRC16; the chip flags it bad."""
    st, p = await usb_in_case(dut, 0x0100)
    assert st & I_E1 and st & I_CRC and not st & I_E0, f"IRQ_STATUS {st:04x}"
