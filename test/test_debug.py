"""Debug ports by firmware only: JTAG (IEEE 1149.1) and ARM SWD, against independent target models."""
import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, Edge, Timer
from cocotb.utils import get_sim_time

import pe
from pe import *  # noqa: F401,F403

TCD_NS = 15              # target output delay after the clock edge that moves its pin
MIN_MHZ = 2.0

# ---- common helpers ---------------------------------------------------------------------------


def mask(n):
    return (1 << n) - 1


def rate_mhz(rises):
    """Clock rate inside bursts: median distance of consecutive rising edges closer than 1 us."""
    d = sorted(b - a for a, b in zip(rises, rises[1:]) if b - a < 1_000_000)
    assert d, "no clock burst seen"
    return 1e6 / d[len(d) // 2]


class Pins:
    """Reads pads of the chip; a pad that is X (drive conflict) is an error."""

    def __init__(self, p):
        self.p = p
        self.errors = []

    def read(self, pad, what):
        try:
            return self.p.level(pad)
        except ValueError:
            self.errors.append(f"{get_sim_time('ns'):.0f} ns: pad {pad} ({what}) is X: drive conflict")
            return 1

    async def conflict_watch(self, pad, what):
        while True:
            await Edge(self.p.pad(pad))
            if str(self.p.pad(pad).value) not in ("0", "1"):
                self.errors.append(f"{get_sim_time('ns'):.0f} ns: pad {pad} ({what}) is {self.p.pad(pad).value}")


# ---- JTAG target: IEEE 1149.1 TAP -----------------------------------------------------------------

TAP_NEXT = {    # state: (next on TMS = 0, next on TMS = 1)
    "TLR": ("RTI", "TLR"), "RTI": ("RTI", "SelDR"),
    "SelDR": ("CapDR", "SelIR"), "CapDR": ("ShDR", "Ex1DR"), "ShDR": ("ShDR", "Ex1DR"),
    "Ex1DR": ("PauDR", "UpDR"), "PauDR": ("PauDR", "Ex2DR"), "Ex2DR": ("ShDR", "UpDR"), "UpDR": ("RTI", "SelDR"),
    "SelIR": ("CapIR", "TLR"), "CapIR": ("ShIR", "Ex1IR"), "ShIR": ("ShIR", "Ex1IR"),
    "Ex1IR": ("PauIR", "UpIR"), "PauIR": ("PauIR", "Ex2IR"), "Ex2IR": ("ShIR", "UpIR"), "UpIR": ("RTI", "SelDR"),
}
IDCODE_VAL = 0x4BA00477
I_IDCODE, I_USER = 0b0010, 0b0100            # BYPASS is all ones


class JtagTarget(Pins):
    """TAP with IDCODE, BYPASS and one 32 bit read / write register. Samples TMS / TDI on TCK rise, TDO changes
    after TCK fall and is released outside the shift states. IR capture loads 01 in the two low bits."""

    def __init__(self, p, ir_len=4, tck=0, tms=1, tdi=2, tdo=3, state="PauDR"):
        super().__init__(p)
        self.ir_len, self.tck, self.tms, self.tdi, self.tdo = ir_len, tck, tms, tdi, tdo
        self.state, self.ir, self.sr, self.sr_len = state, mask(ir_len), 0, 1     # unknown state at power up
        self.user = 0xA5A50001
        self.rises, self.last_tms, self.last_rise = [], None, None
        self.states = []

    def dr(self):
        """(length, captured value) of the register selected by IR."""
        if self.ir == I_IDCODE:
            return 32, IDCODE_VAL
        if self.ir == I_USER:
            return 32, self.user
        return 1, 0                           # BYPASS (also every unknown code)

    async def run(self):
        for pad, what in ((self.tck, "TCK"), (self.tms, "TMS"), (self.tdi, "TDI")):
            cocotb.start_soon(self.conflict_watch(pad, what))
        cocotb.start_soon(self.fall())
        cocotb.start_soon(self.tms_watch())
        while True:
            await RisingEdge(self.p.pad(self.tck))
            now = get_sim_time("ps")
            self.rises.append(now)
            self.last_rise = now
            tms, tdi = self.read(self.tms, "TMS"), self.read(self.tdi, "TDI")
            if self.last_tms is not None and now - self.last_tms < 20_000:
                self.errors.append("TMS setup time before TCK rise < 20 ns")
            s = self.state
            if s == "CapDR":
                self.sr_len, self.sr = self.dr()
            elif s == "CapIR":
                self.sr_len, self.sr = self.ir_len, 0b01
            elif s in ("ShDR", "ShIR"):
                self.sr = self.sr >> 1 | tdi << (self.sr_len - 1)
            self.state = TAP_NEXT[s][tms]
            self.states.append(self.state)
            if self.state == "UpIR":
                self.ir = self.sr
            elif self.state == "UpDR" and self.ir == I_USER:
                self.user = self.sr
            elif self.state == "TLR":
                self.ir = I_IDCODE

    async def fall(self):
        while True:
            await FallingEdge(self.p.pad(self.tck))
            await Timer(TCD_NS, unit="ns")
            self.p.drive(self.tdo, self.sr & 1 if self.state in ("ShDR", "ShIR") else None)

    async def tms_watch(self):
        """TMS must change only while TCK is low and not right after a rise (hold)."""
        while True:
            await Edge(self.p.pad(self.tms))
            now = get_sim_time("ps")
            self.last_tms = now
            if str(self.p.pad(self.tck).value) != "0":
                self.errors.append("TMS changed while TCK high")
            elif self.last_rise is not None and now - self.last_rise < 20_000:
                self.errors.append("TMS hold time after TCK rise < 20 ns")


async def jtag_bench(dut, ir_len=4):
    """Chip with jtag.pasm, pads and timing as in the header of firmware/jtag.pasm, and the TAP model."""
    p = await pe.start(dut)
    tap = JtagTarget(p, ir_len)
    cocotb.start_soon(tap.run())
    await p.brg(1)
    await p.wr(FMT0, fmt(16), fmt(ir_len - 1), tim0(16, 0, 10), tim1(cka_t=8, ck_en=1), line())
    await p.pads({0: CLK, 1: AUX, 2: DAT}, dat_in=3)
    await p.load("jtag.pasm")
    return p, tap


async def jtag_run(p, pc, words=()):
    """Run one entry point with the TX FIFO words, return the RX FIFO words."""
    await p.run(pc)
    if words:
        await p.push(*words)
    st = await p.wait_irq(I_E0)
    assert not st & (I_FAULT | I_OVR), f"IRQ_STATUS {st:04x}"
    return await p.drain()


def split(v, nbits):
    """Value to the FIFO words of a scan: the low nbits-1 bits (at most 16), then the top bit."""
    return [v & mask(nbits - 1) & 0xFFFF, v >> (nbits - 1)] if nbits <= 17 else \
           [v & 0xFFFF, v >> 16 & 0x7FFF, v >> 31]


def join(words, nbits):
    if nbits <= 17:
        return words[0] | words[1] << (nbits - 1)
    return words[0] | words[1] << 16 | words[2] << 31


def jtag_ok(tap):
    assert not tap.errors, tap.errors


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def jtag_idcode(dut):
    """TAP reset from an unknown state, then the IDCODE register is shifted out (32 bits)."""
    p, tap = await jtag_bench(dut)
    assert tap.state == "PauDR"
    rx = await jtag_run(p, 0)
    assert len(rx) == 3, rx
    assert join(rx, 32) == IDCODE_VAL, f"{join(rx, 32):08x}"
    assert tap.state == "RTI" and tap.ir == I_IDCODE
    assert "TLR" in tap.states, "the TAP never reached Test-Logic-Reset"
    mhz = rate_mhz(tap.rises)
    dut._log.info(f"TCK {mhz:.2f} MHz")
    assert mhz >= MIN_MHZ
    jtag_ok(tap)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def jtag_reset_only(dut):
    """Entry 3 resets the TAP and leaves it idle; IDCODE is selected after the reset."""
    p, tap = await jtag_bench(dut)
    tap.ir = I_USER
    assert await jtag_run(p, 3) == []
    assert tap.state == "RTI" and tap.ir == I_IDCODE and tap.states.count("TLR") >= 1
    jtag_ok(tap)


async def ir_dr_write_read(dut, ir_len):
    p, tap = await jtag_bench(dut, ir_len)
    await jtag_run(p, 3)
    a, b = 0xCAFEF00D, 0x13572468
    rx = await jtag_run(p, 1, split(I_USER, ir_len) + split(a, 32))
    cap = join(rx[:2], ir_len)
    assert cap & 3 == 0b01, f"IR capture {cap:b}: the two low bits must be 01"
    assert tap.ir == I_USER, f"IR {tap.ir:b}"
    assert join(rx[2:], 32) == 0xA5A50001, "the old register content must be shifted out"
    assert tap.user == a and tap.state == "RTI"
    rx = await jtag_run(p, 2, split(b, 32))             # IR stays: read back the first value, write the second
    assert join(rx, 32) == a, f"{join(rx, 32):08x}"
    assert tap.user == b
    rx = await jtag_run(p, 2, split(0, 32))
    assert join(rx, 32) == b
    mhz = rate_mhz(tap.rises)
    dut._log.info(f"IR {ir_len} bits, TCK {mhz:.2f} MHz")
    assert mhz >= MIN_MHZ
    jtag_ok(tap)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def jtag_ir_dr_write_read_ir4(dut):
    """4 bit IR: select the user register, write it, read it back in later scans."""
    await ir_dr_write_read(dut, 4)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def jtag_ir_dr_write_read_ir5(dut):
    """5 bit IR: the same sequence, the IR scan length follows FMT1 only."""
    await ir_dr_write_read(dut, 5)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def jtag_bypass_one_bit_delay(dut):
    """IR = BYPASS (all ones): TDO is TDI delayed by one bit, the first bit is the captured 0."""
    p, tap = await jtag_bench(dut, 5)
    await jtag_run(p, 3)
    d = 0xA5C30F96
    rx = await jtag_run(p, 1, split(mask(5), 5) + split(d, 32))
    assert tap.ir == mask(5)
    assert join(rx[2:], 32) == (d << 1) & 0xFFFFFFFF, f"{join(rx[2:], 32):08x}"
    jtag_ok(tap)


# ---- SWD target: ARM debug port ---------------------------------------------------------------------

OK, WAIT, FAULT = 1, 2, 4
DPIDR_VAL = 0x2BA01477


def swd_req(ap, rd, addr):
    """Request packet byte: start, APnDP, RnW, A2, A3, parity, stop, park (LSB first)."""
    a2, a3 = addr >> 2 & 1, addr >> 3 & 1
    return 1 | ap << 1 | rd << 2 | a2 << 3 | a3 << 4 | (ap ^ rd ^ a2 ^ a3) << 5 | 1 << 7


def parity32(v):
    return bin(v).count("1") & 1


class SwdTarget(Pins):
    """SW-DP: JTAG-to-SWD switch, line reset, requests with parity, ACK OK / WAIT / FAULT, DP and AP registers.
    Samples SWDIO on the SWCLK rise; drives (and releases) it after the rise. Turnaround = one clock with nobody
    driving. A drive conflict is an X on the pad."""

    def __init__(self, p, clk=0, io=1):
        super().__init__(p)
        self.clk, self.io = clk, io
        self.swd, self.synced = False, False
        self.acks = []              # answers for the next requests, default OK
        self.bad_parity_reads = 0   # corrupt the parity bit of this many read responses
        self.ctrl, self.select, self.rdbuff = 0, 0, 0
        self.ap = {}
        self.log = []               # (ap, rd, addr, ack, data)
        self.rises = []
        self.switched = 0

    async def rise(self):
        await RisingEdge(self.p.pad(self.clk))
        self.rises.append(get_sim_time("ps"))
        return self.read(self.io, "SWDIO")

    async def drive(self, v):
        await Timer(TCD_NS, unit="ns")
        self.p.drive(self.io, v)

    async def run(self):
        cocotb.start_soon(self.conflict_watch(self.io, "SWDIO"))
        cocotb.start_soon(self.conflict_watch(self.clk, "SWCLK"))
        ones, last16, reset_seen, idle0 = 0, 0, False, 0
        while True:
            b = await self.rise()
            if b == 0 and ones >= 50:
                reset_seen = True
            ones = ones + 1 if b else 0
            last16 = last16 >> 1 | b << 15
            if not self.swd:
                if last16 == 0xE79E and reset_seen:
                    self.swd, self.synced, idle0, self.switched = True, False, 0, self.switched + 1
                    reset_seen = False
                continue
            if ones >= 50:                              # line reset: wait for the idle bits and a request
                self.synced, idle0 = True, 0
            elif not self.synced:
                continue
            elif b == 0:
                idle0 += 1
            else:
                if idle0 < 2:
                    self.errors.append(f"request after {idle0} idle clocks, 2 are needed")
                idle0 = 0
                await self.request()

    async def request(self):
        bits = [await self.rise() for _ in range(7)]
        ap, rd, a2, a3, par, stop, park = bits
        addr = a2 << 2 | a3 << 3
        if par != ap ^ rd ^ a2 ^ a3 or stop != 0 or park != 1:
            self.errors.append(f"bad request packet {bits}")
            return
        await self.rise()                               # turnaround clock: nobody drives (the host released SWDIO)
        ack = self.acks.pop(0) if self.acks else OK
        for i in range(3):
            await self.drive(ack >> i & 1)
            await self.rise()
        if ack != OK:
            await self.drive(None)
            await self.rise()                           # turnaround clock
            self.log.append((ap, rd, addr, ack, None))
            return
        if rd:
            data = self.reg_read(ap, addr)
            par = parity32(data)
            if self.bad_parity_reads:
                self.bad_parity_reads -= 1
                par ^= 1
            for v in [data >> i & 1 for i in range(32)] + [par]:
                await self.drive(v)
                await self.rise()
            await self.drive(None)
            await self.rise()                           # turnaround clock
        else:
            await self.drive(None)                      # target turnaround after the ACK
            await self.rise()                           # turnaround clock: nobody drives
            w = [await self.rise() for _ in range(33)]
            data = sum(v << i for i, v in enumerate(w[:32]))
            if w[32] != parity32(data):
                self.errors.append(f"write data parity wrong, data {data:08x}")
                return
            self.reg_write(ap, addr, data)
        self.log.append((ap, rd, addr, ack, data))

    def ap_key(self, addr):
        return self.select >> 24, (self.select >> 4 & 0xF) << 4 | addr

    def reg_read(self, ap, addr):
        if ap:                                          # posted read: returns the previous result
            old, self.rdbuff = self.rdbuff, self.ap.get(self.ap_key(addr), 0)
            return old
        return {0x0: DPIDR_VAL, 0x4: self.ctrl, 0x8: self.select, 0xC: self.rdbuff}[addr]

    def reg_write(self, ap, addr, data):
        if ap:
            self.ap[self.ap_key(addr)] = data
        elif addr == 0x4:
            self.ctrl = data
        elif addr == 0x8:
            self.select = data


async def swd_bench(dut):
    """Chip with swd.pasm, pads and timing as in the header of firmware/swd.pasm, and the SW-DP model."""
    p = await pe.start(dut)
    dp = SwdTarget(p)
    cocotb.start_soon(dp.run())
    await p.brg(1)
    await p.wr(FMT0, fmt(16), fmt(16), tim0(16, 0, 8), tim1(cka_t=8, ck_en=1), line())
    await p.wr(CRC1_CFG, 0, 1, 0, 0, 0)                 # width 1, poly x+1, init 0, xor 0, residue 0: even parity
    await p.pads({0: CLK, 1: DAT}, dat_in=1)
    await p.load("swd.pasm")
    return p, dp


async def swd_run(p, pc, words=()):
    """One operation: returns (IRQ_STATUS, RX FIFO words)."""
    await p.run(pc)
    if words:
        await p.push(*words)
    st = await p.wait_irq(I_E0 | I_E1 | I_E2)
    assert not st & (I_FAULT | I_OVR), f"IRQ_STATUS {st:04x}"
    return st, await p.drain()


async def swd_init(p, dp):
    st, rx = await swd_run(p, 0)
    assert st & I_E1 and rx == []
    assert dp.swd and dp.synced, "the target did not switch to SWD"


async def swd_read(p, ap, addr):
    return await swd_run(p, 1, [swd_req(ap, 1, addr)])


async def swd_write(p, ap, addr, data):
    return await swd_run(p, 2, [swd_req(ap, 0, addr), data & 0xFFFF, data >> 16])


def swd_ok(dp):
    assert not dp.errors, dp.errors


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def swd_dpidr_read(dut):
    """Line reset, JTAG-to-SWD 0xE79E, then a DP read of DPIDR; data and parity come back through the RX FIFO."""
    p, dp = await swd_bench(dut)
    await swd_init(p, dp)
    st, rx = await swd_read(p, 0, 0x0)
    assert st & I_E1 and not st & (I_E0 | I_E2), f"IRQ_STATUS {st:04x}"
    assert len(rx) == 4 and rx[0] == OK, rx
    v = rx[1] | rx[2] << 16
    assert v == DPIDR_VAL, f"{v:08x}"
    assert rx[3] == parity32(v)
    assert dp.log == [(0, 1, 0, OK, DPIDR_VAL)]
    mhz = rate_mhz(dp.rises)
    dut._log.info(f"SWCLK {mhz:.2f} MHz")
    assert mhz >= MIN_MHZ
    swd_ok(dp)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def swd_dp_and_ap_write(dut):
    """DP writes (CTRL/STAT, SELECT) and an AP write (TAR), checked in the target and by read back."""
    p, dp = await swd_bench(dut)
    await swd_init(p, dp)
    for ap, addr, val in ((0, 0x4, 0x50000000), (0, 0x8, 0x00000010), (1, 0x4, 0x20001234)):
        st, rx = await swd_write(p, ap, addr, val)
        assert st & I_E1 and rx == [OK], f"IRQ_STATUS {st:04x} {rx}"
        assert dp.log[-1] == (ap, 0, addr, OK, val)
    assert dp.ctrl == 0x50000000 and dp.select == 0x10
    assert dp.ap == {(0, 0x14): 0x20001234}, dp.ap                 # bank 1 of AP 0, register 4
    st, rx = await swd_read(p, 0, 0x4)                              # DP read back
    assert st & I_E1 and rx[1] | rx[2] << 16 == 0x50000000
    st, rx = await swd_read(p, 1, 0x4)                              # AP read is posted: stale data first
    assert st & I_E1 and rx[1] | rx[2] << 16 == 0
    st, rx = await swd_read(p, 0, 0xC)                              # RDBUFF has the AP value
    assert st & I_E1 and rx[1] | rx[2] << 16 == 0x20001234
    swd_ok(dp)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def swd_wait_and_fault_reported(dut):
    """WAIT and FAULT answers to a read and to a write are reported, no data moves, then a retry works."""
    p, dp = await swd_bench(dut)
    await swd_init(p, dp)
    dp.acks = [WAIT, FAULT, WAIT]
    st, rx = await swd_read(p, 0, 0x0)
    assert st & I_E0 and not st & (I_E1 | I_E2), f"IRQ_STATUS {st:04x}"
    assert rx == [WAIT], rx
    st, rx = await swd_read(p, 0, 0x0)
    assert st & I_E0 and rx == [FAULT], rx
    st, rx = await swd_write(p, 0, 0x8, 0x00000020)
    assert st & I_E0 and rx == [WAIT], rx
    assert dp.select == 0, "a WAIT write must not change the register"
    await p.wr(SUP_CTRL, GEN | FLUSH_TX)                            # the two data words were not used
    assert await p.rd(BUF_STATUS) & 0x1F == 0
    st, rx = await swd_write(p, 0, 0x8, 0x00000020)                 # retry
    assert st & I_E1 and rx == [OK] and dp.select == 0x20
    st, rx = await swd_read(p, 0, 0x0)
    assert st & I_E1 and rx[1] | rx[2] << 16 == DPIDR_VAL
    assert [e[3] for e in dp.log] == [WAIT, FAULT, WAIT, OK, OK]
    swd_ok(dp)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def swd_bad_read_parity(dut):
    """A read answer with a wrong parity bit: the host sees it in the RX words and the engine raises IRQ 2."""
    p, dp = await swd_bench(dut)
    await swd_init(p, dp)
    dp.bad_parity_reads = 1
    st, rx = await swd_read(p, 0, 0x0)
    assert st & I_E2 and not st & (I_E0 | I_E1), f"IRQ_STATUS {st:04x}"
    v = rx[1] | rx[2] << 16
    assert v == DPIDR_VAL and rx[3] != parity32(v), "parity bit must be wrong"
    st, rx = await swd_read(p, 0, 0x0)                              # the next read is fine again
    assert st & I_E1 and rx[3] == parity32(rx[1] | rx[2] << 16)
    swd_ok(dp)
