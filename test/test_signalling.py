"""Unusual signalling by firmware only: WS2812, 1-Wire, DMX512 transmit, PS/2 receive.

Each protocol has an independent model written from the public data sheet. The models see only the chip pins and
measure every pulse from its edges against the data-sheet minimum and maximum. No RTL knowledge is used.
"""
import cocotb
from cocotb.triggers import RisingEdge, Timer, First
from cocotb.utils import get_sim_time

import pe
from pe import *  # noqa: F401,F403


def now_us():
    return get_sim_time("ps") / 1e6


async def record(p, pad, edges):
    """Log every edge of one pad as (time in us, new level)."""
    while True:
        await p.pad(pad).value_change
        edges.append((now_us(), p.level(pad)))


async def stamp(sig):
    """Time in us of the next rising edge of a signal."""
    await RisingEdge(sig)
    return now_us()


async def feed(p, words):
    """Host refill of the 8-word TX FIFO over SPI: read the fill level, push when 4 or fewer words are left."""
    i = 0
    while i < len(words):
        n = await p.rd(BUF_STATUS) & 0x1F
        if n <= 4:
            k = min(8 - n, len(words) - i)
            await p.push(*words[i:i + k])
            i += k


# ---- WS2812B ---------------------------------------------------------------------------------------------
# Data sheet (Worldsemi WS2812B), in ns: T0H 400 +-150, T1H 800 +-150, T0L 850 +-150, T1L 450 +-150, period 1250 +-600,
# latch (reset) low time > 280 us.
WS_T0H, WS_T1H, WS_T0L, WS_T1L, WS_PERIOD, WS_LATCH = (250, 550), (650, 950), (700, 1000), (300, 600), (650, 1850), 280_000


def ws_symbols(leds):
    """Host expansion: GRB bytes, MSB first, bit 1 -> 110, bit 0 -> 100, 12 symbol bits per FIFO word."""
    s = "".join(("110" if b >> i & 1 else "100") for led in leds for b in led for i in range(7, -1, -1))
    return [int(s[i:i + 12], 2) for i in range(0, len(s), 12)]


def ws_bits(leds):
    return [b >> i & 1 for led in leds for b in led for i in range(7, -1, -1)]


def ws_decode(edges):
    """WS2812B receiver model. Returns (frames, last fall of every frame in us, errors, stats)."""
    edges = list(edges)
    while edges and edges[0][1] == 0:
        edges.pop(0)                                   # the line was high only until the engine drove it low
    rise = [t for t, lvl in edges if lvl == 1]
    fall = [t for t, lvl in edges if lvl == 0]
    errors, frames, last_falls = [], [], []
    stats = {k: [] for k in ("T0H", "T1H", "T0L", "T1L", "period")}
    if [lvl for _, lvl in edges] != [1, 0] * len(rise):
        return frames, last_falls, ["edges do not alternate rise / fall"], stats
    cur = []
    for i, tr in enumerate(rise):
        th = (fall[i] - tr) * 1000
        if WS_T0H[0] <= th <= WS_T0H[1]:
            bit = 0
        elif WS_T1H[0] <= th <= WS_T1H[1]:
            bit = 1
        else:
            errors.append(f"pulse {i}: high time {th:.0f} ns is neither T0H nor T1H")
            bit = th > 600
        stats["T1H" if bit else "T0H"].append(th)
        cur.append(int(bit))
        if i + 1 == len(rise):
            tl = None
        else:
            tl = (rise[i + 1] - fall[i]) * 1000
        if tl is None or tl >= WS_LATCH:
            frames.append(cur)
            last_falls.append(fall[i])
            cur = []
            continue
        lo = WS_T1L if bit else WS_T0L
        stats["T1L" if bit else "T0L"].append(tl)
        stats["period"].append(th + tl)
        if not lo[0] <= tl <= lo[1]:
            errors.append(f"pulse {i}: low time {tl:.0f} ns, limit {lo} (a pause inside a frame?)")
        if not WS_PERIOD[0] <= th + tl <= WS_PERIOD[1]:
            errors.append(f"pulse {i}: period {th + tl:.0f} ns")
    return frames, last_falls, errors, stats


async def ws_frame(p, leds, edges):
    """Stream one frame of LEDs. Returns the time of the HALT interrupt in us (end of the latch pause)."""
    words = ws_symbols(leds)
    await p.wr(SUP_CTRL, GEN)                       # the buffer is held in reset until GEN = 1
    await p.wr(IRQ_ENABLE, I_HALT)
    await p.push(*words[:8])
    halt = cocotb.start_soon(stamp(p.dut.irq))
    await p.run(y=len(words) - 1)
    await feed(p, words[8:])
    await p.wait_irq(I_HALT)
    return await halt


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def ws2812_two_frames(dut):
    """Two 3-LED frames: T0H, T1H, T0L, T1L, period, no pause inside a frame, latch over 280 us, colours exact."""
    p = await pe.start(dut)
    await p.brg(5)
    f = fmt(12, lsb_first=0)
    await p.wr(FMT0, f, f, tim0(5), tim1(), line())
    await p.pads({0: DAT})
    await p.load("ws2812.pasm")
    edges = []
    rec = cocotb.start_soon(record(p, 0, edges))
    a = [(0x12, 0x34, 0x56), (0xFF, 0x00, 0xA5), (0x01, 0x80, 0x7E)]
    b = [(0xAA, 0x55, 0x0F), (0x00, 0xFF, 0x00), (0xF0, 0x0F, 0xC3)]
    halt_a = await ws_frame(p, a, edges)
    halt_b = await ws_frame(p, b, edges)
    rec.cancel()
    frames, last_falls, errors, stats = ws_decode(edges)
    for k, v in stats.items():
        dut._log.info(f"{k}: {min(v):.0f} .. {max(v):.0f} ns over {len(v)} pulses")
    assert not errors, errors[:5]
    assert frames == [ws_bits(a), ws_bits(b)], "decoded colours differ"
    for fall, halt in zip(last_falls, (halt_a, halt_b)):
        assert (halt - fall) * 1000 >= WS_LATCH, f"latch pause {halt - fall:.0f} us"
    dut._log.info(f"latch: {halt_a - last_falls[0]:.0f} us and {halt_b - last_falls[1]:.0f} us after the last bit")


# ---- 1-Wire (Maxim AN126 / DS18B20 data sheet, standard speed), times in us ---------------------------------
OW_RESET = (480, 960)            # master reset low
OW_W1, OW_W0, OW_RD = (1, 15), (60, 120), (1, 15)   # low time of write 1, write 0, read slot
OW_SLOT = (60, 120)              # slot start to slot start
OW_TRSTH = 480                   # reset release to the next master pulse
OW_TRDV = 15                     # a target keeps a 0 on the line for 15 us after the falling edge


def crc8_maxim(data):
    """Dallas CRC-8 (x^8 + x^5 + x^4 + 1, reflected). The CRC over a ROM code including its CRC byte is 0."""
    crc = 0
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = crc >> 1 ^ 0x8C if crc & 1 else crc >> 1
    return crc


class OneWireTarget:
    """DS18B20-like target on pad 0. The master pulses are measured from the pad output enable (the pad is open drain)."""

    def __init__(self, p, rom, present=True):
        self.p, self.rom, self.present = p, rom, present
        self.errors, self.command, self.resets, self.slots = [], None, [], []

    def master_low(self):
        return int(self.p.dut.uio_oe.value) & 1

    async def fall(self):
        while self.master_low():
            await self.p.dut.uio_oe.value_change
        while not self.master_low():
            await self.p.dut.uio_oe.value_change
        return now_us()

    async def release(self):
        while self.master_low():
            await self.p.dut.uio_oe.value_change
        return now_us()

    def check(self, what, value, limits):
        if not limits[0] <= value <= limits[1]:
            self.errors.append(f"{what}: {value:.1f} us, limit {limits[0]} .. {limits[1]} us")

    async def run(self):
        p, mode, nbit, cmd = self.p, "wait", 0, 0
        t_rise = last_fall = last_rise = None
        while True:
            t0 = await self.fall()
            if t_rise is not None and t0 - t_rise < OW_TRSTH:
                self.errors.append(f"pulse {t0 - t_rise:.1f} us after the reset release, tRSTH is {OW_TRSTH} us")
            if last_rise is not None and t0 - last_rise < 1:
                self.errors.append(f"recovery {t0 - last_rise:.2f} us, limit 1 us")
            t_rise = None
            drive0 = mode == "read" and (self.rom[nbit // 8] >> nbit % 8 & 1) == 0
            if drive0:
                p.drive(0, 0)                      # a 0 bit: hold the line low from the falling edge
            last_rise = await self.release()
            w = last_rise - t0
            if drive0:
                await Timer(max(0, round((t0 + OW_TRDV - now_us()) * 1e6)), unit="ps")
                p.drive(0, None)
                last_rise = now_us()
            if w >= 240:                           # reset pulse
                self.check("reset low time", w, OW_RESET)
                self.resets.append(w)
                t_rise, mode, nbit, cmd = last_rise, "cmd", 0, 0
                if self.present:
                    await Timer(30_000_000, unit="ps")      # presence: after 15 - 60 us, low for 60 - 240 us
                    p.drive(0, 0)
                    await Timer(120_000_000, unit="ps")
                    p.drive(0, None)
                    last_rise = now_us()
                continue
            if mode == "read":
                self.check("read slot low time", w, OW_RD)
                if nbit % 8:
                    self.check("read slot period", t0 - last_fall, OW_SLOT)
                self.slots.append(w)
                last_fall, nbit = t0, nbit + 1
                if nbit == 64:
                    mode = "wait"
            elif mode == "cmd":
                bit = 1 if w < 30 else 0            # sampled 30 us after the falling edge
                self.check("write 1 low time" if bit else "write 0 low time", w, OW_W1 if bit else OW_W0)
                if nbit % 8:
                    self.check("write slot period", t0 - last_fall, OW_SLOT)
                self.slots.append(w)
                last_fall, cmd, nbit = t0, cmd | bit << nbit, nbit + 1
                if nbit == 8:
                    self.command = cmd
                    mode, nbit = ("read", 0) if cmd == 0x33 and self.present else ("wait", 0)


async def ow_setup(p):
    await p.brg(131)
    await p.wr(FMT0, fmt(8, lsb_first=1), fmt(8, lsb_first=1), tim0(32, 0, 5), tim1(0, 2, 1, 1), line())
    await p.pads({0: CLK | OD}, dat_in=0)
    await p.load("onewire.pasm")


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def onewire_read_rom(dut):
    """Reset and presence, write READ ROM 0x33, read 8 bytes; slot limits measured, CRC-8 checked in Python."""
    p = await pe.start(dut)
    await ow_setup(p)
    serial = [0x5A, 0x17, 0xC3, 0x08, 0x9E, 0x42]
    rom = [0x28] + serial
    rom.append(crc8_maxim(rom))
    assert crc8_maxim(rom) == 0
    target = OneWireTarget(p, rom)
    model = cocotb.start_soon(target.run())
    await p.run(pc=0)
    st = await p.wait_irq(I_HALT, timeout_us=3000)
    assert st & I_E1 and not st & I_E0, f"presence not seen, IRQ_STATUS={st:04x}"
    await p.push(*[0x33 >> i & 1 for i in range(8)])
    await p.run(pc=1, y=7)
    await p.wait_irq(I_HALT, timeout_us=3000)
    assert target.command == 0x33, f"target received {target.command}"
    await p.run(pc=2, y=7)
    await p.wait_irq(I_HALT, timeout_us=6000)
    got = await p.drain()
    model.cancel()
    dut._log.info(f"reset low {target.resets[0]:.0f} us, write slots {min(target.slots[:8]):.1f} .. "
                  f"{max(target.slots[:8]):.1f} us low, read slots {min(target.slots[8:]):.1f} .. {max(target.slots[8:]):.1f} us low")
    assert not target.errors, target.errors[:5]
    assert got == rom, f"read {got}, ROM {rom}"
    assert crc8_maxim(got) == 0, "CRC-8 over the ROM code"


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def onewire_no_target(dut):
    """Reset on an empty bus: the chip reports no presence."""
    p = await pe.start(dut)
    await ow_setup(p)
    target = OneWireTarget(p, [0] * 8, present=False)
    model = cocotb.start_soon(target.run())
    await p.run(pc=0)
    st = await p.wait_irq(I_HALT, timeout_us=3000)
    model.cancel()
    assert st & I_E0 and not st & I_E1, f"IRQ_STATUS={st:04x}"
    assert not target.errors, target.errors


# ---- DMX512-A transmit (ANSI E1.11), times in us ---------------------------------------------------------------
DMX_BREAK_MIN, DMX_MAB_MIN, DMX_BIT = 92, 12, 4.0


def level_at(edges, t, start=1):
    """Pin level at time t, from the edge list."""
    lvl = start
    for te, le in edges:
        if te > t:
            break
        lvl = le
    return lvl


def dmx_decode(edges):
    """DMX512 receiver model: break, mark after break, then slots of 1 start, 8 data (LSB first), 2 stop bits."""
    errors, slots = [], []
    if len(edges) < 3 or edges[0][1] != 0 or edges[1][1] != 1:
        return None, None, ["no break"], slots
    brk = edges[1][0] - edges[0][0]
    mab = edges[2][0] - edges[1][0]
    if brk < DMX_BREAK_MIN:
        errors.append(f"break {brk:.2f} us, minimum {DMX_BREAK_MIN}")
    if mab < DMX_MAB_MIN:
        errors.append(f"mark after break {mab:.2f} us, minimum {DMX_MAB_MIN}")
    falls = [t for t, lvl in edges[2:] if lvl == 0]
    t_slot = None
    for t in falls:
        if t_slot is not None and t < t_slot + 10.5 * DMX_BIT:
            continue                                    # a falling edge inside the previous slot
        if t_slot is not None:
            gap = t - (t_slot + 11 * DMX_BIT)
            if gap < -0.1:
                errors.append(f"slot {len(slots)} starts {-gap:.2f} us before the 2 stop bits are over")
        t_slot = t
        bits = [level_at(edges, t + (k + 0.5) * DMX_BIT) for k in range(11)]
        if bits[0] != 0 or bits[9] != 1 or bits[10] != 1:
            errors.append(f"slot {len(slots)}: start / stop bits wrong {bits}")
        slots.append(sum(b << i for i, b in enumerate(bits[1:9])))
        for te, le in edges:
            if t - 0.001 <= te <= t + 11 * DMX_BIT:
                off = te - t
                n = round(off / DMX_BIT)
                if abs(off - n * DMX_BIT) > 0.01 * off + 0.05:
                    errors.append(f"slot {len(slots) - 1}: edge at {off:.3f} us is not a multiple of the 4 us bit time")
    return brk, mab, errors, slots


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def dmx512_packet(dut):
    """One DMX packet, start code 0 and 16 channels fed over SPI: break, MAB, 250 kb/s 8N2 slots measured from the pin."""
    p = await pe.start(dut)
    await p.brg(15)
    await p.wr(FMT0, fmt(8, lsb_first=1, stop=2, start=1), fmt(8, lsb_first=1, stop=2, start=1), tim0(16), tim1(), line())
    await p.pads({0: DAT})
    await p.load("dmx512.pasm")
    edges = []
    rec = cocotb.start_soon(record(p, 0, edges))
    data = [0x00] + [(i * 37 + 5) & 0xFF for i in range(14)] + [0xFF, 0x80]
    await p.wr(SUP_CTRL, GEN)
    await p.push(*data[:8])
    await p.run(y=len(data) - 1)
    await feed(p, data[8:])
    await p.wait_irq(I_HALT)
    rec.cancel()
    brk, mab, errors, slots = dmx_decode(edges)
    dut._log.info(f"break {brk:.2f} us, mark after break {mab:.2f} us, {len(slots)} slots")
    assert not errors, errors[:5]
    assert slots == data, f"slots {slots}"
    assert p.level(0) == 1, "line must idle high (mark) after the packet"


# ---- PS/2 keyboard (device to host, 10 - 16.7 kHz) -------------------------------------------------------------
async def ps2_send(p, byte, bad_parity=False, low_us=40, high_us=40):
    """Keyboard model: open-collector DATA (pad 0) and CLOCK (pad 1). DATA is set 20 us or more before the clock falls and
    changes 10 us after it rises (the data sheet asks for at least 5 us before and after)."""
    parity = 1 - bin(byte).count("1") % 2            # odd parity over data + parity bit
    bits = [0] + [byte >> i & 1 for i in range(8)] + [parity ^ bad_parity, 1]
    p.drive(0, None if bits[0] else 0)
    await p.us(20)
    for i in range(11):
        p.drive(1, 0)
        await p.us(low_us)
        p.drive(1, None)
        await p.us(10)
        if i < 10:
            p.drive(0, None if bits[i + 1] else 0)
        await p.us(high_us - 10)
    p.drive(0, None)


def ps2_check(word):
    """Host side of the contract: start 0, data D0..D7, odd parity, stop 1. Returns (byte, ok)."""
    data = word >> 1 & 0xFF
    ok = word & 1 == 0 and word >> 10 & 1 == 1 and (bin(data).count("1") + (word >> 9 & 1)) % 2 == 1
    return data, ok


async def never_drives(dut, mask, hits):
    """Collect the times at which the chip drives any pad in mask."""
    while True:
        await dut.uio_oe.value_change
        if int(dut.uio_oe.value) & mask:
            hits.append(now_us())


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def ps2_keyboard_frames(dut):
    """Keyboard sends 0x1C, 0xF0 and 0x1C with wrong parity at 12.5, 16.7 and 10 kHz; the host decodes and checks parity."""
    p = await pe.start(dut)
    await p.brg(121)
    await p.wr(FMT0, fmt(11, lsb_first=1), fmt(11, lsb_first=1), tim0(28, 0, 0), tim1(0, 27, 1, 1, 1), line())
    await p.pads({}, dat_in=0, clk_in=1)
    await p.load("ps2_rx.pasm")
    hits = []
    watch = cocotb.start_soon(never_drives(dut, 3, hits))
    await p.run(y=2)
    await p.us(50)
    for byte, bad, lo, hi in ((0x1C, 0, 40, 40), (0xF0, 0, 30, 30), (0x1C, 1, 50, 50)):
        await ps2_send(p, byte, bad, lo, hi)
        await p.us(300)
    await p.wait_irq(I_HALT)
    words = await p.drain()
    watch.cancel()
    assert not hits, f"the chip drove DATA / CLOCK at {hits}"
    got = [ps2_check(w) for w in words]
    dut._log.info(f"words {[hex(w) for w in words]}")
    assert got == [(0x1C, True), (0xF0, True), (0x1C, False)], got
