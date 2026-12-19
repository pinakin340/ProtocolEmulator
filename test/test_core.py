"""Chip basics through the pins: host link, registers, program memory, run control, UART."""
import cocotb
from cocotb.triggers import FallingEdge, Timer

import pe
from pe import *  # noqa: F401,F403

BAUD = 115200


async def uart_recv(p, pad, baud=BAUD):
    """Receive one 8N1 byte; checks start and stop bits at mid-bit."""
    bit = round(1e12 / baud)
    await FallingEdge(p.pad(pad))
    await Timer(bit // 2, unit="ps")
    assert p.level(pad) == 0, "start bit"
    v = 0
    for i in range(8):
        await Timer(bit, unit="ps")
        v |= p.level(pad) << i
    await Timer(bit, unit="ps")
    assert p.level(pad) == 1, "stop bit"
    return v


async def uart_recv_n(p, pad, n, baud=BAUD):
    """Start this before pushing data: the chip transmits as soon as the first word is in the FIFO."""
    return bytes([await uart_recv(p, pad, baud) for _ in range(n)])


async def uart_send(p, pad, data, baud=BAUD):
    bit = round(1e12 / baud)
    for b in data:
        for v in [0] + [b >> i & 1 for i in range(8)] + [1]:
            p.drive(pad, v)
            await Timer(bit, unit="ps")


async def uart_setup(p, tx, rx):
    """115200 8N1 at 60 MHz: R = 65, CELL = 8."""
    await p.brg(65)
    f = fmt(8, start=1, stop=1, rx_async=1)
    await p.wr(FMT0, f, f, tim0(8), tim1(), line(maj=1))
    await p.pads({tx: DAT}, dat_in=rx)


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def link_and_registers(dut):
    """SUP_ID, reset values, write / read back, unmapped addresses, all pads released."""
    p = await pe.start(dut)
    assert int(dut.uio_oe.value) == 0, "pads must be released after reset"
    assert int(dut.pad_hi_out.value) == 0xF, "released output-only pads read 1"
    assert await p.rd(SUP_ID) == 0x5045
    assert await p.rd(FMT0, 3) == [0x0017, 0x0017, 0x200F]
    await p.wr(CRC0_POLY, 0x1234, 0xBEEF, 0x55AA)
    assert await p.rd(CRC0_POLY, 3) == [0x1234, 0xBEEF, 0x55AA]
    await p.wr(0x0F0, 0xFFFF)
    assert await p.rd(0x0F0) == 0
    assert await p.rd(SUP_STATUS) & 0x23 == 0x02, "halted, no fault"


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def program_memory(dut):
    """All 128 words hold independent values."""
    p = await pe.start(dut)
    data = [(i * 0x9E37 + 0x1357) & 0xFFFF for i in range(128)]
    await p.wr(PROG, *data)
    assert await p.rd(PROG, 128) == data


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def uart_tx_bytes(dut):
    """UART transmit on a bidirectional pad, checked by an independent receiver."""
    p = await pe.start(dut)
    await uart_setup(p, tx=0, rx=1)
    await p.load("uart_tx.pasm")
    await p.run()
    await p.us(20)
    text = b"Jane"
    receiver = cocotb.start_soon(uart_recv_n(p, 0, len(text)))
    await p.push(*text)
    got = await receiver
    assert got == text, got
    assert dut.running.value == 1


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def uart_full_duplex_pad8(dut):
    """UART both directions at once on the split pads (PAD8 out = uo[4], PAD9 in = ui[5])."""
    p = await pe.start(dut)
    await uart_setup(p, tx=8, rx=9)
    await p.load("uart_fd.pasm")
    await p.run()
    await p.us(20)
    tx, rx = b"\x00\xff\xa5", b"\x5a\x01\x80"
    sender = cocotb.start_soon(uart_send(p, 9, rx))
    receiver = cocotb.start_soon(uart_recv_n(p, 8, len(tx)))
    await p.push(*tx)
    got = await receiver
    await sender
    assert got == tx, got
    assert bytes(await p.drain()) == rx
    assert await p.rd(IRQ_STATUS) & (I_OVR | I_FRM | I_PAR | I_FAULT) == 0


@cocotb.test(timeout_time=20, timeout_unit="ms")
async def fault_and_halt_interrupts(dut):
    """Illegal opcode raises the fault pin and IRQ; HALT raises IRQ 0."""
    p = await pe.start(dut)
    await p.wr(PROG, 0xB000, 0xF000)
    await p.run()
    assert await p.wait_irq(I_FAULT) & I_FAULT
    assert dut.fault.value == 1 and dut.running.value == 0
    await p.run(pc=1)
    assert await p.wait_irq(I_HALT) & I_HALT
    assert dut.fault.value == 0
