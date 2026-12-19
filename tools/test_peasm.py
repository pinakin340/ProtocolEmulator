#!/usr/bin/env python3
"""Unit tests for peasm.py.  Expected values are hand-computed from spec section 7:

    NOP  0000 xxxx xxxx xxxx      SET  0001 mmmm llll oooo
    WAIT 0010 sss p aaaaaaaa      XF   0011 T R ss dd P C nnnn
    JMP  0100 cccc aaaaaaaa       LD   0101 xxx r iiiiiiii
    MOV  0110 ffff xxxxxxxx       IRQ  0111 xxx w xxxxxxnn
    CTL  1000 xxxx bbbbbbbb       CALL 1001 xxxx aaaaaaaa
    RET  1010 xxxx xxxxxxxx       HALT 1111 xxxx xxxxxxxx

Run:  python -I test_peasm.py
"""

import os
import subprocess
import sys
import tempfile
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import peasm  # noqa: E402


def asm1(line, **kw):
    """Assemble a single statement and return its word."""
    prog = peasm.assemble(line + "\n", **kw)
    assert len(prog.words) == 1, prog.words
    return prog.words[0]


def err(text, **kw):
    """Assemble text that must fail; return list of (line, msg)."""
    try:
        peasm.assemble(text, **kw)
    except peasm.AsmFailed as e:
        return [(x.line, x.msg) for x in e.errors]
    raise AssertionError("expected an assembly error for: %r" % text)


class TestSimple(unittest.TestCase):
    def test_nop_halt_ret(self):
        self.assertEqual(asm1("NOP"), 0x0000)
        self.assertEqual(asm1("HALT"), 0xF000)
        self.assertEqual(asm1("RET"), 0xA000)

    def test_case_insensitive(self):
        self.assertEqual(asm1("halt"), 0xF000)
        self.assertEqual(asm1("Ret"), 0xA000)
        self.assertEqual(asm1("set dat=z"), 0x1110)


class TestSet(unittest.TestCase):
    TABLE = [
        ("SET DAT=0", 0x1101),
        ("SET DAT=1", 0x1111),
        ("SET DAT=Z", 0x1110),
        ("SET AUX=0", 0x1202),
        ("SET AUX=Z", 0x1220),
        ("SET CLK=0", 0x1404),
        ("SET CLK=1", 0x1444),
        ("SET CS=1", 0x1888),
        ("SET CS=Z", 0x1880),
        ("SET DAT=0, CLK=1", 0x1545),
        ("SET DAT=0 CLK=1", 0x1545),
        ("SET CLK=1,DAT=0", 0x1545),
        ("SET L0=0, L3=1", 0x1989),
        ("SET DAT=Z, AUX=Z, CLK=Z, CS=Z", 0x1FF0),
        ("SET DAT=1, AUX=1, CLK=1, CS=1", 0x1FFF),
        ("SET dat = 1 , clk = z", 0x1551),
        ("SET 0xF, 0xF, 0", 0x1FF0),
        ("SET 5, 4, 5", 0x1545),
        ("SET 0, 0, 0", 0x1000),
        ("SET 1+2, 1, 3", 0x1313),
    ]

    def test_table(self):
        for src, want in self.TABLE:
            self.assertEqual(asm1(src), want, src)

    def test_errors(self):
        for src in ("SET", "SET FOO=1", "SET DAT=2", "SET DAT=1, DAT=0", "SET 1, 2",
                    "SET 16, 0, 0", "SET 1, 16, 0", "SET 1, 0, 16", "SET DAT=", "SET DAT 1"):
            err(src + "\n")


class TestWait(unittest.TestCase):
    TABLE = [
        ("WAIT TICKS 0", 0x2000),
        ("WAIT TICKS 5", 0x2005),
        ("WAIT TICKS 255", 0x20FF),
        ("WAIT CELLS 1", 0x2201),
        ("WAIT CELLS 255", 0x22FF),
        ("WAIT PIN 3, 1", 0x2503),
        ("WAIT PIN 3, 0", 0x2403),
        ("WAIT PIN 15, 1", 0x250F),
        ("WAIT PIN 0,0", 0x2400),
        ("WAIT PIN 7", 0x2507),           # polarity defaults to 1
        ("WAIT TXNE", 0x2600),
        ("WAIT TXIDLE", 0x2800),
        ("WAIT IRQCLR 0", 0x2A00),
        ("WAIT IRQCLR 2", 0x2A02),
        ("WAIT IRQCLR 3", 0x2A03),
        ("WAIT CYCLES 0", 0x2C00),
        ("WAIT CYCLES 255", 0x2CFF),
        ("WAIT RXIDLE", 0x2E00),
        ("wait ticks 10", 0x200A),
    ]

    def test_table(self):
        for src, want in self.TABLE:
            self.assertEqual(asm1(src), want, src)

    def test_errors(self):
        for src in ("WAIT", "WAIT FOO 1", "WAIT TICKS 256", "WAIT TICKS -1", "WAIT TICKS",
                    "WAIT PIN 16, 1", "WAIT PIN 1, 2", "WAIT PIN", "WAIT TXNE 3",
                    "WAIT IRQCLR 4", "WAIT CELLS 300", "WAIT CYCLES 256"):
            err(src + "\n")


class TestXF(unittest.TestCase):
    TABLE = [
        ("XF", 0x3000),
        ("XF TX=FIFO", 0x3800),
        ("XF TX=X", 0x3900),
        ("XF TX=ADR", 0x3A00),
        ("XF TX=CRC", 0x3B00),
        ("XF RX=FIFO", 0x3400),
        ("XF RX=X", 0x3440),
        ("XF RX=DROP", 0x3480),
        ("XF TX=FIFO RX=FIFO", 0x3C00),
        ("XF TX=FIFO, RX=X", 0x3C40),
        ("XF TX=X RX=DROP", 0x3D80),
        ("XF P=1", 0x3020),
        ("XF CRC", 0x3010),
        ("XF N=1", 0x3001),
        ("XF N=15", 0x300F),
        ("XF TX=FIFO P=1", 0x3820),
        ("XF TX=X CRC N=8", 0x3918),
        ("XF TX=CRC P=0", 0x3B00),
        ("XF TX=ADR, RX=X, P=1, CRC, N=15", 0x3E7F),
        ("XF N=15 CRC P=1 RX=X TX=ADR", 0x3E7F),
        ("XF RX=DROP N=1", 0x3481),
        ("xf tx=fifo rx=drop crc", 0x3C90),
    ]

    def test_table(self):
        for src, want in self.TABLE:
            self.assertEqual(asm1(src), want, src)

    def test_errors(self):
        for src in ("XF TX=Q", "XF RX=ADR", "XF P=2", "XF N=16", "XF N=-1", "XF FOO=1",
                    "XF TX=X TX=ADR", "XF TX", "XF BAR", "XF CRC CRC", "XF RX=CRC"):
            err(src + "\n")


class TestJmp(unittest.TestCase):
    def test_all_conditions(self):
        names = ["ALWAYS", "XZ", "XNZ", "XDEC", "YDEC", "XEQY", "XNEY", "DATH", "DATL",
                 "TXE", "TXNE", "RXERR", "CRCBAD", "ARB", "TMO", "EOP"]
        for code, name in enumerate(names):
            want = 0x4000 | (code << 8) | 0x7F
            self.assertEqual(asm1("JMP %s, 0x7F" % name), want, name)
            self.assertEqual(asm1("jmp %s, 127" % name.lower()), want, name)
            self.assertEqual(asm1("JMP %s 127" % name), want, name)

    def test_unconditional(self):
        self.assertEqual(asm1("JMP 5"), 0x4005)
        self.assertEqual(asm1("JMP 0"), 0x4000)
        self.assertEqual(asm1("JMP 0x7F"), 0x407F)
        self.assertEqual(asm1("JMP XNZ, 0x10"), 0x4210)

    def test_labels(self):
        src = "top: NOP\nNOP\nJMP top\nJMP XDEC, end\nNOP\nend: HALT\n"
        p = peasm.assemble(src)
        self.assertEqual(p.words, [0x0000, 0x0000, 0x4000, 0x4305, 0x0000, 0xF000])

    def test_label_expression(self):
        src = "a: NOP\nNOP\nJMP a+1\n"
        self.assertEqual(peasm.assemble(src).words[2], 0x4001)

    def test_range(self):
        self.assertEqual(asm1("JMP 127"), 0x407F)
        err("JMP 128\n")                      # depth 128
        err("JMP -1\n")
        self.assertEqual(asm1("JMP 200", depth=256), 0x40C8)
        err("JMP 256\n", depth=512)           # 8-bit field
        err("JMP FOO, 3\n")
        err("JMP\n")

    def test_undefined_label(self):
        e = err("NOP\nJMP nowhere\n")
        self.assertEqual(e[0][0], 2)
        self.assertIn("undefined symbol 'nowhere'", e[0][1])


class TestRegOps(unittest.TestCase):
    def test_ld(self):
        self.assertEqual(asm1("LD X, 0x12"), 0x5012)
        self.assertEqual(asm1("LD Y, 0xFF"), 0x51FF)
        self.assertEqual(asm1("LD X, 0"), 0x5000)
        self.assertEqual(asm1("LD Y, 7"), 0x5107)
        self.assertEqual(asm1("ld y,3+4"), 0x5107)
        self.assertEqual(asm1("LD X 9"), 0x5009)
        for src in ("LD X, 256", "LD X, -1", "LD Z, 1", "LD X", "LD", "LD 3, X"):
            err(src + "\n")

    def test_mov(self):
        self.assertEqual(asm1("PULL"), 0x6000)
        self.assertEqual(asm1("PUSH"), 0x6100)
        self.assertEqual(asm1("PULL X"), 0x6000)
        self.assertEqual(asm1("PUSH X"), 0x6100)
        self.assertEqual(asm1("MOV X, Y"), 0x6200)
        self.assertEqual(asm1("MOV Y, X"), 0x6300)
        self.assertEqual(asm1("MOV X, ADR"), 0x6400)
        self.assertEqual(asm1("mov x,adr"), 0x6400)
        for src in ("MOV", "MOV X, X", "MOV ADR, X", "MOV Y, ADR", "PULL Y", "PUSH 3"):
            err(src + "\n")

    def test_irq(self):
        self.assertEqual(asm1("IRQ 0"), 0x7000)
        self.assertEqual(asm1("IRQ 2"), 0x7002)
        self.assertEqual(asm1("IRQ 3, WAIT"), 0x7103)
        self.assertEqual(asm1("irq 1,wait"), 0x7101)
        for src in ("IRQ 4", "IRQ", "IRQ 1, FOO", "IRQ -1", "IRQ 1, WAIT, 2"):
            err(src + "\n")

    def test_ctl(self):
        table = [("CTL CRCINIT0", 0x8001), ("CTL CRCINIT1", 0x8003), ("CTL CODERST", 0x8004),
                 ("CTL CLRERR", 0x8008), ("CTL AUTORX_ON", 0x8010), ("CTL AUTORX_OFF", 0x8020),
                 ("CTL RXFLUSH", 0x8040), ("CTL ABORT", 0x8080),
                 ("CTL CRCINIT1, CLRERR", 0x800B), ("CTL CODERST CLRERR", 0x800C),
                 ("CTL ABORT, RXFLUSH, CODERST", 0x80C4), ("ctl abort", 0x8080),
                 ("CTL 0x81", 0x8081)]
        for src, want in table:
            self.assertEqual(asm1(src), want, src)
        for src in ("CTL", "CTL BOGUS", "CTL 256", "CTL CRCINIT0, BOGUS"):
            err(src + "\n")

    def test_call(self):
        self.assertEqual(asm1("CALL 0x10"), 0x9010)
        self.assertEqual(asm1("CALL 0"), 0x9000)
        self.assertEqual(asm1("CALL 127"), 0x907F)
        p = peasm.assemble("CALL sub\nHALT\nsub: RET\n")
        self.assertEqual(p.words, [0x9002, 0xF000, 0xA000])
        err("CALL 128\n")
        err("CALL\n")
        err("CALL nosuch\n")


class TestNoOperandErrors(unittest.TestCase):
    def test_extra_operands(self):
        for src in ("NOP 1", "HALT now", "RET 3"):
            err(src + "\n")


class TestDirectives(unittest.TestCase):
    def test_equ(self):
        src = ".equ N 5\n.equ M, N*2\nLD X, N\nLD Y, M+1\n"
        self.assertEqual(peasm.assemble(src).words, [0x5005, 0x510B])

    def test_equ_case_sensitive_symbols_and_keyword_names(self):
        src = ".equ BITS 8\nXF TX=FIFO N=BITS\n"
        self.assertEqual(peasm.assemble(src).words, [0x3808])

    def test_numbers(self):
        for src, want in (("LD X, 10", 10), ("LD X, 0x1F", 31), ("LD X, 0b1010", 10),
                          ("LD X, 0XfF", 255), ("LD X, 0b1111_0000", 240), ("LD X, 1_0", 10)):
            self.assertEqual(asm1(src), 0x5000 | want, src)

    def test_expressions(self):
        cases = [("1+2", 3), ("7-2-1", 4), ("1<<4", 16), ("0x80>>3", 16), ("3|4", 7),
                 ("7&5", 5), ("(1+2)<<2", 12), ("1|2<<2", 9), ("(1|2)<<2", 12),
                 ("0xF0&0x3C|1", 0x31), ("-1+2", 1), ("2*3+1", 7), ("6^3", 5),
                 ("~0&0xFF", 255), ("1 << 2 | 1", 5), ("((4))", 4)]
        for expr, want in cases:
            self.assertEqual(asm1("LD X, %s" % expr), 0x5000 | want, expr)
        err("LD X, (1+2\n")
        err("LD X, 1+\n")
        err("LD X, 1 2\n")
        err("LD X, 0x\n")
        err("LD X, 12abc\n")
        err("LD X, 1 $ 2\n")

    def test_word(self):
        self.assertEqual(asm1(".word 0x1234"), 0x1234)
        self.assertEqual(asm1(".word 0xFFFF"), 0xFFFF)
        self.assertEqual(asm1(".word -1"), 0xFFFF)
        err(".word 0x10000\n")
        err(".word\n")

    def test_org(self):
        p = peasm.assemble("NOP\n.org 4\nHALT\n")
        self.assertEqual(p.words, [0, 0, 0, 0, 0xF000])
        p = peasm.assemble("start: JMP main\n.org 0x10\nmain: HALT\n")
        self.assertEqual(p.words[0], 0x4010)
        self.assertEqual(len(p.words), 0x11)
        self.assertEqual(peasm.assemble(".equ A 3\n.org A+1\nHALT\n").words, [0, 0, 0, 0, 0xF000])
        err("NOP\nNOP\n.org 1\n")           # backwards
        err(".org 129\nNOP\n")               # beyond depth
        err(".org 128\nNOP\n")               # no room for the NOP

    def test_label_forms(self):
        p = peasm.assemble("a:\nb: c: NOP\nJMP a\nJMP b\nJMP c\n")
        self.assertEqual(p.words, [0, 0x4000, 0x4000, 0x4000])
        p = peasm.assemble("lbl: HALT ; comment\n")
        self.assertEqual(p.symbols["lbl"], 0)

    def test_comments(self):
        src = "; full line\n# hash\n// slashes\nNOP ; a\nNOP # b\nNOP // c\n   \n"
        self.assertEqual(peasm.assemble(src).words, [0, 0, 0])

    def test_padding_and_depth(self):
        p = peasm.assemble("HALT\n", pad_words=8)
        self.assertEqual(p.words, [0xF000] + [0] * 7)
        err("NOP\nNOP\nNOP\n", pad_words=2)
        err("NOP\n", pad_words=200)
        err("NOP\nNOP\nNOP\n", depth=2)
        p = peasm.assemble("NOP\n" * 128)
        self.assertEqual(len(p.words), 128)
        err("NOP\n" * 129)
        self.assertEqual(len(peasm.assemble("", pad_words=4).words), 4)


class TestErrors(unittest.TestCase):
    def test_unknown_mnemonic(self):
        e = err("NOP\nFROB 3\n")
        self.assertEqual(e, [(2, "unknown mnemonic 'FROB'")])

    def test_unknown_directive(self):
        e = err(".bogus 3\n")
        self.assertEqual(e[0][0], 1)
        self.assertIn("unknown directive", e[0][1])

    def test_duplicate_label(self):
        e = err("a: NOP\nNOP\na: NOP\n")
        self.assertEqual(e[0][0], 3)
        self.assertIn("duplicate label", e[0][1])
        self.assertIn("line 1", e[0][1])

    def test_duplicate_equ(self):
        e = err(".equ A 1\n.equ A 2\n")
        self.assertEqual(e[0][0], 2)

    def test_equ_label_clash(self):
        err("a: NOP\n.equ a 3\n")

    def test_equ_forward_ref(self):
        err(".equ A B\n.equ B 1\n")

    def test_multiple_errors_with_lines(self):
        e = err("NOP\nBAD1\nLD X, 300\nJMP nope\nHALT\n")
        self.assertEqual([x[0] for x in e], [2, 3, 4])

    def test_jmp_cond_without_target_hint(self):
        e = err("JMP XNZ\n")
        self.assertIn("undefined symbol 'XNZ'", e[0][1])
        self.assertIn("needs a target", e[0][1])

    def test_program_too_long_reports_line(self):
        e = err("NOP\n" * 3, depth=2)
        self.assertEqual(e[0][0], 3)


class TestListingAndOutputs(unittest.TestCase):
    def test_listing(self):
        p = peasm.assemble("; hi\nstart: SET DAT=0\n  HALT\n")
        self.assertEqual(p.listing[0].strip(), "; hi")
        self.assertTrue(p.listing[1].startswith("000  1101  start: SET DAT=0"))
        self.assertTrue(p.listing[2].startswith("001  F000  "))

    def test_hex_format(self):
        self.assertEqual(peasm.format_hex([0x1101, 0xF000, 0]), "1101\nF000\n0000\n")

    def test_verilog_format(self):
        v = peasm.format_verilog([0x1101, 0xF000], "x.pasm")
        self.assertIn("pm_word[0] = 16'h1101;", v)
        self.assertIn("pm_word[1] = 16'hf000;", v)


class TestCli(unittest.TestCase):
    def run_cli(self, args):
        return subprocess.run([sys.executable, "-I", os.path.join(HERE, "peasm.py")] + args,
                              capture_output=True, text=True)

    def test_cli_roundtrip(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "p.pasm")
            with open(src, "w") as f:
                f.write("SET DAT=0\nWAIT TICKS 3\nHALT\n")
            hexf, lst, vh = (os.path.join(d, n) for n in ("o.hex", "o.lst", "o.vh"))
            r = self.run_cli([src, "-o", hexf, "-l", lst, "--verilog", vh, "--words", "6"])
            self.assertEqual(r.returncode, 0, r.stderr)
            with open(hexf) as f:
                self.assertEqual(f.read().split(), ["1101", "2003", "F000", "0000", "0000", "0000"])
            with open(lst) as f:
                self.assertIn("1101", f.read())
            with open(vh) as f:
                self.assertIn("pm_word[2] = 16'hf000;", f.read())

    def test_cli_error_exit_code(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "bad.pasm")
            out = os.path.join(d, "bad.hex")
            with open(src, "w") as f:
                f.write("NOP\nFROB\n")
            r = self.run_cli([src, "-o", out])
            self.assertEqual(r.returncode, 1)
            self.assertIn(":2: error: unknown mnemonic 'FROB'", r.stderr)
            self.assertFalse(os.path.exists(out))

    def test_cli_missing_file(self):
        r = self.run_cli(["/nonexistent/nofile.pasm"])
        self.assertEqual(r.returncode, 1)

    def test_cli_depth_option(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "p.pasm")
            with open(src, "w") as f:
                f.write("JMP 100\n")
            self.assertEqual(self.run_cli([src, "-o", os.path.join(d, "a.hex"), "--depth", "64"]).returncode, 1)
            self.assertEqual(self.run_cli([src, "-o", os.path.join(d, "a.hex"), "--depth", "128"]).returncode, 0)


class TestExamples(unittest.TestCase):
    """The documentation examples must assemble."""

    def test_uart_tx_loop(self):
        src = """
        .equ BYTES 4
            LD X, BYTES-1
        loop:
            XF TX=FIFO
            JMP XDEC, loop
            WAIT TXIDLE
            HALT
        """
        p = peasm.assemble(src)
        self.assertEqual(p.words, [0x5003, 0x3800, 0x4301, 0x2800, 0xF000])

    def test_i2c_write(self):
        src = """
            SET DAT=Z, CLK=Z
            WAIT CELLS 4
            SET DAT=0           ; START
            WAIT CELLS 1
            SET CLK=0
            XF TX=X N=8
            XF RX=DROP N=1      ; ACK cell
            JMP ARB, fail
            SET DAT=0
            SET CLK=Z
            WAIT CELLS 1
            SET DAT=Z           ; STOP
            HALT
        fail: HALT
        """
        p = peasm.assemble(src)
        self.assertEqual(p.words, [0x1550, 0x2204, 0x1101, 0x2201, 0x1404, 0x3908, 0x3481,
                                   0x4D0D, 0x1101, 0x1440, 0x2201, 0x1110, 0xF000, 0xF000])
        self.assertEqual(p.symbols["fail"], 13)


class TestDocExamples(unittest.TestCase):
    """Every ```pasm block in 03_assembler.md must assemble."""

    def test_doc_blocks(self):
        import re
        doc = os.path.join(HERE, "..", "docs", "03_assembler.md")
        if not os.path.exists(doc):
            self.skipTest("doc not found")
        with open(doc, encoding="utf-8") as f:
            text = f.read()
        blocks = re.findall(r"```pasm[ \t]*\r?\n(.*?)```", text, re.S)
        self.assertGreaterEqual(len(blocks), 4)
        for b in blocks:
            p = peasm.assemble(b)
            self.assertGreater(len(p.words), 3)

    def test_label_named_like_condition(self):
        p = peasm.assemble("eop: NOP\nJMP eop\nJMP EOP, eop\n")
        self.assertEqual(p.words, [0, 0x4000, 0x4F00])


# ---------------------------------------------------------------------------
# Review additions: independent reference decoder, exact doc-example images,
# robustness (fuzz), CLI file handling
# ---------------------------------------------------------------------------

def ref_fields(word):
    """Independent field extraction written straight from the spec section 7 table
    (does not share any table with peasm.py)."""
    op = (word >> 12) & 0xF
    if op == 0x1:
        return ("SET", (word >> 8) & 0xF, (word >> 4) & 0xF, word & 0xF)
    if op == 0x2:
        return ("WAIT", (word >> 9) & 7, (word >> 8) & 1, word & 0xFF)
    if op == 0x3:
        return ("XF", (word >> 11) & 1, (word >> 10) & 1, (word >> 8) & 3, (word >> 6) & 3,
                (word >> 5) & 1, (word >> 4) & 1, word & 0xF)
    if op == 0x4:
        return ("JMP", (word >> 8) & 0xF, word & 0xFF)
    if op == 0x5:
        return ("LD", (word >> 8) & 1, word & 0xFF)
    if op == 0x6:
        return ("MOV", (word >> 8) & 0xF)
    if op == 0x7:
        return ("IRQ", (word >> 8) & 1, word & 3)
    if op == 0x8:
        return ("CTL", word & 0xFF)
    if op == 0x9:
        return ("CALL", word & 0xFF)
    return ("NOP",) if op == 0 else (("RET",) if op == 0xA else (("HALT",) if op == 0xF else ("ILLEGAL",)))


class TestReferenceRoundTrip(unittest.TestCase):
    """Random field values -> source text -> assemble -> independent decode -> same fields.
    Unused (don't care) bits must be zero."""

    SEED = int(os.environ.get("PEASM_SEED", "12345"))
    N = 400

    def setUp(self):
        import random
        self.rng = random.Random(self.SEED)

    def test_set_named_and_raw(self):
        names = ["DAT", "AUX", "CLK", "CS"]
        vals = ["0", "1", "Z"]
        for _ in range(self.N):
            mask = self.rng.randint(1, 15)
            items, lvl, oe = [], 0, 0
            for i in range(4):
                if mask >> i & 1:
                    v = self.rng.choice(vals)
                    items.append("%s=%s" % (names[i], v))
                    lvl |= (v in ("1", "Z")) << i
                    oe |= (v in ("0", "1")) << i
            self.rng.shuffle(items)
            w = asm1("SET " + ", ".join(items))
            self.assertEqual(ref_fields(w), ("SET", mask, lvl, oe), items)
            lv, o = self.rng.randint(0, 15), self.rng.randint(0, 15)
            w = asm1("SET %d, %d, %d" % (mask, lv, o))
            self.assertEqual(ref_fields(w), ("SET", mask, lv, o))

    def test_wait(self):
        srcs = {"TICKS": 0, "CELLS": 1, "CYCLES": 6}
        for _ in range(self.N):
            name = self.rng.choice(sorted(srcs))
            a = self.rng.randint(0, 255)
            self.assertEqual(ref_fields(asm1("WAIT %s %d" % (name, a))), ("WAIT", srcs[name], 0, a))
            pad, pol = self.rng.randint(0, 15), self.rng.randint(0, 1)
            self.assertEqual(ref_fields(asm1("WAIT PIN %d, %d" % (pad, pol))), ("WAIT", 2, pol, pad))
            n = self.rng.randint(0, 3)
            self.assertEqual(ref_fields(asm1("WAIT IRQCLR %d" % n)), ("WAIT", 5, 0, n))
        for name, s in (("TXNE", 3), ("TXIDLE", 4), ("RXIDLE", 7)):
            self.assertEqual(ref_fields(asm1("WAIT " + name)), ("WAIT", s, 0, 0))

    def test_xf(self):
        tx_n = ["FIFO", "X", "ADR", "CRC"]
        rx_n = ["FIFO", "X", "DROP"]
        for _ in range(self.N):
            parts = []
            t = self.rng.randint(0, 1)
            r = self.rng.randint(0, 1)
            ss = self.rng.randint(0, 3) if t else 0
            dd = self.rng.randint(0, 2) if r else 0
            p = self.rng.randint(0, 1)
            c = self.rng.randint(0, 1)
            n = self.rng.randint(0, 15)
            if t:
                parts.append("TX=" + tx_n[ss])
            if r:
                parts.append("RX=" + rx_n[dd])
            parts.append("P=%d" % p)
            parts.append("N=%d" % n)
            if c:
                parts.append("CRC")
            self.rng.shuffle(parts)
            sep = self.rng.choice([" ", ", ", ","])
            w = asm1("XF " + sep.join(parts))
            self.assertEqual(ref_fields(w), ("XF", t, r, ss, dd, p, c, n), parts)

    def test_jmp_ld_irq_ctl_call(self):
        for _ in range(self.N):
            c, a = self.rng.randint(0, 15), self.rng.randint(0, 127)
            names = ["ALWAYS", "XZ", "XNZ", "XDEC", "YDEC", "XEQY", "XNEY", "DATH", "DATL",
                     "TXE", "TXNE", "RXERR", "CRCBAD", "ARB", "TMO", "EOP"]
            self.assertEqual(ref_fields(asm1("JMP %s, %d" % (names[c], a))), ("JMP", c, a))
            r, i = self.rng.randint(0, 1), self.rng.randint(0, 255)
            self.assertEqual(ref_fields(asm1("LD %s, %d" % ("XY"[r], i))), ("LD", r, i))
            n, w = self.rng.randint(0, 3), self.rng.randint(0, 1)
            self.assertEqual(ref_fields(asm1("IRQ %d%s" % (n, ", WAIT" if w else ""))), ("IRQ", w, n))
            b = self.rng.randint(1, 255)
            self.assertEqual(ref_fields(asm1("CTL %d" % b)), ("CTL", b))
            self.assertEqual(ref_fields(asm1("CALL %d" % a)), ("CALL", a))
        self.assertEqual(ref_fields(asm1("JMP TIMEOUT, 3")), ("JMP", 14, 3))   # spec spelling

    def test_mov(self):
        self.assertEqual([ref_fields(asm1(s)) for s in ("PULL", "PUSH", "MOV X,Y", "MOV Y,X", "MOV X,ADR")],
                         [("MOV", f) for f in (0, 1, 2, 3, 4)])


class TestExactDocImages(unittest.TestCase):
    """Hand-computed images of the documentation examples (a mis-encoded example is caught)."""

    @staticmethod
    def doc_blocks():
        import re
        doc = os.path.join(HERE, "..", "docs", "03_assembler.md")
        with open(doc, encoding="utf-8") as f:
            text = f.read()
        return re.findall(r"```pasm[ \t]*\r?\n(.*?)```", text, re.S)

    def test_images(self):
        want = [
            # 6.1 UART
            [0x500F, 0x3800, 0x4301, 0x2800, 0x7000, 0xF000],
            # 6.2 SPI
            [0x1D0D, 0x1888, 0x2201, 0x5003, 0x3C00, 0x4304, 0x2800, 0x2201, 0x1808, 0x7000, 0xF000],
            # 6.3 I2C (nack = 20, stop = 14, data = 10)
            [0x1550, 0x2204, 0x1101, 0x2202, 0x1404, 0x50A0, 0x3908, 0x3441, 0x4214, 0x5102,
             0x3808, 0x3441, 0x4214, 0x440A, 0x1101, 0x1440, 0x2202, 0x1110, 0x7000, 0xF000,
             0x8008, 0x7001, 0x400E],
            # 6.4 USB sketch
            [0x1313, 0x8004, 0x5080, 0x3908, 0x50C3, 0x3908, 0x8001, 0x5101, 0x3818, 0x4408,
             0x3B00, 0x2800, 0x1303, 0x2202, 0x1313, 0x2201, 0x1330, 0x7000, 0xF000],
        ]
        blocks = self.doc_blocks()
        self.assertEqual(len(blocks), len(want))
        for b, w in zip(blocks, want):
            self.assertEqual(["%04X" % x for x in peasm.assemble(b).words], ["%04X" % x for x in w])

    def test_doc_listing_example(self):
        p = peasm.assemble("    LD X, 3\nnext: XF TX=FIFO\n    JMP XDEC, next\n    HALT\n")
        self.assertEqual(p.listing, ["000  5003      LD X, 3", "001  3800  next: XF TX=FIFO",
                                     "002  4301      JMP XDEC, next", "003  F000      HALT"])


class TestRobustness(unittest.TestCase):
    """Garbage input must only ever produce AsmFailed (never a Python traceback)."""

    def test_fuzz_no_crash(self):
        import random
        rng = random.Random(4242)
        toks = ["NOP", "HALT", "RET", "SET", "WAIT", "XF", "JMP", "LD", "PULL", "PUSH", "MOV", "IRQ",
                "CTL", "CALL", ".word", ".equ", ".org", "DAT", "CLK", "=", "0", "1", "Z", "X", "Y",
                "ADR", "TX", "RX", "P", "N", "CRC", "FIFO", "TICKS", "PIN", ",", "5", "0x1F", "0b11",
                "(", ")", "+", "-", "*", "~", "<<", ">>", "|", "&", "^", "lbl", "lbl:", ":", ";", "#",
                "//", "XDEC", "-1", "256", "9" * 40, "$", "\u00e9", "\r", "\t"]
        for _ in range(4000):
            line = " ".join(rng.choice(toks) for _ in range(rng.randint(1, 8)))
            try:
                peasm.assemble(line + "\nlbl: NOP\n")
            except peasm.AsmFailed:
                pass

    def test_deep_nesting(self):
        e = err("LD X, " + "(" * 5000 + "1" + ")" * 5000 + "\n")
        self.assertIn("too deeply", e[0][1])
        err("LD X, " + "-" * 5000 + "1\n")

    def test_huge_number(self):
        err("LD X, " + "9" * 5000 + "\n")


class TestSyntaxCorners(unittest.TestCase):
    def test_xf_spaces_around_equals(self):
        self.assertEqual(asm1("XF TX = X , RX = DROP N = 8"), 0x3D88)
        self.assertEqual(asm1("XF N = 15"), 0x300F)

    def test_ctl_expressions_and_lists(self):
        self.assertEqual(asm1("CTL 0x10 | 0x20"), 0x8030)
        self.assertEqual(asm1("CTL 1 + 2"), 0x8003)
        self.assertEqual(asm1("CTL ABORT RXFLUSH"), 0x80C0)
        self.assertEqual(asm1("CTL 0x10 0x20"), 0x8030)
        self.assertEqual(asm1("CTL CLRERR, 0x10 | 1"), 0x8019)
        self.assertEqual(asm1("CTL 0x30"), 0x8030)
        p = peasm.assemble(".equ M 0x30\nCTL M, CLRERR\n")
        self.assertEqual(p.words, [0x8038])
        for src in ("CTL 1 +", "CTL ABORT |", "CTL BOGUS 1", "CTL 255 + 1", "CTL ,"):
            err(src + "\n")

    def test_error_lines_and_messages(self):
        cases = [("NOP\nWAIT TICKS 256\n", 2, "out of range 0..255"),
                 ("NOP\nNOP\nSET DAT=2\n", 3, "bad value '2'"),
                 ("XF TX=Q\n", 1, "bad XF TX source"),
                 ("XF N=16\n", 1, "out of range 0..15"),
                 ("LD Z, 1\n", 1, "destination must be X or Y"),
                 ("IRQ 4\n", 1, "out of range 0..3"),
                 ("WAIT IRQCLR 4\n", 1, "out of range 0..3"),
                 ("MOV ADR, X\n", 1, "bad MOV operands"),
                 ("JMP 200\n", 1, "out of range 0..127"),
                 ("CALL 128\n", 1, "out of range 0..127"),
                 ("NOP\n.org 1\nNOP\n.org 1\n", 4, "moves backwards"),
                 (".word 0x10000\n", 1, "does not fit 16 bits")]
        for src, line, frag in cases:
            e = err(src)
            self.assertEqual(e[0][0], line, src)
            self.assertIn(frag, e[0][1], src)

    def test_jmp_boundaries(self):
        self.assertEqual(asm1("JMP 255", depth=256), 0x40FF)
        self.assertEqual(asm1("CALL 255", depth=256), 0x90FF)
        err("JMP 256\n", depth=256)
        # label at the last word of a full memory
        p = peasm.assemble("JMP last\n" + "NOP\n" * 126 + "last: HALT\n")
        self.assertEqual((p.words[0], len(p.words)), (0x407F, 128))

    def test_crlf_source(self):
        p = peasm.assemble("a: NOP\r\nJMP a\r\n; c\r\n")
        self.assertEqual(p.words, [0, 0x4000])


class TestCliFiles(unittest.TestCase):
    def run_cli(self, args):
        return subprocess.run([sys.executable, "-I", os.path.join(HERE, "peasm.py")] + args,
                              capture_output=True, text=True)

    def test_outputs_use_lf_only(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "p.pasm")
            with open(src, "w", newline="\r\n") as f:
                f.write("a: NOP\nJMP a\n")
            hexf, lst, vh = (os.path.join(d, n) for n in ("o.hex", "o.lst", "o.vh"))
            r = self.run_cli([src, "-o", hexf, "-l", lst, "--verilog", vh])
            self.assertEqual(r.returncode, 0, r.stderr)
            for path in (hexf, lst, vh):
                with open(path, "rb") as f:
                    data = f.read()
                self.assertNotIn(b"\r", data, path)
            with open(hexf, "rb") as f:
                self.assertEqual(f.read(), b"0000\n4000\n")

    def test_unwritable_output_is_clean_error(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "p.pasm")
            with open(src, "w") as f:
                f.write("NOP\n")
            r = self.run_cli([src, "-o", os.path.join(d, "no_such_dir", "o.hex")])
            self.assertEqual(r.returncode, 1)
            self.assertNotIn("Traceback", r.stderr)
            self.assertIn("cannot write", r.stderr)

    def test_non_utf8_source_is_clean_error(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "p.pasm")
            with open(src, "wb") as f:
                f.write(b"NOP ; caf\xe9\n")
            out = os.path.join(d, "o.hex")
            r = self.run_cli([src, "-o", out])
            self.assertEqual(r.returncode, 1)
            self.assertNotIn("Traceback", r.stderr)
            self.assertFalse(os.path.exists(out))

    def test_words_and_depth_errors_exit_1(self):
        with tempfile.TemporaryDirectory() as d:
            src = os.path.join(d, "p.pasm")
            with open(src, "w") as f:
                f.write("NOP\nNOP\nNOP\n")
            out = os.path.join(d, "o.hex")
            self.assertEqual(self.run_cli([src, "-o", out, "--words", "2"]).returncode, 1)
            self.assertEqual(self.run_cli([src, "-o", out, "--words", "200"]).returncode, 1)
            self.assertFalse(os.path.exists(out))
            self.assertEqual(self.run_cli([src, "-o", out, "--words", "128"]).returncode, 0)
            with open(out) as f:
                self.assertEqual(len(f.read().split()), 128)



if __name__ == "__main__":
    unittest.main(verbosity=1)
