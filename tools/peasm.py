#!/usr/bin/env python3
"""peasm - assembler for the Protocol Emulator engine ISA (PE-ARCH-001 section 7).

Dependency-free, Python 3.  Usage:

    python peasm.py in.pasm -o out.hex [-l listing.lst] [--words N]
                    [--depth D] [--verilog out.vh]

Output .hex   one 4-hex-digit word per line, $readmemh compatible, no address markers.
Listing       "AAA  HHHH  source line" (address, word, original source text).
--verilog     lines "pm_word[0] = 16'h1234;" for inclusion in testbenches.
--words N     pad the image with NOP (0x0000) up to N words.
--depth D     program-memory depth used for address checking (default 128).

The encodings follow spec section 7 and are normative; see
docs/03_assembler.md for the full language reference.

Exit code: 0 on success, 1 on any assembly error (nothing is written).
"""

import argparse
import os
import re
import sys

DEFAULT_DEPTH = 128
MAX_JMP_ADDR = 255          # JMP / CALL carry an 8-bit address field

# ---------------------------------------------------------------------------
# Tables (spec section 7)
# ---------------------------------------------------------------------------

LINES = {"DAT": 0, "AUX": 1, "CLK": 2, "CS": 3, "L0": 0, "L1": 1, "L2": 2, "L3": 3}

WAIT_SRC = {"TICKS": 0, "CELLS": 1, "PIN": 2, "TXNE": 3,
            "TXIDLE": 4, "IRQCLR": 5, "CYCLES": 6, "RXIDLE": 7}
WAIT_NOARG = ("TXNE", "TXIDLE", "RXIDLE")

JMP_COND = {"ALWAYS": 0, "XZ": 1, "XNZ": 2, "XDEC": 3, "YDEC": 4, "XEQY": 5,
            "XNEY": 6, "DATH": 7, "DATL": 8, "TXE": 9, "TXNE": 10, "RXERR": 11,
            "CRCBAD": 12, "ARB": 13, "TMO": 14, "TIMEOUT": 14, "EOP": 15}

XF_TX = {"FIFO": 0, "X": 1, "ADR": 2, "CRC": 3}
XF_RX = {"FIFO": 0, "X": 1, "DROP": 2}

CTL_FLAGS = {"CRCINIT0": 0x01, "CRCINIT1": 0x03, "CODERST": 0x04, "CLRERR": 0x08,
             "AUTORX_ON": 0x10, "AUTORX_OFF": 0x20, "RXFLUSH": 0x40, "ABORT": 0x80}

MOV_FN = {"X,Y": 2, "Y,X": 3, "X,ADR": 4}

OP_NOP, OP_SET, OP_WAIT, OP_XF, OP_JMP, OP_LD, OP_MOV, OP_IRQ, OP_CTL, OP_CALL, \
    OP_RET = 0x0, 0x1, 0x2, 0x3, 0x4, 0x5, 0x6, 0x7, 0x8, 0x9, 0xA
OP_HALT = 0xF


class AsmError(Exception):
    """A single assembly error attached to a source line."""

    def __init__(self, line, msg):
        Exception.__init__(self, msg)
        self.line = line
        self.msg = msg

    def format(self, filename):
        return "%s:%d: error: %s" % (filename, self.line, self.msg)


class AsmFailed(Exception):
    """Raised by assemble() when one or more errors were found."""

    def __init__(self, errors, filename):
        self.errors = errors
        self.filename = filename
        Exception.__init__(self, "\n".join(e.format(filename) for e in errors))


class Program(object):
    """Assembler result."""

    def __init__(self, words, listing, symbols):
        self.words = words          # list of 16-bit ints, address 0 .. n-1
        self.listing = listing      # list of strings
        self.symbols = symbols      # dict name -> int


# ---------------------------------------------------------------------------
# Constant expression evaluator
# ---------------------------------------------------------------------------

_TOK = re.compile(r"\s*(0[xX][0-9a-fA-F_]+|0[bB][01_]+|[0-9][A-Za-z0-9_]*|"
                  r"[A-Za-z_][A-Za-z0-9_]*|<<|>>|[-+|&^~*()])")


class _Expr(object):
    def __init__(self, text, symbols, lineno):
        self.text = text
        self.symbols = symbols
        self.lineno = lineno
        self.toks = []
        pos = 0
        s = text.rstrip()
        while pos < len(s):
            m = _TOK.match(s, pos)
            if not m:
                raise AsmError(lineno, "bad character %r in expression '%s'" % (s[pos:].strip()[0], text))
            self.toks.append(m.group(1))
            pos = m.end()
        self.i = 0

    def peek(self):
        return self.toks[self.i] if self.i < len(self.toks) else None

    def take(self):
        t = self.peek()
        self.i += 1
        return t

    def parse(self):
        if not self.toks:
            raise AsmError(self.lineno, "missing expression")
        v = self.p_or()
        if self.peek() is not None:
            raise AsmError(self.lineno, "unexpected '%s' in expression '%s'" % (self.peek(), self.text))
        return v

    def p_or(self):
        v = self.p_xor()
        while self.peek() == "|":
            self.take()
            v |= self.p_xor()
        return v

    def p_xor(self):
        v = self.p_and()
        while self.peek() == "^":
            self.take()
            v ^= self.p_and()
        return v

    def p_and(self):
        v = self.p_shift()
        while self.peek() == "&":
            self.take()
            v &= self.p_shift()
        return v

    def p_shift(self):
        v = self.p_add()
        while self.peek() in ("<<", ">>"):
            op = self.take()
            n = self.p_add()
            if n < 0 or n > 64:
                raise AsmError(self.lineno, "shift count %d out of range 0..64" % n)
            v = (v << n) if op == "<<" else (v >> n)
        return v

    def p_add(self):
        v = self.p_mul()
        while self.peek() in ("+", "-"):
            op = self.take()
            r = self.p_mul()
            v = v + r if op == "+" else v - r
        return v

    def p_mul(self):
        v = self.p_unary()
        while self.peek() == "*":
            self.take()
            v *= self.p_unary()
        return v

    def p_unary(self):
        t = self.peek()
        if t == "-":
            self.take()
            return -self.p_unary()
        if t == "+":
            self.take()
            return self.p_unary()
        if t == "~":
            self.take()
            return ~self.p_unary()
        return self.p_primary()

    def p_primary(self):
        t = self.take()
        if t is None:
            raise AsmError(self.lineno, "incomplete expression '%s'" % self.text)
        if t == "(":
            v = self.p_or()
            if self.take() != ")":
                raise AsmError(self.lineno, "missing ')' in expression '%s'" % self.text)
            return v
        if t[0].isdigit():
            try:
                clean = t.replace("_", "")
                if clean[:2].lower() == "0x":
                    return int(clean[2:], 16)
                if clean[:2].lower() == "0b":
                    return int(clean[2:], 2)
                return int(clean, 10)
            except ValueError:
                raise AsmError(self.lineno, "bad number '%s'" % t)
        if t[0].isalpha() or t[0] == "_":
            if t in self.symbols:
                return self.symbols[t]
            hint = ""
            if t.upper() in JMP_COND and t.upper() != "ALWAYS":
                hint = " (condition '%s' needs a target address or label)" % t.upper()
            raise AsmError(self.lineno, "undefined symbol '%s'%s" % (t, hint))
        raise AsmError(self.lineno, "unexpected '%s' in expression '%s'" % (t, self.text))


def eval_expr(text, symbols, lineno):
    try:
        return _Expr(text, symbols, lineno).parse()
    except RecursionError:
        raise AsmError(lineno, "expression nested too deeply")


def eval_range(text, symbols, lineno, lo, hi, what):
    v = eval_expr(text, symbols, lineno)
    if v < lo or v > hi:
        raise AsmError(lineno, "%s %d out of range %d..%d" % (what, v, lo, hi))
    return v


# ---------------------------------------------------------------------------
# Statement encoders (pass 2)
# ---------------------------------------------------------------------------

def _split_commas(s):
    s = s.strip()
    if not s:
        return []
    return [p.strip() for p in s.split(",")]


def _no_operands(mn, operands, lineno):
    if operands.strip():
        raise AsmError(lineno, "%s takes no operands (got '%s')" % (mn, operands.strip()))


_KV = re.compile(r"\s*([A-Za-z_][A-Za-z0-9_]*)\s*=\s*([A-Za-z0-9_]+)\s*(?:,|\s|$)")


def _enc_set(operands, syms, ln):
    if "=" in operands:
        pos = 0
        mask = lvl = oe = 0
        seen = set()
        s = operands.strip()
        if not s:
            raise AsmError(ln, "SET needs at least one line=value")
        while pos < len(s):
            m = _KV.match(s, pos)
            if not m:
                raise AsmError(ln, "bad SET operand near '%s' (expected LINE=0|1|Z)" % s[pos:].strip())
            pos = m.end()
            name, val = m.group(1).upper(), m.group(2).upper()
            if name not in LINES:
                raise AsmError(ln, "unknown line '%s' in SET (use DAT, AUX, CLK, CS)" % m.group(1))
            bit = 1 << LINES[name]
            if bit in seen:
                raise AsmError(ln, "line '%s' set twice in one SET" % name)
            seen.add(bit)
            if val == "0":
                mask |= bit
                oe |= bit
            elif val == "1":
                mask |= bit
                lvl |= bit
                oe |= bit
            elif val == "Z":
                mask |= bit
                lvl |= bit
            else:
                raise AsmError(ln, "bad value '%s' for line %s (use 0, 1 or Z)" % (m.group(2), name))
        return (OP_SET << 12) | (mask << 8) | (lvl << 4) | oe
    parts = _split_commas(operands)
    if len(parts) != 3:
        raise AsmError(ln, "raw SET needs 'mask, lvl, oe' (3 values), got %d" % len(parts))
    mask = eval_range(parts[0], syms, ln, 0, 15, "SET mask")
    lvl = eval_range(parts[1], syms, ln, 0, 15, "SET lvl")
    oe = eval_range(parts[2], syms, ln, 0, 15, "SET oe")
    return (OP_SET << 12) | (mask << 8) | (lvl << 4) | oe


def _enc_wait(operands, syms, ln):
    parts = re.split(r"\s*,\s*|\s+", operands.strip(), maxsplit=1)
    if not parts or not parts[0]:
        raise AsmError(ln, "WAIT needs a source (TICKS, CELLS, PIN, TXNE, TXIDLE, IRQCLR, CYCLES, RXIDLE)")
    src = parts[0].upper()
    rest = parts[1] if len(parts) > 1 else ""
    if src not in WAIT_SRC:
        raise AsmError(ln, "unknown WAIT source '%s'" % parts[0])
    sss = WAIT_SRC[src]
    pol = 0
    if src in WAIT_NOARG:
        _no_operands("WAIT " + src, rest, ln)
        arg = 0
    elif src == "PIN":
        args = _split_commas(rest)
        if len(args) not in (1, 2) or not args[0]:
            raise AsmError(ln, "WAIT PIN needs 'pad, pol'")
        arg = eval_range(args[0], syms, ln, 0, 15, "WAIT PIN pad")
        pol = eval_range(args[1], syms, ln, 0, 1, "WAIT PIN polarity") if len(args) == 2 else 1
    elif src == "IRQCLR":
        arg = eval_range(rest, syms, ln, 0, 3, "WAIT IRQCLR irq number")
    else:
        arg = eval_range(rest, syms, ln, 0, 255, "WAIT %s count" % src)
    return (OP_WAIT << 12) | (sss << 9) | (pol << 8) | arg


def _enc_xf(operands, syms, ln):
    # spaces around '=' are allowed ('TX = X'); a value itself must not contain spaces
    toks = [t for t in re.split(r"[,\s]+", re.sub(r"\s*=\s*", "=", operands.strip())) if t]
    tx = rx = None
    prof = 0
    crc = 0
    nbits = 0
    seen = set()
    for t in toks:
        up = t.upper()
        if up == "CRC":
            if "CRC" in seen:
                raise AsmError(ln, "XF flag CRC given twice")
            seen.add("CRC")
            crc = 1
            continue
        if "=" not in t:
            raise AsmError(ln, "bad XF operand '%s' (expected TX=, RX=, P=, N= or CRC)" % t)
        key, val = [x.strip() for x in t.split("=", 1)]
        key = key.upper()
        if key not in ("TX", "RX", "P", "N"):
            raise AsmError(ln, "unknown XF field '%s'" % key)
        if key in seen:
            raise AsmError(ln, "XF field %s given twice" % key)
        seen.add(key)
        if key == "TX":
            if val.upper() not in XF_TX:
                raise AsmError(ln, "bad XF TX source '%s' (FIFO, X, ADR, CRC)" % val)
            tx = XF_TX[val.upper()]
        elif key == "RX":
            if val.upper() not in XF_RX:
                raise AsmError(ln, "bad XF RX destination '%s' (FIFO, X, DROP)" % val)
            rx = XF_RX[val.upper()]
        elif key == "P":
            prof = eval_range(val, syms, ln, 0, 1, "XF profile P")
        else:
            nbits = eval_range(val, syms, ln, 0, 15, "XF bit count N")
    word = OP_XF << 12
    if tx is not None:
        word |= (1 << 11) | (tx << 8)
    if rx is not None:
        word |= (1 << 10) | (rx << 6)
    word |= (prof << 5) | (crc << 4) | nbits
    return word


def _enc_jmp(operands, syms, ln, depth):
    s = operands.strip()
    if not s:
        raise AsmError(ln, "JMP needs a target")
    parts = _split_commas(s)
    cond = 0
    if len(parts) == 2:
        cname, target = parts[0].upper(), parts[1]
        if cname not in JMP_COND:
            raise AsmError(ln, "unknown JMP condition '%s'" % parts[0])
        cond = JMP_COND[cname]
    elif len(parts) == 1:
        target = parts[0]
        m = re.match(r"([A-Za-z_][A-Za-z0-9_]*)\s+(\S.*)$", target)
        if m and m.group(1).upper() in JMP_COND:
            cond = JMP_COND[m.group(1).upper()]
            target = m.group(2)
    else:
        raise AsmError(ln, "JMP takes '[cond,] target'")
    addr = _check_addr(eval_expr(target, syms, ln), ln, depth, "JMP")
    return (OP_JMP << 12) | (cond << 8) | addr


def _check_addr(v, ln, depth, what):
    if v < 0 or v >= depth or v > MAX_JMP_ADDR:
        raise AsmError(ln, "%s target %d out of range 0..%d (program memory depth %d)"
                       % (what, v, min(depth - 1, MAX_JMP_ADDR), depth))
    return v


def _enc_ld(operands, syms, ln):
    parts = re.split(r"\s*,\s*|\s+", operands.strip(), maxsplit=1)
    if len(parts) != 2:
        raise AsmError(ln, "LD needs 'X|Y, imm8'")
    reg = parts[0].upper()
    if reg not in ("X", "Y"):
        raise AsmError(ln, "LD destination must be X or Y, got '%s'" % parts[0])
    imm = eval_range(parts[1], syms, ln, 0, 255, "LD immediate")
    return (OP_LD << 12) | ((1 if reg == "Y" else 0) << 8) | imm


def _enc_mov(operands, syms, ln):
    toks = [t for t in re.split(r"[,\s]+", operands.strip().upper()) if t]
    key = ",".join(toks)
    if key not in MOV_FN:
        raise AsmError(ln, "bad MOV operands '%s' (use X,Y  Y,X  X,ADR)" % operands.strip())
    return (OP_MOV << 12) | (MOV_FN[key] << 8)


def _enc_pullpush(mn, fn):
    def enc(operands, syms, ln):
        toks = operands.strip().upper()
        if toks not in ("", "X"):
            raise AsmError(ln, "%s takes no operands (or optionally X), got '%s'" % (mn, operands.strip()))
        return (OP_MOV << 12) | (fn << 8)
    return enc


def _enc_irq(operands, syms, ln):
    parts = _split_commas(operands)
    if len(parts) not in (1, 2) or not parts[0]:
        raise AsmError(ln, "IRQ needs 'n [, WAIT]'")
    n = eval_range(parts[0], syms, ln, 0, 3, "IRQ number")
    w = 0
    if len(parts) == 2:
        if parts[1].upper() != "WAIT":
            raise AsmError(ln, "unknown IRQ option '%s' (only WAIT)" % parts[1])
        w = 1
    return (OP_IRQ << 12) | (w << 8) | n


_NUMLIT = re.compile(r"(0[xX][0-9a-fA-F_]+|0[bB][01_]+|[0-9][0-9_]*)$")


def _ctl_item(t, syms, ln):
    if t.upper() in CTL_FLAGS:
        return CTL_FLAGS[t.upper()]
    try:
        return eval_range(t, syms, ln, 0, 255, "CTL value")
    except AsmError:
        if t[0].isdigit():
            raise
        raise AsmError(ln, "unknown CTL flag '%s'" % t)


def _enc_ctl(operands, syms, ln):
    """Comma separated pieces.  Inside a piece, white-space separated flag names / plain
    numbers are OR-ed; anything else (e.g. '0x10 | 0x20') is one constant expression."""
    pieces = [p.strip() for p in operands.split(",")]
    pieces = [p for p in pieces if p]
    if not pieces:
        raise AsmError(ln, "CTL needs at least one flag")
    bits = 0
    for piece in pieces:
        words = piece.split()
        if all(w.upper() in CTL_FLAGS or _NUMLIT.match(w) for w in words):
            for w in words:
                bits |= _ctl_item(w, syms, ln)
        else:
            bits |= _ctl_item(piece, syms, ln)
    return (OP_CTL << 12) | bits


def _enc_call(operands, syms, ln, depth):
    if not operands.strip():
        raise AsmError(ln, "CALL needs a target")
    addr = _check_addr(eval_expr(operands.strip(), syms, ln), ln, depth, "CALL")
    return (OP_CALL << 12) | addr


def _enc_word(operands, syms, ln):
    v = eval_expr(operands.strip(), syms, ln)
    if v < -0x8000 or v > 0xFFFF:
        raise AsmError(ln, ".word value %d does not fit 16 bits" % v)
    return v & 0xFFFF


def encode(mn, operands, syms, ln, depth):
    """Encode one instruction / .word. mn is upper-case."""
    if mn == "NOP":
        _no_operands(mn, operands, ln)
        return 0x0000
    if mn == "HALT":
        _no_operands(mn, operands, ln)
        return OP_HALT << 12
    if mn == "RET":
        _no_operands(mn, operands, ln)
        return OP_RET << 12
    if mn == "SET":
        return _enc_set(operands, syms, ln)
    if mn == "WAIT":
        return _enc_wait(operands, syms, ln)
    if mn == "XF":
        return _enc_xf(operands, syms, ln)
    if mn == "JMP":
        return _enc_jmp(operands, syms, ln, depth)
    if mn == "LD":
        return _enc_ld(operands, syms, ln)
    if mn == "PULL":
        return _enc_pullpush("PULL", 0)(operands, syms, ln)
    if mn == "PUSH":
        return _enc_pullpush("PUSH", 1)(operands, syms, ln)
    if mn == "MOV":
        return _enc_mov(operands, syms, ln)
    if mn == "IRQ":
        return _enc_irq(operands, syms, ln)
    if mn == "CTL":
        return _enc_ctl(operands, syms, ln)
    if mn == "CALL":
        return _enc_call(operands, syms, ln, depth)
    if mn == ".WORD":
        return _enc_word(operands, syms, ln)
    raise AsmError(ln, "unknown mnemonic '%s'" % mn)


MNEMONICS = set(["NOP", "HALT", "RET", "SET", "WAIT", "XF", "JMP", "LD", "PULL", "PUSH",
                 "MOV", "IRQ", "CTL", "CALL", ".WORD"])
DIRECTIVES = set([".EQU", ".ORG"])

# ---------------------------------------------------------------------------
# Driver
# ---------------------------------------------------------------------------

_LABEL = re.compile(r"\s*([A-Za-z_][A-Za-z0-9_]*)\s*:(?!=)")


def _strip_comment(line):
    cut = len(line)
    for marker in (";", "#", "//"):
        i = line.find(marker)
        if i != -1 and i < cut:
            cut = i
    return line[:cut]


def assemble(text, depth=DEFAULT_DEPTH, pad_words=None, filename="<input>"):
    """Assemble source text. Returns Program or raises AsmFailed."""
    errors = []
    symbols = {}
    sym_line = {}
    lines = text.splitlines()
    items = []                       # (addr, lineno, mnemonic, operands)
    line_addr = {}                   # lineno -> address shown in listing (labels / code)
    pc = 0

    # ----- pass 1: labels, .equ, .org, sizing -----
    for idx, raw in enumerate(lines):
        ln = idx + 1
        code = _strip_comment(raw)
        try:
            while True:
                m = _LABEL.match(code)
                if not m:
                    break
                name = m.group(1)
                if name in symbols:
                    raise AsmError(ln, "duplicate label/symbol '%s' (first defined at line %d)"
                                   % (name, sym_line[name]))
                symbols[name] = pc
                sym_line[name] = ln
                line_addr[ln] = pc
                code = code[m.end():]
            code = code.strip()
            if not code:
                continue
            parts = code.split(None, 1)
            mn = parts[0].upper()
            operands = parts[1] if len(parts) > 1 else ""
            if mn == ".EQU":
                m = re.match(r"([A-Za-z_][A-Za-z0-9_]*)\s*,?\s*(.*)$", operands.strip())
                if not m or not m.group(2):
                    raise AsmError(ln, ".equ needs 'NAME value'")
                name = m.group(1)
                if name in symbols:
                    raise AsmError(ln, "duplicate label/symbol '%s' (first defined at line %d)"
                                   % (name, sym_line[name]))
                symbols[name] = eval_expr(m.group(2), symbols, ln)
                sym_line[name] = ln
            elif mn == ".ORG":
                addr = eval_expr(operands, symbols, ln)
                if addr < pc:
                    raise AsmError(ln, ".org %d moves backwards (current address %d)" % (addr, pc))
                if addr > depth:
                    raise AsmError(ln, ".org %d beyond program memory depth %d" % (addr, depth))
                pc = addr
                line_addr[ln] = pc
            elif mn in MNEMONICS:
                items.append((pc, ln, mn, operands))
                line_addr[ln] = pc
                if pc >= depth:
                    raise AsmError(ln, "program does not fit: address %d >= program memory depth %d"
                                   % (pc, depth))
                pc += 1
            elif mn.startswith("."):
                raise AsmError(ln, "unknown directive '%s'" % parts[0])
            else:
                raise AsmError(ln, "unknown mnemonic '%s'" % parts[0])
        except AsmError as e:
            errors.append(e)

    # ----- pass 2: encode -----
    image = {}
    for addr, ln, mn, operands in items:
        try:
            image[addr] = encode(mn, operands, symbols, ln, depth)
        except AsmError as e:
            errors.append(e)

    if errors:
        errors.sort(key=lambda e: e.line)
        raise AsmFailed(errors, filename)

    size = (max(image) + 1) if image else 0
    if pad_words is not None:
        if pad_words > depth:
            raise AsmFailed([AsmError(0, "--words %d exceeds program memory depth %d" % (pad_words, depth))], filename)
        if size > pad_words:
            raise AsmFailed([AsmError(0, "program uses %d words, more than --words %d" % (size, pad_words))], filename)
        size = pad_words
    words = [image.get(a, 0) for a in range(size)]

    listing = []
    word_at = {}
    for addr, ln, mn, operands in items:
        word_at[ln] = (addr, image[addr])
    for idx, raw in enumerate(lines):
        ln = idx + 1
        if ln in word_at:
            a, w = word_at[ln]
            listing.append("%03X  %04X  %s" % (a, w, raw.rstrip()))
        elif ln in line_addr:
            listing.append("%03X        %s" % (line_addr[ln], raw.rstrip()))
        else:
            listing.append("%-11s%s" % ("", raw.rstrip()))
    return Program(words, listing, symbols)


def format_hex(words):
    return "".join("%04X\n" % w for w in words)


def format_verilog(words, source=""):
    out = ["// Generated by peasm.py from %s - do not edit" % (source or "source"),
           "// %d program words" % len(words)]
    for i, w in enumerate(words):
        out.append("pm_word[%d] = 16'h%04x;" % (i, w))
    return "\n".join(out) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description="Protocol Emulator engine assembler")
    ap.add_argument("input", help="source file (.pasm)")
    ap.add_argument("-o", "--output", help="output .hex (default: input with .hex extension)")
    ap.add_argument("-l", "--listing", help="write a listing file")
    ap.add_argument("--words", type=int, default=None, help="pad image with NOP up to N words")
    ap.add_argument("--depth", type=int, default=DEFAULT_DEPTH, help="program memory depth (default 128)")
    ap.add_argument("--verilog", help="write a .vh file of 'pm_word[i] = 16'hXXXX;' lines")
    args = ap.parse_args(argv)

    try:
        with open(args.input, "r", encoding="utf-8-sig") as f:
            text = f.read()
    except (IOError, OSError) as e:
        sys.stderr.write("peasm: cannot read %s: %s\n" % (args.input, e))
        return 1
    except UnicodeDecodeError as e:
        sys.stderr.write("peasm: %s is not valid UTF-8 text (%s)\n" % (args.input, e))
        return 1

    try:
        prog = assemble(text, depth=args.depth, pad_words=args.words, filename=args.input)
    except AsmFailed as e:
        for err in e.errors:
            sys.stderr.write(err.format(args.input) + "\n")
        sys.stderr.write("peasm: %d error(s), no output written\n" % len(e.errors))
        return 1

    out = args.output or (os.path.splitext(args.input)[0] + ".hex")
    outputs = [(out, format_hex(prog.words))]
    if args.listing:
        outputs.append((args.listing, "\n".join(prog.listing) + "\n"))
    if args.verilog:
        outputs.append((args.verilog, format_verilog(prog.words, os.path.basename(args.input))))
    for path, content in outputs:
        try:
            # newline="\n": always LF, also on Windows ($readmemh- and diff-friendly)
            with open(path, "w", newline="\n") as f:
                f.write(content)
        except (IOError, OSError) as e:
            sys.stderr.write("peasm: cannot write %s: %s\n" % (path, e))
            return 1
    sys.stdout.write("peasm: %s -> %s (%d words)\n" % (args.input, out, len(prog.words)))
    return 0


if __name__ == "__main__":
    sys.exit(main())
