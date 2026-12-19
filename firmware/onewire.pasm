; =============================================================================
; onewire.pasm - Dallas / Maxim 1-Wire controller, standard speed (reset + presence, write byte, read byte)
;
; Bus: ONE open-drain pad. The pad has the CLK function (fsel 3 | open drain) so that the framer's clock window can
; produce the read-slot low pulses in hardware; the engine's own SET CLK = 0 / 1 drives it for reset and write
; (CLK = 1 releases the open-drain pad). The same pad is read back as dat_in.
;   tick = 2.18 us, cell = 32 ticks = 69.9 us (one time slot)
;   reset  : low 557 us (480 - 960), release, presence sampled 70 us after release, then 506 us recovery in total
;   write 1: low  ~6.5 us, released for the rest of the 70 us slot        (limits: low 1 - 15 us, slot 60 - 120 us)
;   write 0: low  ~65 us, released ~4.4 us                                (limit: low 60 - 120 us)
;   read   : XF with 8 sync cells = 8 slots; every cell starts with a 4.4 us low pulse (cka_t 0, cki_t 2) and
;            the line is sampled 10.9 us after the falling edge (samp_t 5), before the 15 us limit. The 8 samples
;            come back LSB first as ONE word, i.e. the byte itself.
;
; Host contract (set while the engine is halted):
;   BRG      : R = 131 (BRG_BAUD = 65), BRG_CTRL = 1
;   FMT0     : 8 bits, LSB first, sync, no start / stop        (pe.fmt(8, lsb_first=1))
;   TIM0     : CELL 32, dout_t 0, samp_t 5                      (pe.tim0(32, 0, 5))
;   TIM1     : cka_t 0, cki_t 2, ck_base 1, ck_en 1             (pe.tim1(0, 2, 1, 1))
;   pad0     : CLK | OD (0x13). IN_SEL: dat_in = 0. All other registers at reset values
;
; Entry points (SUP_START_PC):
;   0  reset + presence : no data. Exit ENG_IRQ1 (bit 2) = presence pulse seen, ENG_IRQ0 (bit 1) = none.
;   1  write bytes      : TX FIFO holds ONE WORD PER BIT, value 0 or 1, LSB first (the ISA has no bit test, so the
;                         host expands the byte: 0x33 -> 1,1,0,0,1,1,0,0). Y = number of bits - 1 (7 = one byte).
;   2  read bytes       : Y = number of bytes - 1. Every byte arrives as one RX FIFO word (8 deep, host pops).
;   ENG_HALT (bit 0) always ends a run. READ ROM = reset, write 0x33, read 8 bytes (family, serial x6, CRC-8).
; Slots in write are 32 ticks +/- 1; the next call must come after the host has seen ENG_HALT.
; Program size: 34 words.
; =============================================================================
entry_rst:  JMP  do_reset               ; pc 0
entry_wr:   JMP  do_write               ; pc 1
entry_rd:   JMP  do_read                ; pc 2

do_reset:   SET  CLK=1                  ; released
            WAIT TICKS 20               ; bus idle 44 us
            SET  CLK=0                  ; reset pulse
            WAIT TICKS 255              ; 557 us (480 .. 960)
            SET  CLK=1                  ; release: a target answers 15 - 60 us later, for 60 - 240 us
            WAIT TICKS 32               ; 70 us after the release
            JMP  DATL, present
            WAIT TICKS 255              ; nobody answered: wait the recovery out anyway
            IRQ  0
            HALT
present:    WAIT TICKS 200              ; reset high time in total 480 us or more (here 506 us)
            IRQ  1
            HALT

do_write:   SET  CLK=1
wbit:       PULL                        ; X <- 0 or 1 (stalls until the host pushes it)
            SET  CLK=0
            JMP  XZ, w0
            WAIT TICKS 3                ; write 1: low 6.5 us
            SET  CLK=1
            WAIT TICKS 29               ; rest of the slot
            JMP  wnext
w0:         WAIT TICKS 30               ; write 0: low 65 us
            SET  CLK=1
            WAIT TICKS 2                ; recovery
wnext:      JMP  YDEC, wbit
            HALT

do_read:    SET  CLK=1                  ; oe = 1, level 1: the pad is released, the framer may pull it low
rbyte:      XF   RX=FIFO                ; 8 read slots, one byte word to the RX FIFO
            JMP  YDEC, rbyte
            WAIT TXIDLE                 ; last slot complete
            HALT
