; spi_crc.pasm - SPI master with a programmable CRC profile (tb_pe_spi section [8d])
;
; The host programs the CRC profile registers (CRC0 / CRC1), the SPI mode, the burst length in Y
; (SUP_Y = frames - 1) and the ADR register, pushes the data bytes into the TX FIFO and starts one
; of four entry points:
;   word  0  tx0 : Y+1 data words from the TX FIFO fed to the CRC (profile 0), then the CRC word(s)
;   word 24  tx1 : the same with profile 1
;   word 48  rx0 : Y+1 words read from the slave (data + its CRC) fed to the CRC (profile 0);
;                  engine IRQ0 = CRC ok (residue matched), IRQ1 = CRC bad
;   word 72  rx1 : the same with profile 1
; CPOL 0 only, chip select 0 (CS_CFG target by the host).
        .equ SU_TICKS 4

            .org 0
tx0:        MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
            CTL  CRCINIT0           ; CRC register := CRC0 init value
t0l:        XF   TX=FIFO CRC        ; data word out, its bits feed the CRC
            JMP  YDEC, t0l
            XF   TX=CRC             ; CRC word (profile width, order per reflect)
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

            .org 24
tx1:        MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
            CTL  CRCINIT1
t1l:        XF   TX=FIFO CRC
            JMP  YDEC, t1l
            XF   TX=CRC
            WAIT TXIDLE
            WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

            .org 48
rx0:        MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
            CTL  CRCINIT0
r0l:        XF   RX=DROP CRC        ; T=0 (all ones out), word in, its bits feed the CRC
            JMP  YDEC, r0l
            WAIT TXIDLE
            WAIT CYCLES 8           ; let the last bit reach the CRC register
            JMP  CRCBAD, bad0
            IRQ  0                  ; residue matched
            JMP  fin0
bad0:       IRQ  1
fin0:       WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT

            .org 72
rx1:        MOV  X, ADR
            SET  DAT=0, CLK=0, CS=0
            WAIT TICKS SU_TICKS
            SET  CS=1
            WAIT TICKS SU_TICKS
            CTL  CRCINIT1
r1l:        XF   RX=DROP CRC
            JMP  YDEC, r1l
            WAIT TXIDLE
            WAIT CYCLES 8
            JMP  CRCBAD, bad1
            IRQ  0
            JMP  fin1
bad1:       IRQ  1
fin1:       WAIT TICKS SU_TICKS
            SET  CS=0
            WAIT TICKS SU_TICKS
            HALT
