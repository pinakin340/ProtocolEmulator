; =============================================================================
; i2c_master.pasm - I2C master firmware for the protocol emulator (checklist I1-I8)
;
; Host contract (set up over Wishbone while the engine is halted):
;   chip config  : FMT0 8 bit MSB first sync, TIM0/TIM1 = I2C cell (spec 5), LINE.arb_en = 1,
;                  pad0 = DAT open-drain, pad1 = CLK open-drain, IN_SEL dat_in = pad0, clk_in = pad1
;   ADR register : address byte = (addr7 << 1) | R/W      (entries 0 and 1)
;   Y register   : number of payload bytes - 1 (SUP_Y, written while halted)
;   TX FIFO      : payload bytes
;                    entry 0 (write)      : [reg pointer, data ...]            Y = bytes - 1
;                    entry 1 (read)       : nothing                            Y = bytes to read - 1
;                    entry 2 (write+read) : [reg pointer, (addr7<<1)|1]        Y = bytes to read - 1
;   RX FIFO      : bytes read from the target (entries 1 and 2)
;
; Start addresses (SUP_START_PC):  0 write, 1 read, 2 write pointer + repeated START + read
;
; Exit status (host reads IRQ_STATUS after the engine halted):
;   ENG_IRQ0 (bit 1) : NACK received, STOP was generated, remaining TX FIFO bytes not used
;   ENG_IRQ1 (bit 2) : transaction completed with all ACKs, STOP generated
;   ENG_IRQ2 (bit 3) : arbitration lost, both lines released (hardware also raises ARB_LOST, bit 12)
;   ENG_HALT (bit 0) : always, when the program stops
;
; Subroutines never call other subroutines (single link register).
; =============================================================================
entry_wr:    JMP  wr_txn                ; pc 0
entry_rd:    JMP  rd_txn                ; pc 1
entry_wrrd:  JMP  wrrd_txn              ; pc 2

; ---- write: START, address (ADR), pointer + data from the TX FIFO, STOP ------
wr_txn:      CALL bus_start
             XF   TX=ADR                ; address byte from AdReg (I5)
             CALL ack_chk               ; X <- 9th bit (0 = ACK)
             JMP  XNZ, nack
wr_loop:     XF   TX=FIFO               ; next byte from the TX FIFO
             CALL ack_chk
             JMP  XNZ, nack
             JMP  YDEC, wr_loop         ; Y bytes left?
done:        CALL bus_stop
             IRQ  1                     ; ENG_IRQ1 = completed
             HALT

; ---- read: START, address (ADR, R/W = 1), Y+1 bytes, last one NACKed, STOP ---
rd_txn:      CALL bus_start
             XF   TX=ADR
             CALL ack_chk
             JMP  XNZ, nack
rd_loop:     XF   RX=FIFO               ; 8 clocks, SDA released, target drives it
             JMP  ARB, lost             ; (cannot happen on a correct receive)
             JMP  YDEC, rd_ack          ; more bytes to read: ACK this one
             LD   X, 1                  ; last byte: NACK (X bit 0 -> SDA released)
             XF   TX=X N=1
             JMP  done
rd_ack:      LD   X, 0                  ; ACK: SDA driven low during the 9th clock
             XF   TX=X N=1
             JMP  rd_loop

; ---- write pointer, repeated START, read -------------------------------------
wrrd_txn:    CALL bus_start
             XF   TX=ADR                ; address + W
             CALL ack_chk
             JMP  XNZ, nack
             XF   TX=FIFO               ; register pointer
             CALL ack_chk
             JMP  XNZ, nack
             PULL                       ; X <- (addr7<<1)|1 from the TX FIFO
             CALL bus_rstart
             XF   TX=X                  ; address + R
             CALL ack_chk
             JMP  XNZ, nack
             JMP  rd_loop

; ---- NACK: report to the host, still generate a STOP ---------------------------
nack:        CTL  CLRERR
             IRQ  0                     ; ENG_IRQ0
             CALL bus_stop
             HALT

; ---- arbitration lost: give up the bus (both lines released), report ----------
lost:        SET  DAT=Z, CLK=Z
             CTL  CLRERR
             IRQ  2                     ; ENG_IRQ2
             HALT

; ---- ack_chk: wait for the byte to go out, read the 9th bit into X ---------------
ack_chk:     WAIT TXIDLE                ; byte fully on the wire
             JMP  ARB, lost             ; lost arbitration during the byte
             XF   RX=X N=1              ; 9th clock: SDA released, X <- sampled bit
             JMP  ARB, lost
             RET

; ---- bus_start: idle check, START, SCL low ---------------------------------------
bus_start:   SET  DAT=Z, CLK=Z          ; both lines released (idle)
             WAIT CELLS 1               ; bus free time
             WAIT PIN 1, 1              ; SCL high (nobody stretching / using the bus)
             WAIT PIN 0, 1              ; SDA high
             SET  DAT=0                 ; START: SDA falls while SCL is high
             WAIT CELLS 1               ; START hold time
             SET  CLK=0                 ; SCL low, the framer drives it from here
             RET

; ---- bus_rstart: repeated START (SCL is low on entry) ---------------------------
bus_rstart:  WAIT TXIDLE
             WAIT TICKS 2               ; SDA hold after the SCL fall
             SET  DAT=Z                 ; SDA high while SCL low
             WAIT CELLS 1
             SET  CLK=Z                 ; release SCL
             WAIT PIN 1, 1              ; clock stretching: wait for SCL really high
             WAIT CELLS 1               ; repeated START setup time
             SET  DAT=0                 ; repeated START
             WAIT CELLS 1               ; hold time
             SET  CLK=0
             RET

; ---- bus_stop: STOP (SCL is low on entry) ----------------------------------------
bus_stop:    WAIT TXIDLE
             WAIT TICKS 2               ; SDA hold after the SCL fall
             SET  DAT=0                 ; SDA low while SCL low
             WAIT CELLS 1
             SET  CLK=Z                 ; release SCL
             WAIT PIN 1, 1              ; clock stretching: wait for SCL really high
             WAIT CELLS 1               ; STOP setup time
             SET  DAT=Z                 ; STOP: SDA rises while SCL is high
             WAIT CELLS 1               ; bus free time
             RET
