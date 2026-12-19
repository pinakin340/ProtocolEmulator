; uart_brk.pasm - break generation (U7): SET DAT=0, WAIT CELLS n, SET DAT=1
; Sequence on the wire: idle, break of 13 bit times, byte (FIFO), break of 25
; bit times, byte (FIFO). The host pre-loads two bytes in the TX FIFO.
            SET  DAT=1
            WAIT CELLS 3        ; idle before the break
            SET  DAT=0          ; break start
            WAIT CELLS 13       ; 13 bit times low (>= 12)
            SET  DAT=1
            WAIT CELLS 3        ; line recovers
            XF   TX=FIFO
            WAIT TXIDLE
            WAIT CELLS 1
            SET  DAT=0
            WAIT CELLS 25       ; long break
            SET  DAT=1
            WAIT CELLS 3
            XF   TX=FIFO
            WAIT TXIDLE
            HALT
