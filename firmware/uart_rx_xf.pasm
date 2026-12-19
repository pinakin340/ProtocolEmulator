; uart_rx_xf.pasm - engine driven asynchronous receive (XF RX=FIFO, FMT1 profile)
; A parity / framing error sets the sticky RXERR flag: JMP RXERR clears it and
; raises engine IRQ 0 for the host.
loop:       XF   RX=FIFO P=1
            JMP  RXERR, err
            JMP  loop
err:        CTL  CLRERR
            IRQ  0
            JMP  loop
