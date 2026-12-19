; uart_rx_xf0.pasm - engine driven asynchronous receive with the FMT0 profile (XF RX=FIFO P=0)
; Same loop as uart_rx_xf.pasm but the receive profile is FMT0, so the testbench can make FMT0 and
; FMT1 differ and prove that P selects the profile of an asynchronous XF receive.
loop:       XF   RX=FIFO P=0
            JMP  RXERR, err
            JMP  loop
err:        CTL  CLRERR
            IRQ  0
            JMP  loop
