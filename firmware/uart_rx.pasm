; uart_rx.pasm - UART receive with the autonomous auto-RX framer (U1, U5, U8)
; Received words are pushed into the RX FIFO by the Rx framer itself (FMT1 profile).
            CTL  AUTORX_ON
spin:       JMP  spin
