; uart_tx.pasm - UART transmit loop (checklist U1-U4)
; Bytes come from the TX FIFO (host pushes over Wishbone). Frames queue back to
; back through the one-deep slot. The host stops the engine with SUP_CTRL.RUN=0.
            SET  DAT=1          ; drive DAT high (idle), oe = 1
loop:       XF   TX=FIFO        ; wait for a free slot and a non-empty FIFO
            JMP  loop
