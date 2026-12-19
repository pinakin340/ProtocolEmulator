; uart_rx_push.pasm - auto-RX with the engine pushing into the RX FIFO at the same time
; The engine pushes X (0xC3) every 13 cycles (13 and the frame period 336 clk are coprime, so the push slides across the frame end) while the Rx framer pushes the words of the received
; frames itself; a frame that completes in the cycle of an engine push collides with it (the engine
; word wins, the auto word is lost and RX_OVERRUN must be raised).
            CTL  AUTORX_ON
            LD   X, 0xC3
loop:       PUSH                ; 1 cycle
            WAIT CYCLES 10      ; 11 cycles
            JMP  loop           ; 1 cycle  -> period 13
