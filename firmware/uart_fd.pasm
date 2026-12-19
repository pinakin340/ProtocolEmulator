; uart_fd.pasm - full duplex UART (U6): auto-RX plus the engine TX loop
            CTL  AUTORX_ON
            SET  DAT=1
loop:       XF   TX=FIFO
            JMP  loop
