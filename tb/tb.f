# Testbench files. Paths are relative to the project root.
# Every tb_* file listed here is run by scripts/regress.sh.
# tb/hazard/ is left out on purpose: those tests print FAIL when they reproduce a hazard.
# tb/formal/ is left out too: formal harnesses run with scripts/formal.sh (SymbiYosys), not in ModelSim.

# Bus models
tb/models/uart_bfm.v
tb/models/spi_slave_bfm.v
tb/models/i2c_target_bfm.v
tb/models/usb_ls_bfm.v
tb/models/eth10_bfm.v

# Whole chip
tb/system/tb_pe_regs.v
tb/system/tb_pe_uart.v
tb/system/tb_pe_spi.v
tb/system/tb_pe_i2c.v
tb/system/tb_pe_usb.v
tb/system/tb_pe_eth.v

# One block at a time
tb/unit/tb_baud_rate_gen.v
tb/unit/tb_baud_rate_gen_corner.v
tb/unit/tb_baud_rate_gen_x16.v
tb/unit/tb_clk_out_arbiter.v
tb/unit/tb_crc_unit.v
tb/unit/tb_cs_arbiter.v
tb/unit/tb_irq_aggregator.v
tb/unit/tb_irq_aggregator_corner.v
tb/unit/tb_msg_buffer.v
tb/unit/tb_msg_buffer_corner.v
tb/unit/tb_pin_mux.v
tb/unit/tb_pin_mux_corner.v
tb/unit/tb_prog_mem.v
tb/unit/tb_proto_cfg_regs.v
tb/unit/tb_proto_cfg_regs_corner.v
tb/unit/tb_rx_framer.v
tb/unit/tb_rx_framer_corner.v
tb/unit/tb_step_decoder.v
tb/unit/tb_system_supervisor.v
tb/unit/tb_system_supervisor_corner.v
tb/unit/tb_tx_framer.v
tb/unit/tb_tx_framer_corner.v
tb/unit/tb_wb_bus_decoder.v
tb/unit/tb_wb_bus_decoder_corner.v
tb/unit/tb_spi_wb_bridge.v
