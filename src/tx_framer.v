`timescale 1ns/1ps
// -----------------------------------------------------------------------------
// tx_framer : programmable bit-cell transmit framer (spec 12.1)
//
// Purpose
//   Turns a frame command (data word + format) into line activity on the four
//   logical lines L0 = DAT, L1 = AUX, L2 = CLK, L3 = CS (line_lvl / line_oe).
//   Handles start/parity/stop cells, MSB/LSB order, NRZI, bit stuffing,
//   differential DAT/AUX, SPI-style clock windows, I2C-style clock stretching,
//   arbitration-loss detection and CRC bit streaming.  A one-deep command slot
//   lets frames run back-to-back with zero gap.
//
// Ports (all synchronous to clk, rising edge; rst_n async active low)
//   soft_rst      sync clear: line_lvl = 7 (CS not selected), line_oe = 0, run counter cleared, no frame
//   tick          one-clk strobe from the BRG; one tick = one bit-cell phase step
//   abort         drop frame + slot, return to idle.  If a frame had STARTED the lines it
//                 owns are put to rest: DAT = 1, AUX = 0 when diff_en (stays ~DAT),
//                 CLK = ck_base when ck_en (no spurious clock edge).  Lines the framer
//                 does not drive (AUX without diff_en, CLK without ck_en, CS), line_oe and
//                 the stuff run counter are untouched.  Abort with no started frame changes no line.
//   cell_len_m1   cell length - 1 (phase runs 0..cell_len_m1)
//   dout_t        phase at which DAT takes the new cell level
//   samp_t        phase at which samp_strobe fires (data cells) / arbitration check
//   cka_t, cki_t, ck_base, ck_en   clock window: active = (ph>=cka_t) && (cki_t==0 || ph<cki_t),
//                 CLK = active ? ~ck_base : ck_base while a frame runs; returns to ck_base
//                 when the framer goes idle.  Only driven when ck_en = 1.
//   stretch_en    ticks are ignored while stretch_en && ck_en && line_lvl[2] && !clk_in
//   diff_en       line_lvl[1] <= ~new DAT level whenever DAT is updated
//   nrzi_en       new level = bit ? line_lvl[0] : ~line_lvl[0]  (every cell)
//   arb_en        arbitration check enabled
//   no_arb        per-frame listen-only flag (captured with the frame / in the slot, like the
//                 other command fields): a frame with no_arb=1 never arbitrates even when
//                 arb_en=1.  The step decoder sets it for XF T=0 frames, whose all-ones data
//                 only RELEASES DAT to the target (I2C ACK bit, read data bits); a 0 from the
//                 target there is the expected answer, not a lost arbitration.
//   stuff_n       after the data bit making EXACTLY stuff_n consecutive logical 1 DATA bits
//                 a logical-0 stuff cell is inserted (0 = off).  The run counter
//                 persists across frames; cleared by coding_reset / soft_rst and by
//                 any logical-0 data bit or stuff cell.
//   coding_reset  clears the stuff run counter
//   start, data, nbits_m1, lsb_first, start_bit_en, parity (0 none,1 even,2 odd),
//   stop_bits, crc_en, use_crc, crc_word
//                 frame command, accepted when start && ready.  data is right
//                 aligned (nbits_m1+1 bits).  use_crc: data := crc_word sampled at the
//                 cycle the frame becomes ACTIVE (start from idle, or promotion of a
//                 queued command), not when queued.  Command fields are captured at
//                 accept.
//   ready         command slot free (start would be accepted)
//   idle          no active frame and slot empty
//   done          1-clk pulse (visible the cycle after the tick) when the last cell ends
//   samp_strobe   1-clk pulse at samp_t of every DATA cell (not start/parity/stop/stuff)
//   arb_lost      1-clk pulse on arbitration loss (frame and slot dropped, DAT+CLK
//                 released to 1, no done pulse).  Loss = arb_en, !no_arb (frame flag), data cell, at samp_t the
//                 level DRIVEN on DAT (after NRZI, i.e. the line level, not the logical
//                 bit) is 1 while dat_in reads 0.  Needs dout_t <= samp_t.
//   crc_valid/crc_bit  1-clk pulse at dout_t of each DATA cell when the frame's crc_en=1;
//                 crc_bit is the logical data bit (before stuffing / NRZI)
//   set_we, set_mask, set_lvl, set_oe   engine SET: for each i with set_mask[i]
//                 line_lvl[i] <= set_lvl[i], line_oe[i] <= set_oe[i].  A framer update of
//                 the same line in the same cycle wins.
//   dat_in, clk_in   synchronised pad inputs
//   line_lvl, line_oe   logical line levels / output enables (registered)
//
// Timing conventions
//   A tick present in cycle N is processed at the clk edge ending cycle N; all
//   outputs (lines, pulses) change at that edge, i.e. are visible in cycle N+1.
//   Accepting a frame while idle makes it active immediately with "first cell
//   pending"; the first tick seen after the accept cycle is phase 0 of cell 0.
//   If start arrives in the same cycle as the tick that ends the active frame
//   (slot empty), it is promoted seamlessly like a queued command.
//   Cell sequence: [start (0)] data... [parity] [stop (1) x stop_bits], with stuff
//   cells inserted right after a data cell that completes a run of stuff_n ones.
//   parity==3 is treated as odd.  Rule for use_crc: crc_word must be stable at least
//   2 clk cycles after the last crc_valid pulse (a 1-clk cell with tick every clk
//   and no trailing cell violates this).
//   Priority per cycle: soft_rst > abort > normal operation; SET is applied first and
//   overridden by framer / abort / soft_rst updates of the same bit.
//   If dout_t / samp_t >= cell length the event never fires (user error).
//
// Implementation notes (timing)
//   * The parity bit is not registered at frame load: it is computed from the active frame
//     registers (f_data / f_n / f_par) when the parity cell is selected (at least one data
//     cell after the load).  The first cell of a frame (start cell or data bit 0) is chosen by
//     select_first without any length / stuff arithmetic (it can never end the frame).
//   * Arbitration loss is applied last in the cycle (overrides frame / slot / start handling),
//     so the frame and slot load enables do not depend on the arbitration compare chain.
//     Behaviour is unchanged: frame and slot dropped, DAT and CLK released to 1, a start in
//     the same cycle dropped.
//   * The top registers the CRC result once before it reaches crc_word (use_crc frames see
//     the CRC register two clk cycles late).
// Parameter BUS_W: width of the data port (only the low 16 bits are framed).
// -----------------------------------------------------------------------------
module tx_framer #(parameter BUS_W = 16) (
  input  wire clk, rst_n, soft_rst, tick, abort,
  input  wire [4:0] cell_len_m1, dout_t, samp_t, cka_t, cki_t,
  input  wire ck_base, ck_en, stretch_en, diff_en, nrzi_en, arb_en,
  input  wire no_arb,                       // per frame: listen-only frame (engine XF T=0), never arbitrates
  input  wire [2:0] stuff_n,
  input  wire coding_reset,
  // frame command (accepted when start && ready)
  input  wire start,
  input  wire [BUS_W-1:0] data,
  input  wire [3:0] nbits_m1,
  input  wire lsb_first, start_bit_en,
  input  wire [1:0] parity, stop_bits,
  input  wire crc_en, use_crc,              // use_crc: data := crc_word when the frame starts
  input  wire [15:0] crc_word,
  output wire ready, idle,
  output reg  done, samp_strobe, arb_lost, crc_valid, crc_bit,
  // engine SET
  input  wire set_we,
  input  wire [3:0] set_mask, set_lvl, set_oe,
  input  wire dat_in, clk_in,
  output reg  [3:0] line_lvl, line_oe
);

  localparam [2:0] K_START = 3'd0,
                   K_DATA  = 3'd1,
                   K_PAR   = 3'd2,
                   K_STOP  = 3'd3,
                   K_STUFF = 3'd4;

  wire [15:0] data16 = data;

  // ---------------- state registers ----------------
  reg         active, first_pend, slot_v;
  reg  [4:0]  phase, pos;
  reg  [2:0]  kind;
  reg         cur_bit;
  reg  [3:0]  run;
  // active frame
  reg  [15:0] f_data;
  reg  [4:0]  f_n;
  reg  [3:0]  f_nm1;                  // f_n - 1 (the index of the last data bit)
  reg         f_lsb, f_sbe, f_crc, f_noarb;
  reg  [1:0]  f_par, f_stop;
  // queued command (slot)
  reg  [15:0] s_data;
  reg  [3:0]  s_nbm1;
  reg         s_usecrc, s_lsb, s_sbe, s_crc, s_noarb;
  reg  [1:0]  s_par, s_stop;

  // Parity bit of the ACTIVE frame, computed from the frame registers (not at load time, which
  // keeps the mask / parity XOR out of the frame-load path). It is only consumed when the parity
  // cell is selected, i.e. at least one data cell after the load, when the registers are valid.
  wire [31:0] pb_msk = (32'd1 << f_n) - 32'd1;
  wire        pb_x   = ^(f_data & pb_msk[15:0]);
  wire        pbit_w = f_par[1] ? ~pb_x : pb_x;

  assign ready = ~slot_v;
  assign idle  = ~active & ~slot_v;

  // ---------------- working variables (blocking, recomputed every clock) -------
  reg         v_active, v_first, v_slot_v;
  reg  [4:0]  v_phase, v_pos;
  reg  [2:0]  v_kind;
  reg         v_bit;
  reg  [3:0]  v_run;
  reg  [15:0] v_f_data;
  reg  [4:0]  v_f_n;
  reg  [3:0]  v_f_nm1;
  reg         v_f_lsb, v_f_sbe, v_f_crc, v_f_noarb;
  reg  [1:0]  v_f_par, v_f_stop;
  reg  [15:0] v_s_data;
  reg  [3:0]  v_s_nbm1;
  reg         v_s_usecrc, v_s_lsb, v_s_sbe, v_s_crc, v_s_noarb;
  reg  [1:0]  v_s_par, v_s_stop;
  reg  [3:0]  v_lvl, v_oe;
  reg         v_done, v_samp, v_arb, v_crcv, v_crcb;
  reg         cmd_used, start_acc, stall, sel_end;
  integer     i;

  // load the active-frame registers from the slot or from the command inputs
  task load_frame;
    input from_slot;
    reg  [15:0] d;
    reg  [3:0]  nbm1;
    reg         ucrc;
    begin
      if (from_slot) begin
        d = v_s_data; ucrc = v_s_usecrc; nbm1 = v_s_nbm1;
        v_f_lsb = v_s_lsb; v_f_sbe = v_s_sbe; v_f_par = v_s_par;
        v_f_stop = v_s_stop; v_f_crc = v_s_crc; v_f_noarb = v_s_noarb;
      end else begin
        d = data16; ucrc = use_crc; nbm1 = nbits_m1;
        v_f_lsb = lsb_first; v_f_sbe = start_bit_en; v_f_par = parity;
        v_f_stop = stop_bits; v_f_crc = crc_en; v_f_noarb = no_arb;
      end
      if (ucrc) d = crc_word;
      v_f_data = d;
      v_f_n    = {1'b0, nbm1} + 5'd1;
      v_f_nm1  = nbm1;
    end
  endtask

  // first cell of a freshly loaded frame (sets v_kind / v_bit, v_pos := 1). Cell 0 is the start
  // cell or data bit 0 (n >= 1): it can never end the frame nor be a stuff cell, so none of the
  // length / stuff arithmetic of select_cell is needed (keeps the command -> first bit path short).
  task select_first;
    begin
      sel_end = 1'b0;
      if (v_f_sbe) begin
        v_kind = K_START; v_bit = 1'b0;
      end else begin
        v_kind = K_DATA;
        v_bit  = v_f_lsb ? v_f_data[0] : v_f_data[v_f_nm1];
        if (v_bit) v_run = (v_run == 4'd15) ? 4'd15 : (v_run + 4'd1);
        else       v_run = 4'd0;
      end
      v_pos = 5'd1;
    end
  endtask

  // choose the next cell of the active frame (sets v_kind / v_bit, advances v_pos)
  task select_cell;
    reg [4:0] off, q, total;
    reg       hasp, stuff_now;
    begin
      q = 5'd0;
      sel_end = 1'b0;
      off   = v_f_sbe ? 5'd1 : 5'd0;
      hasp  = (v_f_par != 2'b00);
      total = off + v_f_n + (hasp ? 5'd1 : 5'd0) + {3'b000, v_f_stop};
      stuff_now = (v_kind == K_DATA) && (stuff_n != 3'd0) &&
                  (v_run == {1'b0, stuff_n});
      if (stuff_now) begin
        v_kind = K_STUFF; v_bit = 1'b0; v_run = 4'd0;
      end else if (v_pos >= total) begin
        sel_end = 1'b1;
      end else begin
        if (v_f_sbe && (v_pos == 5'd0)) begin
          v_kind = K_START; v_bit = 1'b0;
        end else begin
          q = v_pos - off;
          if (q < v_f_n) begin
            v_kind = K_DATA;
            v_bit  = v_f_lsb ? v_f_data[q] : v_f_data[v_f_n - 5'd1 - q];
            if (v_bit) v_run = (v_run == 4'd15) ? 4'd15 : (v_run + 4'd1);
            else       v_run = 4'd0;
          end else if (hasp && (q == v_f_n)) begin
            v_kind = K_PAR; v_bit = pbit_w;
          end else begin
            v_kind = K_STOP; v_bit = 1'b1;
          end
        end
        v_pos = v_pos + 5'd1;
      end
    end
  endtask

  // process one (non-stalled) tick of an active frame
  task tick_proc;
    reg [4:0] ph;
    reg       ended, nl, ckact, drv;
    begin
      nl    = 1'b0;
      ckact = 1'b0;
      ph    = v_phase;
      drv   = line_lvl[0];          // level actually on DAT in this cell (for arbitration)
      ended = 1'b0;
      if (ph == 5'd0) begin
        if (v_first) begin
          select_first;
          v_first = 1'b0;
        end else begin
          select_cell;
          ended = sel_end;
        end
        if (ended) begin
          v_done = 1'b1;
          if (slot_v || start_acc) begin
            load_frame(slot_v);
            if (slot_v) v_slot_v = 1'b0;
            else        cmd_used = 1'b1;
            select_first;
            v_first = 1'b0;
          end else begin
            v_active = 1'b0;
            if (ck_en) v_lvl[2] = ck_base;
          end
        end
      end
      if (v_active) begin
        if (ph == dout_t) begin
          nl = nrzi_en ? (v_bit ? line_lvl[0] : ~line_lvl[0]) : v_bit;
          v_lvl[0] = nl;
          drv      = nl;
          if (diff_en) v_lvl[1] = ~nl;
          if ((v_kind == K_DATA) && v_f_crc) begin
            v_crcv = 1'b1;
            v_crcb = v_bit;
          end
        end
        if (ck_en) begin
          ckact = (ph >= cka_t) && ((cki_t == 5'd0) || (ph < cki_t));
          v_lvl[2] = ckact ? ~ck_base : ck_base;
        end
        v_phase = (ph == cell_len_m1) ? 5'd0 : (ph + 5'd1);
        if ((ph == samp_t) && (v_kind == K_DATA)) begin
          v_samp = 1'b1;
          // arbitration loss: its effects (frame / slot dropped, DAT + CLK released, a start arriving
          // in this cycle dropped as well) are applied LAST (see the main block), so the frame / slot
          // load enables do not depend on this long compare chain.
          if (arb_en && !v_f_noarb && drv && !dat_in) v_arb = 1'b1;
        end
      end else begin
        v_phase = 5'd0;
      end
    end
  endtask

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      active <= 1'b0; first_pend <= 1'b0; slot_v <= 1'b0;
      phase <= 5'd0; pos <= 5'd0; kind <= K_START; cur_bit <= 1'b0; run <= 4'd0;
      f_data <= 16'd0; f_n <= 5'd1; f_nm1 <= 4'd0; f_lsb <= 1'b0; f_sbe <= 1'b0; f_crc <= 1'b0;
      f_par <= 2'd0; f_stop <= 2'd0; f_noarb <= 1'b0;
      s_data <= 16'd0; s_nbm1 <= 4'd0; s_usecrc <= 1'b0; s_lsb <= 1'b0; s_sbe <= 1'b0;
      s_crc <= 1'b0; s_par <= 2'd0; s_stop <= 2'd0; s_noarb <= 1'b0;
      line_lvl <= 4'h7; line_oe <= 4'h0;   // CS level 0 = not selected: no pulse when oe turns on
      done <= 1'b0; samp_strobe <= 1'b0; arb_lost <= 1'b0; crc_valid <= 1'b0; crc_bit <= 1'b0;
    end else begin
      // ---- working copies ----
      v_active = active; v_first = first_pend; v_slot_v = slot_v;
      v_phase = phase; v_pos = pos; v_kind = kind; v_bit = cur_bit; v_run = run;
      v_f_data = f_data; v_f_n = f_n; v_f_nm1 = f_nm1; v_f_lsb = f_lsb; v_f_sbe = f_sbe; v_f_crc = f_crc;
      v_f_par = f_par; v_f_stop = f_stop; v_f_noarb = f_noarb;
      v_s_data = s_data; v_s_nbm1 = s_nbm1; v_s_usecrc = s_usecrc; v_s_lsb = s_lsb;
      v_s_sbe = s_sbe; v_s_crc = s_crc; v_s_par = s_par; v_s_stop = s_stop; v_s_noarb = s_noarb;
      v_lvl = line_lvl; v_oe = line_oe;
      v_done = 1'b0; v_samp = 1'b0; v_arb = 1'b0; v_crcv = 1'b0; v_crcb = 1'b0;
      cmd_used = 1'b0; sel_end = 1'b0;
      start_acc = start & ~slot_v;
      stall     = stretch_en & ck_en & line_lvl[2] & ~clk_in;

      // ---- engine SET (lowest priority) ----
      if (set_we) begin
        for (i = 0; i < 4; i = i + 1) begin
          if (set_mask[i]) begin
            v_lvl[i] = set_lvl[i];
            v_oe[i]  = set_oe[i];
          end
        end
      end

      if (soft_rst) begin
        v_active = 1'b0; v_first = 1'b0; v_slot_v = 1'b0; v_phase = 5'd0; v_pos = 5'd0;
        v_run = 4'd0; v_lvl = 4'h7; v_oe = 4'h0;
        v_done = 1'b0; v_samp = 1'b0; v_arb = 1'b0; v_crcv = 1'b0; v_crcb = 1'b0;
      end else if (abort) begin
        v_active = 1'b0; v_first = 1'b0; v_slot_v = 1'b0; v_phase = 5'd0;
        if (active && !first_pend) begin
          v_lvl[0] = 1'b1;
          if (diff_en) v_lvl[1] = 1'b0;
          if (ck_en)   v_lvl[2] = ck_base;
        end
      end else begin
        if (active && tick && !stall) tick_proc;
        if (start_acc && !cmd_used) begin
          if (!v_active) begin
            load_frame(1'b0);
            v_pos    = 5'd0;
            v_active = 1'b1;
            v_first  = 1'b1;
            v_phase  = 5'd0;
          end else begin
            v_slot_v   = 1'b1;
            v_s_data   = data16;
            v_s_nbm1   = nbits_m1;
            v_s_usecrc = use_crc;
            v_s_lsb    = lsb_first;
            v_s_sbe    = start_bit_en;
            v_s_par    = parity;
            v_s_stop   = stop_bits;
            v_s_crc    = crc_en;
            v_s_noarb  = no_arb;
          end
        end
        if (v_arb) begin         // arbitration loss, applied last (overrides everything above)
          v_active = 1'b0;
          v_slot_v = 1'b0;
          v_first  = 1'b0;
          v_phase  = 5'd0;
          v_lvl[0] = 1'b1;
          v_lvl[2] = 1'b1;
        end
      end
      if (coding_reset) v_run = 4'd0;

      // ---- commit ----
      active <= v_active; first_pend <= v_first; slot_v <= v_slot_v;
      phase <= v_phase; pos <= v_pos; kind <= v_kind; cur_bit <= v_bit; run <= v_run;
      f_data <= v_f_data; f_n <= v_f_n; f_nm1 <= v_f_nm1; f_lsb <= v_f_lsb; f_sbe <= v_f_sbe; f_crc <= v_f_crc;
      f_par <= v_f_par; f_stop <= v_f_stop; f_noarb <= v_f_noarb;
      s_data <= v_s_data; s_nbm1 <= v_s_nbm1; s_usecrc <= v_s_usecrc; s_lsb <= v_s_lsb;
      s_sbe <= v_s_sbe; s_crc <= v_s_crc; s_par <= v_s_par; s_stop <= v_s_stop; s_noarb <= v_s_noarb;
      line_lvl <= v_lvl; line_oe <= v_oe;
      done <= v_done; samp_strobe <= v_samp; arb_lost <= v_arb;
      crc_valid <= v_crcv; crc_bit <= v_crcb;
    end
  end

endmodule
