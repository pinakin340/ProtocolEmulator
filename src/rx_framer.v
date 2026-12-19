`timescale 1ns/1ps
//==============================================================================
// rx_framer : programmable receive framer (PE-ARCH-001 section 12.2)
//
// Purpose
//   Turns the (already synchronised) line samples into words.  Three receive
//   styles share one datapath:
//     * sync   (async_mode = 0) : dat_in is sampled in every cycle in which
//                                 samp_strobe is high (lock-step with tx_framer).
//     * async frame (async_mode = 1, pkt_mode = 0, UART style):
//                                 hunt for the start edge, then start cell,
//                                 nbits data cells, optional parity cell and
//                                 stop cells, each sampled at phase samp_t
//                                 (optionally majority of samp_t-1/samp_t/samp_t+1).
//     * async packet (async_mode = 1, pkt_mode = 1, USB style):
//                                 NRZI decode, bit destuffing, SE0 = EOP,
//                                 DPLL-like re-synchronisation on every dat_in
//                                 transition.  The packet stays open across arms.
//
// Ports
//   clk, rst_n        single clock, rising edge; asynchronous active-low reset
//   soft_rst          synchronous clear of all state (arm cancelled, packet closed)
//   tick              one-cycle bit-cell tick (BRG x16_tick)
//   abort             synchronous: cancel the arm (no done) and close an open packet
//   dat_in, aux_in    synchronised line inputs
//   cell_len_m1       cell length - 1 (1..32 ticks per cell)
//   samp_t            sample phase inside a cell (1 .. cell_len_m1, and samp_t+1 <=
//                     cell_len_m1 when maj_en = 1).  Out-of-range values are clamped so
//                     that a decision always happens (the receiver never stalls); a
//                     decision phase of 0 (samp_t = 0 or CELL = 1) samples the line value
//                     of the cycle before the tick that starts the next cell
//   idle_lvl          idle level of dat_in; start level = ~idle_lvl, stop = idle_lvl
//   maj_en            majority-of-3 sampling
//   resync_en         packet mode: every dat_in transition re-zeroes the phase counter
//   nrzi_en           packet mode: NRZI decode (bit = sample == previous sample)
//   se0_en            packet mode: dat_in = 0 and aux_in = 0 at a sample is EOP
//   stuff_n           packet mode: destuff after stuff_n ones (0 = off)
//   timeout           hunt timeout in ticks (0 = none)
//   coding_reset      clears the destuff run counter and the NRZI previous sample
//   async_mode, pkt_mode, nbits_m1, lsb_first, start_bit_en, parity, stop_bits,
//   crc_en            per-frame fields, latched at arm (nbits_m1/lsb_first of the
//                     live inputs are used while a packet word is assembled while
//                     not armed)
//   arm               one-cycle request, accepted when busy = 0
//   auto_en           async frame mode only: whenever not busy, re-arm using the
//                     current per-frame inputs (re-arm happens in the cycle done
//                     pulses, so busy never drops between frames)
//                     Clearing auto_en (1 -> 0): an auto-armed arm that is still hunting
//                     (no start edge seen / false start returned to hunt) is cancelled
//                     silently (busy drops, no done, like abort); a frame already in
//                     progress completes normally (done / word_valid / word_auto) and is
//                     not re-armed.  An explicit arm (arm input) is never cancelled by
//                     auto_en.
//   samp_strobe       sync mode sample strobe
//   busy              an arm is outstanding (armed / hunting / receiving)
//   done              one-cycle pulse, exactly once per arm (word, EOP or timeout)
//   word_valid        one-cycle pulse together with done when a word is delivered
//   word_auto         one-cycle pulse together with word_valid when the word belongs to an
//                     auto-armed frame (see auto_en below); the top pushes exactly these
//                     words into the RX buffer, so a frame that completes after auto_en
//                     was cleared is still pushed
//   word              received word, right aligned, zero extended (held between words)
//   parity_err, frame_err, stuff_err, timeout_err, eop
//                     one-cycle pulses (parity_err/frame_err coincide with done;
//                     stuff_err occurs at the offending stuff bit)
//   crc_valid, crc_bit  one-cycle pulse per decoded data bit while the current arm has
//                     crc_en (stuff bits excluded)
//
// Timing conventions
//   All outputs are registered; a pulse appears in the cycle after the cycle that
//   decided it.  Phase counter: when the start edge is detected (clk level, dat_in
//   versus its history) the counter is set to 0, every tick increments it, the tick
//   on which it becomes k is "phase k", and it wraps to 0 after cell_len_m1.  The
//   cell decision is taken at phase samp_t (single sample) or at phase samp_t+1 with
//   the majority of the samples at phases samp_t-1, samp_t, samp_t+1.
//
// Interpretations (spec ambiguities)
//   * Async frame mode always has a start cell (start_bit_en is not used); the
//     start edge is the start cell.  Data bits are the raw line levels; only the
//     start (~idle_lvl) and stop (idle_lvl) cells follow idle_lvl.
//   * parity: 1 = even, 2 and 3 = odd (total ones including the parity bit).
//   * Packet words in progress while not armed: bits keep being shifted into the
//     word (using the live nbits_m1/lsb_first).  A word completing while not armed
//     is dropped and frame_err pulses.  An arm continues the word in progress.
//   * An EOP that arrives while not armed still pulses eop (and frame_err if a word
//     was in progress) but, with no arm outstanding, no done.
//   * A non-packet arm closes an open packet.  Packet arms never auto re-arm.
//   * At the SE0 decision the sampled dat value (majority if maj_en) and the
//     instantaneous aux_in are used.
//   * timeout counts ticks while armed and hunting since the arm (a false start does
//     not clear the count).
//   * abort/soft_rst do not disable auto_en: with auto_en still high the framer
//     re-arms in the next cycle.
//   * Packet start with D+/D- skew: if dat_in leaves idle while aux_in still reads like
//     SE0 (dat_in moved first), the start is taken as soon as aux_in follows (se0_pend).
//     An SE0 that returns to idle without aux_in ever following is not a start.
//   * Decision phase clamp: decision phase = samp_t (single) or samp_t+1 (majority),
//     limited to cell_len_m1.  Back-to-back frames with a decision phase of 0 (CELL = 1)
//     need at least one idle cycle between frames.
//   * No latches: the module is one clocked process, all outputs are registers.
//==============================================================================
module rx_framer #(
  parameter BUS_W = 16
) (
  input  wire clk,
  input  wire rst_n,
  input  wire soft_rst,
  input  wire tick,
  input  wire abort,
  input  wire dat_in,
  input  wire aux_in,
  input  wire [4:0] cell_len_m1,
  input  wire [4:0] samp_t,
  input  wire idle_lvl,
  input  wire maj_en,
  input  wire resync_en,
  input  wire nrzi_en,
  input  wire se0_en,
  input  wire [2:0] stuff_n,
  input  wire [15:0] timeout,
  input  wire coding_reset,
  // per-frame fields, latched at arm
  input  wire async_mode,
  input  wire pkt_mode,
  input  wire [3:0] nbits_m1,
  input  wire lsb_first,
  input  wire start_bit_en,
  input  wire [1:0] parity,
  input  wire [1:0] stop_bits,
  input  wire crc_en,
  input  wire arm,
  input  wire auto_en,
  input  wire samp_strobe,
  output wire busy,
  output reg  done,
  output reg  word_valid,
  output reg  word_auto,
  output reg  [BUS_W-1:0] word,
  output reg  parity_err,
  output reg  frame_err,
  output reg  stuff_err,
  output reg  timeout_err,
  output reg  eop,
  output reg  crc_valid,
  output reg  crc_bit
);

  localparam [2:0] ST_HUNT  = 3'd0,
                   ST_START = 3'd1,
                   ST_DATA  = 3'd2,
                   ST_PAR   = 3'd3,
                   ST_STOP  = 3'd4;

  // ---------------------------------------------------------------- state
  reg              armed;
  reg              l_async, l_pkt, l_lsb, l_crc;
  reg              l_auto;      // current arm is an auto (re-)arm; sticky until the next arm
  reg [3:0]        l_nbm1;
  reg [1:0]        l_par, l_stop;
  reg [2:0]        st;          // async frame state
  reg              pkt_open;
  reg [4:0]        cnt;         // phase counter
  reg [4:0]        bitcnt;      // bits assembled in the current word
  reg [BUS_W-1:0]  sr;          // word under assembly
  reg              par_acc, perr_acc, ferr_acc;
  reg [1:0]        stopcnt;
  reg              sa, sb;      // majority samples (phases samp_t-1, samp_t)
  reg              dat_q;       // dat_in one cycle ago
  reg              was_idle;    // dat_in was at idle_lvl one cycle ago
  reg              se0_pend;    // packet hunt: dat left idle while aux_in still looked like SE0
  reg              prev_s;      // NRZI previous sample
  reg [2:0]        run;         // destuff run counter
  reg [15:0]       tcnt;        // hunt timeout counter

  assign busy = armed;

  // ---------------------------------------------------------------- temporaries
  // (blocking, always written before being read in every pass of the process)
  reg              t_fin, t_rearm, t_se0, t_se0d, t_hunt_f, t_hunt_p;
  reg              t_edge_f, t_edge_p, t_act, t_dec, t_samp, t_bit, t_lsb;
  reg              t_cmp, t_pe, t_fe, t_tot, t_cancel;
  reg [4:0]        t_ncnt, t_nb;
  reg [5:0]        t_dp;
  reg [4:0]        t_dpc;
  reg              t_leave, t_dp0;
  reg [BUS_W-1:0]  t_nsr, t_w;

  // insert a received bit into the word under assembly
  function [BUS_W-1:0] ins_bit;
    input [BUS_W-1:0] s;
    input             b;
    input             lsb;
    input [4:0]       pos;
    reg   [BUS_W-1:0] one;
    begin
      one = {{(BUS_W-1){1'b0}}, b};
      if (lsb) ins_bit = s | (one << pos);
      else     ins_bit = {s[BUS_W-2:0], b};
    end
  endfunction

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      armed <= 1'b0;
      l_auto <= 1'b0; word_auto <= 1'b0;
      l_async <= 1'b0; l_pkt <= 1'b0; l_lsb <= 1'b0; l_crc <= 1'b0;
      l_nbm1 <= 4'd0; l_par <= 2'd0; l_stop <= 2'd0;
      st <= ST_HUNT;
      pkt_open <= 1'b0;
      cnt <= 5'd0; bitcnt <= 5'd0;
      sr <= {BUS_W{1'b0}};
      par_acc <= 1'b0; perr_acc <= 1'b0; ferr_acc <= 1'b0;
      stopcnt <= 2'd0;
      sa <= 1'b0; sb <= 1'b0;
      dat_q <= 1'b1; was_idle <= 1'b0; se0_pend <= 1'b0; prev_s <= 1'b1;
      run <= 3'd0; tcnt <= 16'd0;
      done <= 1'b0; word_valid <= 1'b0; word <= {BUS_W{1'b0}};
      parity_err <= 1'b0; frame_err <= 1'b0; stuff_err <= 1'b0;
      timeout_err <= 1'b0; eop <= 1'b0; crc_valid <= 1'b0; crc_bit <= 1'b0;
    end else begin
      // pulse defaults
      done <= 1'b0; word_valid <= 1'b0; word_auto <= 1'b0; parity_err <= 1'b0; frame_err <= 1'b0;
      stuff_err <= 1'b0; timeout_err <= 1'b0; eop <= 1'b0; crc_valid <= 1'b0;
      dat_q    <= dat_in;
      was_idle <= (dat_in == idle_lvl);

      if (soft_rst || abort) begin
        armed <= 1'b0;
        st <= ST_HUNT;
        pkt_open <= 1'b0;
        cnt <= 5'd0; bitcnt <= 5'd0;
        sr <= {BUS_W{1'b0}};
        run <= 3'd0; prev_s <= idle_lvl; tcnt <= 16'd0; se0_pend <= 1'b0;
        if (soft_rst) word <= {BUS_W{1'b0}};
      end else begin
        // ---------------------------------------------------- combinational helpers
        t_fin    = 1'b0;
        t_cmp    = 1'b0;
        t_pe     = 1'b0;
        t_fe     = 1'b0;
        t_w      = {BUS_W{1'b0}};
        t_nsr    = {BUS_W{1'b0}};
        t_bit    = 1'b0;
        t_tot    = 1'b0;
        t_rearm  = auto_en & async_mode & ~pkt_mode;
        t_se0    = se0_en & ~dat_in & ~aux_in;
        t_ncnt   = (cnt >= cell_len_m1) ? 5'd0 : (cnt + 5'd1);
        // decision phase: samp_t (single sample) or samp_t+1 (majority), clamped into
        // the cell so that a decision always happens (no stall for samp_t >= CELL)
        t_dp     = maj_en ? ({1'b0, samp_t} + 6'd1) : {1'b0, samp_t};
        t_dpc    = (t_dp > {1'b0, cell_len_m1}) ? cell_len_m1 : t_dp[4:0];
        t_dp0    = (t_dpc == 5'd0);
        // decision phase 0 (samp_t = 0 or CELL = 1): the decision tick is the tick that
        // starts the next cell, so the cell value is the one seen one cycle earlier
        t_samp   = t_dp0 ? dat_q :
                   (maj_en ? ((sa & sb) | (sa & dat_in) | (sb & dat_in)) : dat_in);
        t_dec    = (t_ncnt == t_dpc);
        t_se0d   = se0_en & ~t_samp & ~aux_in;
        t_hunt_f = armed & l_async & ~l_pkt & (st == ST_HUNT);
        t_hunt_p = armed & l_async &  l_pkt & ~pkt_open;
        t_leave  = (dat_in != idle_lvl);
        t_edge_f = t_hunt_f & was_idle & t_leave;
        // packet start: dat left idle and aux_in is not SE0.  If dat_in moved first
        // (D+/D- skew, transient SE0) the start is taken as soon as aux_in follows.
        t_edge_p = t_hunt_p & t_leave & (was_idle | se0_pend) & ~t_se0;
        t_act    = (armed & l_async & ~l_pkt & (st != ST_HUNT)) | pkt_open;
        t_lsb    = armed ? l_lsb : lsb_first;
        t_nb     = {1'b0, (armed ? l_nbm1 : nbits_m1)} + 5'd1;

        // ---------------------------------------------------- hunting / timeout
        if (t_hunt_p & t_leave & ~t_edge_p) se0_pend <= se0_pend | (was_idle & t_se0);
        else                                se0_pend <= 1'b0;
        if (t_edge_f) begin
          st <= ST_START;
          cnt <= 5'd0;
          sa <= dat_in; sb <= dat_in;
        end else if (t_edge_p) begin
          pkt_open <= 1'b1;
          cnt <= 5'd0;
          sa <= dat_in; sb <= dat_in;
          prev_s <= idle_lvl;
          run <= 3'd0;
          bitcnt <= 5'd0;
          sr <= {BUS_W{1'b0}};
        end else if ((t_hunt_f | t_hunt_p) & tick & (timeout != 16'd0)) begin
          if (({1'b0, tcnt} + 17'd1) >= {1'b0, timeout}) begin
            timeout_err <= 1'b1;
            t_fin = 1'b1;
          end else begin
            tcnt <= tcnt + 16'd1;
          end
        end

        // ---------------------------------------------------- sync mode
        if (armed & ~l_async & samp_strobe) begin
          t_nsr = ins_bit(sr, dat_in, l_lsb, bitcnt);
          if (l_crc) begin
            crc_valid <= 1'b1;
            crc_bit   <= dat_in;
          end
          if ((bitcnt + 5'd1) >= t_nb) begin
            t_fin = 1'b1;
            word <= t_nsr;
            word_valid <= 1'b1;
            bitcnt <= 5'd0;
            sr <= {BUS_W{1'b0}};
          end else begin
            bitcnt <= bitcnt + 5'd1;
            sr <= t_nsr;
          end
        end

        // ---------------------------------------------------- async cell processing
        if (t_act) begin
          if (pkt_open & resync_en & (dat_in != dat_q)) begin
            cnt <= 5'd0;                    // cell boundary seen on the line
          end else if (tick) begin
            cnt <= t_ncnt;
            if (maj_en) begin
              if (({1'b0, t_ncnt} + 6'd2) == {1'b0, t_dpc}) sa <= dat_in;
              if (({1'b0, t_ncnt} + 6'd1) == {1'b0, t_dpc}) sb <= dat_in;
            end
            if (t_dec) begin
              if (pkt_open) begin
                //------------------------------------------------ packet decision
                if (t_se0d) begin
                  eop <= 1'b1;
                  if (bitcnt != 5'd0) frame_err <= 1'b1;
                  pkt_open <= 1'b0;
                  bitcnt <= 5'd0;
                  sr <= {BUS_W{1'b0}};
                  run <= 3'd0;
                  st <= ST_HUNT;
                  if (armed) t_fin = 1'b1;
                end else begin
                  t_bit = nrzi_en ? ~(t_samp ^ prev_s) : t_samp;
                  prev_s <= t_samp;
                  if ((stuff_n != 3'd0) && (run == stuff_n)) begin
                    run <= 3'd0;                       // stuff bit: drop it
                    if (t_bit) stuff_err <= 1'b1;
                  end else begin
                    run <= t_bit ? (run + 3'd1) : 3'd0;
                    if (armed & l_crc) begin
                      crc_valid <= 1'b1;
                      crc_bit   <= t_bit;
                    end
                    t_nsr = ins_bit(sr, t_bit, t_lsb, bitcnt);
                    if ((bitcnt + 5'd1) >= t_nb) begin
                      bitcnt <= 5'd0;
                      sr <= {BUS_W{1'b0}};
                      if (armed) begin
                        t_fin = 1'b1;
                        word <= t_nsr;
                        word_valid <= 1'b1;
                      end else begin
                        frame_err <= 1'b1;             // word completed, nobody armed
                      end
                    end else begin
                      bitcnt <= bitcnt + 5'd1;
                      sr <= t_nsr;
                    end
                  end
                end
              end else begin
                //------------------------------------------------ async frame decision
                case (st)
                  ST_START: begin
                    if (t_samp == idle_lvl) begin
                      st <= ST_HUNT;                   // false start
                    end else begin
                      st <= ST_DATA;
                      bitcnt <= 5'd0;
                      sr <= {BUS_W{1'b0}};
                      par_acc <= 1'b0; perr_acc <= 1'b0; ferr_acc <= 1'b0;
                    end
                  end
                  ST_DATA: begin
                    t_nsr = ins_bit(sr, t_samp, l_lsb, bitcnt);
                    sr <= t_nsr;
                    par_acc <= par_acc ^ t_samp;
                    if (l_crc) begin
                      crc_valid <= 1'b1;
                      crc_bit   <= t_samp;
                    end
                    if ((bitcnt + 5'd1) >= t_nb) begin
                      bitcnt <= 5'd0;
                      if (l_par != 2'd0) begin
                        st <= ST_PAR;
                      end else if (l_stop != 2'd0) begin
                        st <= ST_STOP;
                        stopcnt <= 2'd0;
                      end else begin
                        t_cmp = 1'b1; t_w = t_nsr; t_pe = 1'b0; t_fe = 1'b0;
                      end
                    end else begin
                      bitcnt <= bitcnt + 5'd1;
                    end
                  end
                  ST_PAR: begin
                    t_tot = par_acc ^ t_samp;          // ones incl. parity bit, mod 2
                    t_pe  = l_par[1] ? ~t_tot : t_tot; // even: error if odd; odd: error if even
                    if (l_stop != 2'd0) begin
                      st <= ST_STOP;
                      stopcnt <= 2'd0;
                      perr_acc <= t_pe;
                    end else begin
                      t_cmp = 1'b1; t_w = sr; t_fe = 1'b0;
                    end
                  end
                  ST_STOP: begin
                    t_fe = ferr_acc | (t_samp != idle_lvl);
                    ferr_acc <= t_fe;
                    stopcnt <= stopcnt + 2'd1;
                    if ((stopcnt + 2'd1) >= l_stop) begin
                      t_cmp = 1'b1; t_w = sr; t_pe = perr_acc;
                    end
                  end
                  default: st <= ST_HUNT;
                endcase
                if (t_cmp) begin
                  t_fin = 1'b1;
                  word <= t_w;
                  word_valid <= 1'b1;
                  word_auto  <= l_auto;
                  parity_err <= t_pe;
                  frame_err  <= t_fe;
                  st <= ST_HUNT;
                  bitcnt <= 5'd0;
                  sr <= {BUS_W{1'b0}};
                end
              end
            end
          end
        end

        // ---------------------------------------------------- finish / arm
        t_cancel = armed & l_auto & ~auto_en & t_hunt_f & ~t_edge_f & ~t_fin;
        if (t_fin) begin
          done <= 1'b1;
          if (t_rearm) begin
            armed <= 1'b1;
            l_auto <= 1'b1;
            l_async <= async_mode; l_pkt <= pkt_mode; l_lsb <= lsb_first; l_crc <= crc_en;
            l_nbm1 <= nbits_m1; l_par <= parity; l_stop <= stop_bits;
            tcnt <= 16'd0;
            pkt_open <= 1'b0;
          end else begin
            armed <= 1'b0;
            tcnt <= 16'd0;
          end
        end else if (t_cancel) begin
          armed <= 1'b0;                       // auto_en cleared while still hunting
          tcnt <= 16'd0;
        end else if (~armed) begin
          if (arm | t_rearm) begin
            armed <= 1'b1;
            l_auto <= t_rearm & ~arm;
            l_async <= async_mode; l_pkt <= pkt_mode; l_lsb <= lsb_first; l_crc <= crc_en;
            l_nbm1 <= nbits_m1; l_par <= parity; l_stop <= stop_bits;
            tcnt <= 16'd0;
            st <= ST_HUNT;
            if (~(async_mode & pkt_mode)) begin
              pkt_open <= 1'b0;
              bitcnt <= 5'd0;
              sr <= {BUS_W{1'b0}};
            end
          end
        end

        // ---------------------------------------------------- coding reset (wins)
        if (coding_reset) begin
          run <= 3'd0;
          prev_s <= idle_lvl;
        end
      end
    end
  end

endmodule
