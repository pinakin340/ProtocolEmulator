`timescale 1ns/1ps
//==============================================================================
// spi_wb_bridge - SPI target to Wishbone B4 classic master (spec PE-ARCH-001 s.17.3)
//
// Purpose : gives an external host access to the whole register map over four pins.
//           SPI mode 0 (mode 3 also works), MSB first. SCK, CS_n and MOSI are oversampled in the clk domain,
//           so there is no second clock.
//
// Frame   : CS_n low, one BUS_W-bit command word, then BUS_W-bit data words, CS_n high.
//           command[BUS_W-1]   WR   1 = write, 0 = read
//           command[BUS_W-2]   INC  1 = address + 1 after every data word
//           command[ADR_W-1:0] word address; bits in between are reserved, send 0
//   write : every complete data word is written once. A partial word is discarded.
//   read  : the first word is fetched when the command is complete. While a data word is
//           read, MOSI bit 0 (the last bit) = 1 asks for one more word; 0 = no more. Nothing is
//           fetched unasked, so a read of BUF_RXDATA never loses a FIFO word.
//   MISO  : HELLO during the command word (link check), read data after it, 0 for write data
//           words and while CS_n is high.
//
// Timing  : SCK high and low time >= 5 clk each (6 MHz at clk = 60 MHz); CS_n low to first SCK
//           rise, last SCK fall to CS_n high and CS_n high time >= 5 clk.
//           MISO changes only after an SCK falling edge (3-4 clk) or a CS_n edge.
//
// Params  : BUS_W (>= ADR_W + 2), ADR_W, HELLO (word shown during the command)
// Ports   : clk, rst_n (already synchronised), spi_* pins, wb_* Wishbone master
//==============================================================================
module spi_wb_bridge #(
    parameter BUS_W = 16,
    parameter ADR_W = 10,
    parameter [BUS_W-1:0] HELLO = 16'h5045
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 spi_sck,
    input  wire                 spi_cs_n,
    input  wire                 spi_mosi,
    output wire                 spi_miso,
    output reg                  wb_cyc_o,
    output wire                 wb_stb_o,
    output reg                  wb_we_o,
    output reg  [ADR_W-1:0]     wb_adr_o,
    output reg  [BUS_W-1:0]     wb_dat_o,
    input  wire [BUS_W-1:0]     wb_dat_i,
    input  wire                 wb_ack_i
);
    function integer clog2(input integer v);
        integer i;
        begin
            clog2 = 1;
            for (i = 2; i < v; i = i * 2) clog2 = clog2 + 1;
        end
    endfunction
    localparam CNT_W = clog2(BUS_W);
    localparam [CNT_W-1:0] LAST = BUS_W - 1;

    // ---- input synchronisers (MOSI has the same delay as SCK) --------------------
    reg [2:0] sck_q;
    reg [1:0] cs_n_q, mosi_q;
    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            sck_q  <= 3'b000;
            cs_n_q <= 2'b11;
            mosi_q <= 2'b00;
        end else begin
            sck_q  <= {sck_q[1:0], spi_sck};
            cs_n_q <= {cs_n_q[0], spi_cs_n};
            mosi_q <= {mosi_q[0], spi_mosi};
        end
    wire sel      = ~cs_n_q[1];
    wire sck_rise = sel &  sck_q[1] & ~sck_q[2];
    wire sck_fall = sel & ~sck_q[1] &  sck_q[2];

    // ---- bit counter and shift registers ------------------------------------------
    reg  [CNT_W-1:0] cnt;
    reg              have_cmd;       // the command word of this frame is complete
    reg              wr, inc;        // command flags
    reg              rd_valid;       // wb_dat_o holds a fetched word that is not sent yet
    reg  [BUS_W-2:0] sh_in;
    reg  [BUS_W-1:0] sh_out;
    wire [BUS_W-1:0] word     = {sh_in, mosi_q[1]};
    wire             word_end = sck_rise & (cnt == LAST);

    assign wb_stb_o = wb_cyc_o;
    assign spi_miso = sel & sh_out[BUS_W-1];

    always @(posedge clk or negedge rst_n)
        if (!rst_n) begin
            cnt      <= {CNT_W{1'b0}};
            have_cmd <= 1'b0;
            wr       <= 1'b0;
            inc      <= 1'b0;
            rd_valid <= 1'b0;
            sh_in    <= {(BUS_W-1){1'b0}};
            sh_out   <= HELLO;
            wb_cyc_o <= 1'b0;
            wb_we_o  <= 1'b0;
            wb_adr_o <= {ADR_W{1'b0}};
            wb_dat_o <= {BUS_W{1'b0}};
        end else begin
            // Wishbone side. An access always runs to its ack, also if CS_n goes high.
            if (wb_cyc_o & wb_ack_i) begin
                wb_cyc_o <= 1'b0;
                if (inc) wb_adr_o <= wb_adr_o + 1'b1;
                if (!wb_we_o) begin              // the write data register doubles as read buffer
                    wb_dat_o <= wb_dat_i;
                    rd_valid <= 1'b1;
                end
            end

            // SPI side
            if (!sel) begin
                cnt      <= {CNT_W{1'b0}};
                have_cmd <= 1'b0;
                rd_valid <= 1'b0;
                sh_out   <= HELLO;
            end else begin
                if (sck_rise) begin
                    sh_in <= word[BUS_W-2:0];
                    cnt   <= word_end ? {CNT_W{1'b0}} : cnt + 1'b1;
                end
                if (sck_fall) begin
                    if (cnt != {CNT_W{1'b0}})
                        sh_out <= {sh_out[BUS_W-2:0], 1'b0};
                    else if (have_cmd) begin     // word boundary: next read word, or 0
                        sh_out   <= rd_valid ? wb_dat_o : {BUS_W{1'b0}};
                        rd_valid <= 1'b0;
                    end
                end

                if (word_end) begin
                    if (!have_cmd) begin
                        have_cmd <= 1'b1;
                        wr       <= word[BUS_W-1];
                        inc      <= word[BUS_W-2];
                        wb_adr_o <= word[ADR_W-1:0];
                        wb_we_o  <= word[BUS_W-1];
                        wb_cyc_o <= ~word[BUS_W-1];
                    end else if (wr) begin
                        wb_dat_o <= word;
                        wb_cyc_o <= 1'b1;
                    end else begin
                        wb_cyc_o <= word[0];
                    end
                end
            end
        end
endmodule
