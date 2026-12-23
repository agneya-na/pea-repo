/*
 * PEA - Protocol Emulator Array
 * Everything of a state machine but its execute unit (pe_pair.v):
 * configuration registers, TX/RX FIFOs,
 * host byte-port and SM-to-SM chaining.
 *
 * Register offsets (host address = 0x20*(n+1) + offset):
 *   0x00 CLKDIV_INT_L   0x01 CLKDIV_INT_H   0x02 CLKDIV_FRAC
 *   0x03 WRAP_TOP       0x04 WRAP_BOTTOM    0x05 START_PC
 *   0x06 JMP_PIN        0x07 OUT_BASE       0x08 OUT_COUNT
 *   0x09 SET_BASE       0x0A SET_COUNT      0x0B IN_BASE
 *   0x0C SIDESET_BASE   0x0D SIDESET_CFG    0x0E SHIFT_CFG
 *   0x0F PULL_THRESH    0x10 PUSH_THRESH    0x11 FIFO_LEVEL (R)
 *   0x12 PC (R)         0x13 CHAIN_CFG
 *
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module pe_smio #(
    parameter CW = 76
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        fifo_clr,

    // host register access
    input  wire        host_wr,
    input  wire [4:0]  host_off,
    input  wire [7:0]  host_wdata,
    output reg  [7:0]  host_rdata,       // for host_off (combinational)

    // host FIFO data port
    input  wire        hf_wr,            // byte written to TX port
    input  wire        hf_rdload,        // RX port byte is being loaded into the SPI shifter
    input  wire        hf_rddone,        // RX port byte fully shifted out (commit)
    output wire [7:0]  hf_rdata,
    input  wire        host_idle,        // SPI CS inactive: realign byte counters

    // execute unit
    output wire [23:0]   clkdiv,
    output wire [CW-1:0] cfg,
    input  wire [7:0]    pc,
    output wire [31:0]   tx_dout,
    input  wire          sm_tx_pop,
    output wire          sm_rx_full,
    input  wire          sm_rx_push,
    input  wire [31:0]   sm_rx_data,

    // chaining: our pushes -> next SM's TX FIFO
    output wire        chain_push_o,
    output wire [31:0] chain_data_o,
    input  wire        chain_full_i,
    // chaining: previous SM pushes into our TX FIFO
    input  wire        chain_push_i,
    input  wire [31:0] chain_data_i,
    output wire        chain_full_o,

    // status
    output wire        tx_full,
    output wire        tx_empty,
    output wire        rx_full,
    output wire        rx_empty
);

  // ------------------------------------------------------------------
  // configuration registers
  // ------------------------------------------------------------------
  reg [15:0] c_div_int;
  reg [7:0]  c_div_frac;
  reg [7:0]  c_wrap_top, c_wrap_bot, c_start;
  reg [4:0]  c_jmp_pin, c_out_base, c_set_base, c_in_base, c_ss_base;
  reg [4:0]  c_out_count;
  reg [2:0]  c_set_count;
  reg [4:0]  c_ss_cfg;        // [2:0] count, [3] opt, [4] pindirs
  reg [7:0]  c_shift;         // [0] out_right [1] in_right [2] autopull [3] autopush
                              // [5:4] fifo bytes-1 [6] tx msb-align [7] rx msb-align
  reg [4:0]  c_pull_thr, c_push_thr;
  reg        c_chain;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      c_div_int   <= 16'd1;
      c_div_frac  <= 8'd0;
      c_wrap_top  <= 8'd255;
      c_wrap_bot  <= 8'd0;
      c_start     <= 8'd0;
      c_jmp_pin   <= 5'd0;
      c_out_base  <= 5'd0;
      c_out_count <= 5'd0;
      c_set_base  <= 5'd0;
      c_set_count <= 3'd0;
      c_in_base   <= 5'd0;
      c_ss_base   <= 5'd0;
      c_ss_cfg    <= 5'd0;
      c_shift     <= 8'h03;
      c_pull_thr  <= 5'd0;
      c_push_thr  <= 5'd0;
      c_chain     <= 1'b0;
    end else if (host_wr) begin
      case (host_off)
        5'h00: c_div_int[7:0]  <= host_wdata;
        5'h01: c_div_int[15:8] <= host_wdata;
        5'h02: c_div_frac      <= host_wdata;
        5'h03: c_wrap_top      <= host_wdata;
        5'h04: c_wrap_bot      <= host_wdata;
        5'h05: c_start         <= host_wdata;
        5'h06: c_jmp_pin       <= host_wdata[4:0];
        5'h07: c_out_base      <= host_wdata[4:0];
        5'h08: c_out_count     <= (host_wdata > 8'd16) ? 5'd16 : host_wdata[4:0];
        5'h09: c_set_base      <= host_wdata[4:0];
        5'h0A: c_set_count     <= host_wdata[2:0];
        5'h0B: c_in_base       <= host_wdata[4:0];
        5'h0C: c_ss_base       <= host_wdata[4:0];
        5'h0D: c_ss_cfg        <= host_wdata[4:0];
        5'h0E: c_shift         <= host_wdata;
        5'h0F: c_pull_thr      <= host_wdata[4:0];
        5'h10: c_push_thr      <= host_wdata[4:0];
        5'h13: c_chain         <= host_wdata[0];
        default: ;
      endcase
    end
  end

  wire [1:0] nbytes_m1 = c_shift[5:4];

  // ------------------------------------------------------------------
  // FIFOs
  // ------------------------------------------------------------------
  wire [31:0] rx_dout;
  wire [2:0]  tx_level;
  wire [2:0]  rx_level;

  // host TX staging
  wire [7:0]  hf_wdata_byte = host_wdata;
  reg  [1:0]  tx_bidx;
  reg  [23:0] tx_stage;
  // The last byte of a word marks it ready; it is pushed in the next clock in
  // which no chained state machine pushes. (The bytes stay put until then:
  // the host needs dozens of clocks for the next one.)
  reg         hready;
  wire        host_push = hready && !chain_push_i;
  reg  [31:0] host_word;
  always @(*) begin
    case (tx_bidx)
      2'd0: host_word = {24'd0, hf_wdata_byte};
      2'd1: host_word = {16'd0, hf_wdata_byte, tx_stage[7:0]};
      2'd2: host_word = {8'd0, hf_wdata_byte, tx_stage[15:0]};
      default: host_word = {hf_wdata_byte, tx_stage[23:0]};
    endcase
  end
  // MSB-align a short word for left-shifting programs
  wire [31:0] host_word_al = !c_shift[6] ? host_word :
                             (nbytes_m1 == 2'd0) ? {host_word[7:0], 24'd0} :
                             (nbytes_m1 == 2'd1) ? {host_word[15:0], 16'd0} :
                             (nbytes_m1 == 2'd2) ? {host_word[23:0], 8'd0} : host_word;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_bidx  <= 2'd0;
      tx_stage <= 24'd0;
      hready   <= 1'b0;
    end else if (host_push || fifo_clr) begin
      tx_bidx  <= 2'd0;
      tx_stage <= 24'd0;
      hready   <= 1'b0;
    end else if (host_idle && !hready) begin
      tx_bidx  <= 2'd0;
      tx_stage <= 24'd0;
    end else if (hf_wr) begin
      if (tx_bidx == nbytes_m1) hready <= 1'b1;
      else begin
        tx_bidx <= tx_bidx + 2'd1;
        case (tx_bidx)
          2'd0: tx_stage[7:0]   <= hf_wdata_byte;
          2'd1: tx_stage[15:8]  <= hf_wdata_byte;
          default: tx_stage[23:16] <= hf_wdata_byte;
        endcase
      end
    end
  end

  // TX FIFO: written by the host or by the previous state machine (chaining)
  wire tx_push = host_push || chain_push_i;
  wire [31:0] tx_din = chain_push_i ? chain_data_i : host_word_al;
  assign chain_full_o = tx_full || host_push;

  pe_fifo #(.W(32), .AW(2)) u_txf (
      .clk(clk), .rst_n(rst_n), .clr(fifo_clr),
      .push(tx_push), .din(tx_din),
      .pop(sm_tx_pop), .dout(tx_dout),
      .empty(tx_empty), .full(tx_full), .level(tx_level)
  );

  // RX side: own FIFO or chained into the next SM
  assign sm_rx_full = c_chain ? chain_full_i : rx_full;
  assign chain_push_o = c_chain && sm_rx_push;
  assign chain_data_o = sm_rx_data;

  wire rx_pop;
  pe_fifo #(.W(32), .AW(2)) u_rxf (
      .clk(clk), .rst_n(rst_n), .clr(fifo_clr),
      .push(sm_rx_push && !c_chain), .din(sm_rx_data),
      .pop(rx_pop), .dout(rx_dout),
      .empty(rx_empty), .full(rx_full), .level(rx_level)
  );

  // host RX byte port: bytes come straight from the FIFO head; the word is
  // popped after its last byte. A word that was empty when byte 0 was
  // fetched reads as all zeros and is not popped.
  reg  [1:0]  rx_bidx;
  reg         rx_lvalid;
  wire [31:0] rx_head_al = !c_shift[7] ? rx_dout :
                           (nbytes_m1 == 2'd0) ? {24'd0, rx_dout[31:24]} :
                           (nbytes_m1 == 2'd1) ? {16'd0, rx_dout[31:16]} :
                           (nbytes_m1 == 2'd2) ? {8'd0, rx_dout[31:8]} : rx_dout;
  wire        rx_ok   = (rx_bidx == 2'd0) ? !rx_empty : rx_lvalid;
  wire [31:0] rx_head = rx_ok ? rx_head_al : 32'h0;

  assign hf_rdata = (rx_bidx == 2'd0) ? rx_head[7:0] :
                    (rx_bidx == 2'd1) ? rx_head[15:8] :
                    (rx_bidx == 2'd2) ? rx_head[23:16] : rx_head[31:24];
  assign rx_pop = hf_rddone && (rx_bidx == nbytes_m1) && rx_lvalid;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_bidx   <= 2'd0;
      rx_lvalid <= 1'b0;
    end else if (host_idle || fifo_clr) begin
      rx_bidx   <= 2'd0;
      rx_lvalid <= 1'b0;
    end else begin
      if (hf_rdload && rx_bidx == 2'd0) rx_lvalid <= !rx_empty;
      if (hf_rddone) rx_bidx <= (rx_bidx == nbytes_m1) ? 2'd0 : rx_bidx + 2'd1;
    end
  end

  // ------------------------------------------------------------------
  // configuration seen by the execute unit (order as in pe_pair.v)
  // ------------------------------------------------------------------
  assign clkdiv = {c_div_int, c_div_frac};
  assign cfg = {c_start, c_wrap_top, c_wrap_bot, c_jmp_pin, c_out_base, c_out_count, c_set_base,
                c_set_count, c_in_base, c_ss_base, c_ss_cfg[4], c_ss_cfg[3], c_ss_cfg[2:0],
                c_shift[0], c_shift[1], c_shift[2], c_shift[3], c_pull_thr, c_push_thr};

  // ------------------------------------------------------------------
  // register read-back
  // ------------------------------------------------------------------
  always @(*) begin
    case (host_off)
      5'h00: host_rdata = c_div_int[7:0];
      5'h01: host_rdata = c_div_int[15:8];
      5'h02: host_rdata = c_div_frac;
      5'h03: host_rdata = c_wrap_top;
      5'h04: host_rdata = c_wrap_bot;
      5'h05: host_rdata = c_start;
      5'h06: host_rdata = {3'd0, c_jmp_pin};
      5'h07: host_rdata = {3'd0, c_out_base};
      5'h08: host_rdata = {3'd0, c_out_count};
      5'h09: host_rdata = {3'd0, c_set_base};
      5'h0A: host_rdata = {5'd0, c_set_count};
      5'h0B: host_rdata = {3'd0, c_in_base};
      5'h0C: host_rdata = {3'd0, c_ss_base};
      5'h0D: host_rdata = {3'd0, c_ss_cfg};
      5'h0E: host_rdata = c_shift;
      5'h0F: host_rdata = {3'd0, c_pull_thr};
      5'h10: host_rdata = {3'd0, c_push_thr};
      5'h11: host_rdata = {1'b0, rx_level, 1'b0, tx_level};
      5'h12: host_rdata = pc;
      5'h13: host_rdata = {7'd0, c_chain};
      default: host_rdata = 8'h00;
    endcase
  end

endmodule
