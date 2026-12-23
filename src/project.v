/*
 * Copyright (c) 2024 Vansh Kasera
 *
 * PEA - Protocol Emulator Array
 * A reprogrammable protocol-emulation engine for Tiny Tapeout (IHP 130 nm).
 *
 *  - 4 PIO-class state machines; two 256 x 32 SRAM instruction memories, each
 *    shared by two state machines without contention
 *  - a line-code engine whose code (NRZI, Manchester, bit stuffing, anything
 *    a 128-state table can express) is loaded, not built in
 *  - programmable CRC up to 32 bits
 *  - per-SM FIFOs, fractional clock divider, side-set, IRQs, SM-to-SM chaining
 *  - host access through an SPI slave on ui[7:5] / uo[7]
 *
 * Pin index space seen by the state machines (5-bit pin numbers):
 *   0..7   uio[0..7]   bidirectional (value + direction)
 *   8..14  uo[0..6]    outputs (reads back the driven value)
 *   15     internal    output latch only (uo[7] is the host MISO)
 *   16..23 ui[0..7]    inputs  (ui[5..7] are also the host SPI pins)
 *   24..31 constant 0
 *
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

module tt_um_pea_protocol_emulator (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  localparam [7:0] ID_VALUE  = 8'h50;   // 'P'
  localparam [7:0] VERSION   = 8'h03;

  // host SPI interface
  wire       h_wr, h_rd_load, h_rd_done, h_idle, h_miso;
  wire [7:0] h_wr_addr, h_wr_data, h_rd_addr, h_rd_done_addr;
  reg  [7:0] h_rd_data;

  pe_spi_slave u_host (
      .clk(clk), .rst_n(rst_n),
      .sck_pin(ui_in[6]), .csn_pin(ui_in[7]), .mosi_pin(ui_in[5]),
      .miso(h_miso),
      .wr_en(h_wr), .wr_addr(h_wr_addr), .wr_data(h_wr_data),
      .rd_addr(h_rd_addr), .rd_data(h_rd_data),
      .rd_load(h_rd_load), .rd_done(h_rd_done), .rd_done_addr(h_rd_done_addr),
      .idle(h_idle)
  );

  // global registers
  reg  [3:0]  sm_en;
  reg         sync_bypass;
  reg  [7:0]  irq_q;
  reg  [7:0]  imem_addr;
  reg         imem_bank;
  reg  [1:0]  imem_bptr, imem_rptr;
  reg  [23:0] imem_stage;
  reg  [15:0] pin_out_q;
  reg  [7:0]  pin_oe_q;

  wire g_wr = h_wr && (h_wr_addr[7:5] == 3'd0);
  wire [3:0] restart  = (g_wr && h_wr_addr == 8'h03) ? h_wr_data[3:0] : 4'h0;
  reg  [3:0] fifo_clr;                        // in step with the restart inside pe_pair
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) fifo_clr <= 4'h0;
    else        fifo_clr <= (g_wr && h_wr_addr == 8'h03) ? h_wr_data[7:4] : 4'h0;
  end

  // instruction memory: bank 0 for SM0/SM1, bank 1 for SM2/SM3.
  // Written 4 bytes at a time. Writing IMEM_ADDR also reads that word back
  // into a register, which 4 bytes read from IMEM_DATA return; as the last of
  // them is sent, the next word is read.
  reg         slot;                                // whose turn on the shared memories
  wire        imem_wr = g_wr && (h_wr_addr == 8'h09) && (imem_bptr == 2'd3);
  wire        imem_aw = g_wr && (h_wr_addr == 8'h08);
  wire        imem_rn = h_rd_load && (h_rd_addr == 8'h09) && (imem_rptr == 2'd3);
  wire        imem_rd = imem_aw || imem_rn;
  wire [7:0]  imem_an = imem_aw ? h_wr_data : imem_rn ? imem_addr + 8'd1 : imem_addr;
  wire [1:0]  f_req, f_we;
  wire [31:0] f_wd    [0:1];
  wire [7:0]  f_addr  [0:1];
  wire [31:0] f_q     [0:1];
  wire [31:0] imem_rb [0:1];

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) slot <= 1'b0;
    else        slot <= !slot;
  end

  // two explicit instances: the names are used by the layout flow (config.json)
  pe_imem u_imem0 (
      .clk(clk), .rst_n(rst_n),
      .req(f_req[0]), .addr(f_addr[0]), .we(f_we[0]), .wdata(f_wd[0]), .q(f_q[0]),
      .h_wr(imem_wr && !imem_bank), .h_rd(imem_rd && !imem_bank),
      .h_addr(imem_an),
      .h_wdata({h_wr_data, imem_stage}), .h_rdata(imem_rb[0])
  );
  pe_imem u_imem1 (
      .clk(clk), .rst_n(rst_n),
      .req(f_req[1]), .addr(f_addr[1]), .we(f_we[1]), .wdata(f_wd[1]), .q(f_q[1]),
      .h_wr(imem_wr && imem_bank), .h_rd(imem_rd && imem_bank),
      .h_addr(imem_an),
      .h_wdata({h_wr_data, imem_stage}), .h_rdata(imem_rb[1])
  );

  // input synchronisers
  reg [7:0] ui_s1, ui_s2, uio_s1, uio_s2;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ui_s1 <= 8'h0; ui_s2 <= 8'h0; uio_s1 <= 8'h0; uio_s2 <= 8'h0;
    end else begin
      ui_s1 <= ui_in;  ui_s2  <= ui_s1;
      uio_s1 <= uio_in; uio_s2 <= uio_s1;
    end
  end
  // SYNC_BYPASS takes the first flip-flop instead of the second
  wire [7:0] ui_v  = sync_bypass ? ui_s1  : ui_s2;
  wire [7:0] uio_v = sync_bypass ? uio_s1 : uio_s2;

  reg  [23:0] pin_n;                       // {direction[7:0], value[15:0]}
  wire [31:0] pins_in = {8'h00, ui_v, pin_out_q[15:8], uio_v};
  wire [31:0] pins_nx = {8'h00, sync_bypass ? ui_in : ui_s1, pin_n[15:8], sync_bypass ? uio_in : uio_s1};

  // state machine blocks
  wire [7:0]   sm_rd   [0:3];
  wire [7:0]   hf_rd   [0:3];
  wire [23:0]  pa_val [0:1], pa_mask [0:1], pb_val [0:1], pb_mask [0:1];
  wire [15:0]  irq_set_a, irq_clr_a;
  wire [3:0]   chain_push, chain_full;
  wire [127:0] chain_data;
  wire [3:0]   st_tx_full, st_tx_empty, st_rx_full, st_rx_empty;

  // line-code engine: any state machine may own its TX side and its RX side
  wire [1:0]   lp_tx_req, lp_rx_take, lp_rx_arm, lp_cmd;      // per execute unit
  wire [1:0]   lp_tx_kind [0:1];
  wire [31:0]  lp_tx_data [0:1];
  wire [5:0]   lp_tx_n    [0:1];
  wire [6:0]   lp_arg     [0:1];
  wire         ln_tx_rdy;
  wire [7:0]   ln_rx_data, ln_stat, ln_rdata;
  wire [4:0]   ln_rx_cnt;
  wire [1:0]   ln_txo, ln_rxo;
  wire [23:0]  ln_val, ln_mask;
  wire         ln_t = (ln_txo[0] == slot);                    // the owner executes now
  wire         ln_r = (ln_rxo[0] == slot);

  // Requests are registered: the engine acts one clock later, still before the
  // state machine's next slot, so programs cannot tell.
  reg         lt_req, lt_cmd, lr_take, lr_arm, lr_cmd;
  reg  [1:0]  lt_kind;
  reg  [31:0] lt_data;
  reg  [5:0]  lt_n;
  reg  [6:0]  lt_arg, lr_arg;
  reg  [3:0]  lr_n;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      {lt_req, lt_cmd, lr_take, lr_arm, lr_cmd} <= 5'd0;
      lt_kind <= 2'd0; lt_data <= 32'h0; lt_n <= 6'd0; lt_arg <= 7'd0; lr_arg <= 7'd0; lr_n <= 4'd0;
    end else begin
      lt_req  <= ln_t && lp_tx_req[ln_txo[1]];
      lt_cmd  <= ln_t && lp_cmd[ln_txo[1]];
      lt_kind <= lp_tx_kind[ln_txo[1]];
      lt_data <= lp_tx_data[ln_txo[1]];
      lt_n    <= lp_tx_n[ln_txo[1]];
      lt_arg  <= lp_arg[ln_txo[1]];
      lr_take <= ln_r && lp_rx_take[ln_rxo[1]];
      lr_arm  <= ln_r && lp_rx_arm[ln_rxo[1]];
      lr_cmd  <= ln_r && lp_cmd[ln_rxo[1]];
      lr_n    <= lp_tx_n[ln_rxo[1]][3:0];
      lr_arg  <= lp_arg[ln_rxo[1]];
    end
  end

  pe_line u_line (
      .clk(clk), .rst_n(rst_n), .slot(slot),
      .h_wr(g_wr), .h_addr(h_wr_addr[4:0]), .h_data(h_wr_data), .h_idle(h_idle),
      .h_rdata(ln_rdata), .h_raddr(h_rd_addr[4:0]),
      .tx_req(lt_req), .tx_kind(lt_kind), .tx_data(lt_data), .tx_n(lt_n),
      .tx_arg(lt_arg), .tx_rdy(ln_tx_rdy), .tx_cmd(lt_cmd),
      .rx_take(lr_take), .rx_n(lr_n), .rx_data(ln_rx_data), .rx_cnt(ln_rx_cnt),
      .rx_arm(lr_arm), .rx_cmd(lr_cmd), .rx_arg(lr_arg),
      .tx_owner(ln_txo), .rx_owner(ln_rxo), .stat(ln_stat),
      .pins_in(pins_in),
      .p_val(ln_val), .p_mask(ln_mask)
  );

  // two execute units, each running two state machines on alternate clocks
  localparam CW = 76;
  wire [23:0]   sm_div   [0:3];
  wire [CW-1:0] sm_cfg   [0:3];
  wire [31:0]   sm_txd   [0:3];
  wire [31:0]   sm_rxd   [0:1];
  wire [3:0]    sm_txpop, sm_rxfull, sm_rxpush;
  wire [7:0]    sm_pc    [0:3];

  genvar i;
  generate
    for (i = 0; i < 2; i = i + 1) begin : g_pair
      pe_pair #(.CW(CW)) u_pair (
          .clk(clk), .rst_n(rst_n), .slot_n(!slot),
          .enable(sm_en[2*i+1:2*i]), .restart(restart[2*i+1:2*i]),
          .clkdiv({sm_div[2*i+1], sm_div[2*i]}), .cfg({sm_cfg[2*i+1], sm_cfg[2*i]}),
          .pcs({sm_pc[2*i+1], sm_pc[2*i]}),
          .f_req(f_req[i]), .f_addr(f_addr[i]), .f_we(f_we[i]), .f_wdata(f_wd[i]), .f_data(f_q[i]),
          .l_tx_req(lp_tx_req[i]), .l_tx_kind(lp_tx_kind[i]),
          .l_tx_data(lp_tx_data[i]), .l_tx_n(lp_tx_n[i]),
          .l_tx_rdy(ln_tx_rdy || (ln_txo != {i[0], slot})),
          .l_rx_take(lp_rx_take[i]), .l_rx_data(ln_rx_data),
          .l_rx_cnt((ln_rxo == {i[0], slot}) ? ln_rx_cnt : 5'd0),
          .l_rx_arm(lp_rx_arm[i]), .l_cmd(lp_cmd[i]), .l_arg(lp_arg[i]), .l_stat(ln_stat),
          .pins_now(pins_in), .pins_next(pins_nx),
          .pa_val(pa_val[i]), .pa_mask(pa_mask[i]), .pb_val(pb_val[i]), .pb_mask(pb_mask[i]),
          .irq_in(irq_q), .irq_set(irq_set_a[8*i +: 8]), .irq_clr(irq_clr_a[8*i +: 8]),
          .tx_empty_v(st_tx_empty[2*i+1:2*i]), .tx_data_v({sm_txd[2*i+1], sm_txd[2*i]}),
          .tx_pop_v(sm_txpop[2*i+1:2*i]), .rx_full_v(sm_rxfull[2*i+1:2*i]),
          .rx_push_v(sm_rxpush[2*i+1:2*i]), .rx_data_o(sm_rxd[i])
      );
    end

    for (i = 0; i < 4; i = i + 1) begin : g_sm
      wire blk_sel = (h_wr_addr[7:5] == (i + 1));
      wire hf_sel  = (h_wr_addr == (8'h10 + i));
      wire rd_sel  = (h_rd_addr == (8'h10 + i));
      wire rdd_sel = (h_rd_done_addr == (8'h10 + i));

      pe_smio #(.CW(CW)) u_io (
          .clk(clk), .rst_n(rst_n), .fifo_clr(fifo_clr[i]),
          .host_wr(h_wr && blk_sel),
          .host_off(h_wr ? h_wr_addr[4:0] : h_rd_addr[4:0]),
          .host_wdata(h_wr_data),
          .host_rdata(sm_rd[i]),
          .hf_wr(h_wr && hf_sel),
          .hf_rdload(h_rd_load && rd_sel),
          .hf_rddone(h_rd_done && rdd_sel),
          .hf_rdata(hf_rd[i]),
          .host_idle(h_idle),
          .clkdiv(sm_div[i]), .cfg(sm_cfg[i]), .pc(sm_pc[i]),
          .tx_dout(sm_txd[i]), .sm_tx_pop(sm_txpop[i]),
          .sm_rx_full(sm_rxfull[i]), .sm_rx_push(sm_rxpush[i]), .sm_rx_data(sm_rxd[i/2]),
          .chain_push_o(chain_push[i]), .chain_data_o(chain_data[32*i +: 32]),
          .chain_full_i(chain_full[(i + 1) % 4]),
          .chain_push_i(chain_push[(i + 3) % 4]), .chain_data_i(chain_data[32*((i + 3) % 4) +: 32]),
          .chain_full_o(chain_full[i]),
          .tx_full(st_tx_full[i]), .tx_empty(st_tx_empty[i]),
          .rx_full(st_rx_full[i]), .rx_empty(st_rx_empty[i])
      );
    end
  endgenerate

  // pin latches: the line-code engine has the highest priority, then SM3 .. SM0,
  // then host set/clear
  integer k;
  always @(*) begin
    pin_n = {pin_oe_q, pin_out_q};
    if (g_wr) begin
      case (h_wr_addr)
        8'h0A: pin_n[7:0]   = pin_n[7:0]   |  h_wr_data;
        8'h0B: pin_n[7:0]   = pin_n[7:0]   & ~h_wr_data;
        8'h0C: pin_n[15:8]  = pin_n[15:8]  |  h_wr_data;
        8'h0D: pin_n[15:8]  = pin_n[15:8]  & ~h_wr_data;
        8'h0E: pin_n[23:16] = pin_n[23:16] |  h_wr_data;
        8'h0F: pin_n[23:16] = pin_n[23:16] & ~h_wr_data;
        default: ;
      endcase
    end
    for (k = 0; k < 2; k = k + 1) begin
      pin_n = (pin_n & ~pa_mask[k]) | (pa_val[k] & pa_mask[k]);
      pin_n = (pin_n & ~pb_mask[k]) | (pb_val[k] & pb_mask[k]);
    end
    pin_n = (pin_n & ~ln_mask) | (ln_val & ln_mask);
  end

  wire [7:0] irq_set_all = irq_set_a[7:0] | irq_set_a[15:8];
  wire [7:0] irq_clr_all = irq_clr_a[7:0] | irq_clr_a[15:8];
  wire [7:0] irq_h_clr   = (g_wr && h_wr_addr == 8'h04) ? h_wr_data : 8'h0;
  wire [7:0] irq_h_set   = (g_wr && h_wr_addr == 8'h05) ? h_wr_data : 8'h0;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sm_en       <= 4'h0;
      sync_bypass <= 1'b0;
      irq_q       <= 8'h0;
      imem_addr   <= 8'd0;
      imem_bank   <= 1'b0;
      imem_bptr   <= 2'd0;
      imem_rptr   <= 2'd0;
      imem_stage  <= 24'h0;
      pin_out_q   <= 16'h0;
      pin_oe_q    <= 8'h0;
    end else begin
      {pin_oe_q, pin_out_q} <= pin_n;
      irq_q     <= (irq_q | irq_set_all | irq_h_set) & ~(irq_clr_all | irq_h_clr);

      if (h_idle) begin
        imem_bptr <= 2'd0;
        imem_rptr <= 2'd0;
      end else if (h_rd_done && h_rd_done_addr == 8'h09) imem_rptr <= imem_rptr + 2'd1;
      if (imem_rn) imem_addr <= imem_an;

      if (g_wr) begin
        case (h_wr_addr)
          8'h02: begin sm_en <= h_wr_data[3:0]; sync_bypass <= h_wr_data[4]; end
          8'h08: begin imem_addr <= h_wr_data; imem_bptr <= 2'd0; end
          8'h09: begin
            imem_bptr <= imem_bptr + 2'd1;
            case (imem_bptr)
              2'd0: imem_stage[7:0]   <= h_wr_data;
              2'd1: imem_stage[15:8]  <= h_wr_data;
              2'd2: imem_stage[23:16] <= h_wr_data;
              default: imem_addr <= imem_addr + 8'd1;
            endcase
          end
          8'h14: imem_bank <= h_wr_data[0];
          default: ;
        endcase
      end
    end
  end

  // host read mux
  always @(*) begin
    case (h_rd_addr[7:5])
      3'd1: h_rd_data = sm_rd[0];
      3'd2: h_rd_data = sm_rd[1];
      3'd3: h_rd_data = sm_rd[2];
      3'd4: h_rd_data = sm_rd[3];
      3'd0: begin
        case (h_rd_addr[4:0])
          5'h00: h_rd_data = ID_VALUE;
          5'h01: h_rd_data = VERSION;
          5'h02: h_rd_data = {3'd0, sync_bypass, sm_en};
          5'h04: h_rd_data = irq_q;
          5'h06: h_rd_data = {~st_rx_empty, st_tx_full};
          5'h07: h_rd_data = {st_rx_full, st_tx_empty};
          5'h08: h_rd_data = imem_addr;
          5'h09: h_rd_data = imem_rb[imem_bank][8*imem_rptr +: 8];
          5'h0A: h_rd_data = pin_out_q[7:0];
          5'h0B: h_rd_data = uio_v;
          5'h0C: h_rd_data = pin_out_q[15:8];
          5'h0D: h_rd_data = ui_v;
          5'h0E: h_rd_data = pin_oe_q;
          5'h10: h_rd_data = hf_rd[0];
          5'h11: h_rd_data = hf_rd[1];
          5'h12: h_rd_data = hf_rd[2];
          5'h13: h_rd_data = hf_rd[3];
          5'h14: h_rd_data = {7'd0, imem_bank};
          default: h_rd_data = ln_rdata;
        endcase
      end
      default: h_rd_data = 8'h00;
    endcase
  end

  // outputs
  assign uio_out = pin_out_q[7:0];
  assign uio_oe  = pin_oe_q;
  assign uo_out  = {h_miso, pin_out_q[14:8]};

  wire _unused = &{ena, pin_out_q[15], 1'b0};

endmodule
