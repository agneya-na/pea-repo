/*
 * PEA - Protocol Emulator Array
 * Line-code engine: a programmable transducer between bits and pins.
 *
 * The line code is not a menu. It is a table of up to 128 states in SRAM,
 * loaded by the host and usually generated (and proved invertible) by
 * sw/pea/linecode.py. Entry {state, bit}:
 *
 *   [6:0]   next state
 *   [10:7]  output symbols, bit 7 first
 *   [13:11] number of output symbols, 0..4
 *   [14]    consume: the input bit was used (0 = look at the same bit again,
 *           for stuffing in TX and for more than 4 output bits in RX)
 *   [15]    flag: end of frame / code violation, stops the receiver
 *
 * TX: bits queued by a state machine -> table -> symbols on a pin.
 * RX: pin -> edge-resynchronised sampler -> table -> bits for a state machine.
 * Both directions use the same table memory on alternate clocks.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module pe_line (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        slot,           // 0: TX lookup, 1: RX lookup

    // host configuration: registers 0x15 .. 0x1E
    input  wire        h_wr,
    input  wire [4:0]  h_addr,
    input  wire [7:0]  h_data,
    input  wire        h_idle,
    output reg  [7:0]  h_rdata,
    input  wire [4:0]  h_raddr,

    // from the state machine that owns TX
    input  wire        tx_req,
    input  wire [1:0]  tx_kind,        // 0 data, 1 state change, 2 send CRC, 3 start CRC on TX bits
    input  wire [31:0] tx_data,
    input  wire [5:0]  tx_n,
    input  wire [6:0]  tx_arg,
    output wire        tx_rdy,

    // from the state machine that owns RX
    input  wire        rx_take,
    input  wire [3:0]  rx_n,
    output wire [7:0]  rx_data,
    output wire [4:0]  rx_cnt,
    input  wire        rx_arm,
    input  wire        rx_cmd,
    input  wire        tx_cmd,         // immediate commands from the TX owner
    input  wire [6:0]  rx_arg,

    output wire [1:0]  tx_owner,
    output wire [1:0]  rx_owner,
    output wire [7:0]  stat,           // {ovf, 0, rx_bit, rx_on, tx_busy, crc_ok, lost, event}

    // pins
    input  wire [31:0] pins_in,
    output reg  [23:0] p_val,          // {direction[7:0], value[15:0]}
    output reg  [23:0] p_mask
);

  // ------------------------------------------------------------------
  // configuration
  // ------------------------------------------------------------------
  reg [7:0]  t_addr;
  reg [7:0]  t_lo;
  reg        t_half;
  reg [15:0] c_div;
  reg [7:0]  c_frac;
  reg [7:0]  c_txp;            // [3:0] pin, [5] differential on pin+1, [6] open drain
  reg [6:0]  c_rxp;            // [4:0] pin, [5] pair: pin == pin+1 is an event, [6] resync on edges
  reg [4:0]  c_own;            // [1:0] TX owner, [3:2] RX owner, [4] arbitration
  reg [3:0]  c_ptr;
  reg [31:0] c_poly_a, c_magic_a;
  reg [7:0]  c_poly_b, c_magic_b;
  reg [7:0]  c_crc_a;          // [5:0] width, [6] initial ones, [7] send inverted
  reg [5:0]  c_crc_b;          // [3:0] width, [4] initial ones, [5] send inverted

  reg         twr;             // table write pending
  reg  [7:0]  twr_addr;
  reg  [15:0] twr_data;
  wire        twr_done;

  assign tx_owner = c_own[1:0];
  assign rx_owner = c_own[3:2];

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      t_addr <= 8'd0; t_lo <= 8'd0; t_half <= 1'b0;
      c_div <= 16'd2; c_frac <= 8'd0; c_txp <= 8'd15; c_rxp <= 7'd15; c_own <= 5'd0;
      c_ptr <= 4'd0; c_poly_a <= 32'd0; c_magic_a <= 32'd0; c_poly_b <= 8'd0;
      c_magic_b <= 8'd0; c_crc_a <= 8'd0; c_crc_b <= 6'd0;
      twr <= 1'b0; twr_addr <= 8'd0; twr_data <= 16'd0;
    end else begin
      if (twr_done) twr <= 1'b0;
      if (h_idle) begin
        t_half <= 1'b0;
        c_ptr  <= 4'd0;
      end
      if (h_wr) begin
        case (h_addr)
          5'h15: begin t_addr <= h_data; t_half <= 1'b0; end
          5'h16: begin
            t_half <= !t_half;
            if (!t_half) t_lo <= h_data;
            else begin
              twr      <= 1'b1;
              twr_addr <= t_addr;
              twr_data <= {h_data, t_lo};
              t_addr   <= t_addr + 8'd1;
            end
          end
          5'h17: c_div[7:0]  <= h_data;
          5'h18: c_div[15:8] <= h_data;
          5'h19: c_frac      <= h_data;
          5'h1A: c_txp       <= h_data;
          5'h1B: c_rxp       <= h_data[6:0];
          5'h1C: c_own       <= h_data[4:0];
          5'h1E: begin
            c_ptr <= c_ptr + 4'd1;
            case (c_ptr)
              4'd0:  c_poly_a[7:0]    <= h_data;
              4'd1:  c_poly_a[15:8]   <= h_data;
              4'd2:  c_poly_a[23:16]  <= h_data;
              4'd3:  c_poly_a[31:24]  <= h_data;
              4'd4:  c_magic_a[7:0]   <= h_data;
              4'd5:  c_magic_a[15:8]  <= h_data;
              4'd6:  c_magic_a[23:16] <= h_data;
              4'd7:  c_magic_a[31:24] <= h_data;
              4'd8:  c_crc_a          <= h_data;
              4'd9:  c_poly_b         <= h_data;
              4'd10: c_magic_b        <= h_data;
              4'd11: c_crc_b          <= {h_data[7:6], h_data[3:0]};
              default: ;
            endcase
          end
          default: ;
        endcase
      end
    end
  end

  // symbol period in clocks, minus one, plus the fractional carry; minimum 2 clocks
  wire [15:0] per_m1 = (c_div < 16'd2) ? 16'd1 : (c_div - 16'd1);

  // ------------------------------------------------------------------
  // table memory
  // ------------------------------------------------------------------
  wire        tl_req, rl_req;
  wire [7:0]  tl_addr, rl_addr;
  wire [15:0] tq;
  wire        lk_req = tl_req || rl_req;
  assign twr_done = twr && !lk_req;

  RM_IHPSG13_1P_256x16_c2_bm_bist u_sram (
      .A_CLK(clk), .A_MEN(lk_req || twr), .A_WEN(twr_done), .A_REN(lk_req),
      .A_ADDR(tl_req ? tl_addr : rl_req ? rl_addr : twr_addr),
      .A_DIN(twr_data), .A_BM(16'hFFFF), .A_DLY(1'b1), .A_DOUT(tq),
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
      .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
  );

  // ------------------------------------------------------------------
  // CRC
  // ------------------------------------------------------------------
  reg         crc_on_rx;
  wire        crc_init, crc_init_bank, crc_step, crc_din, crc_ok, crc_bank;
  wire [31:0] crc_state;
  wire [5:0]  crc_width;
  pe_crc u_crc (
      .clk(clk), .rst_n(rst_n), .init(crc_init), .init_bank(crc_init_bank),
      .step(crc_step), .din(crc_din),
      .poly_a(c_poly_a), .magic_a(c_magic_a), .poly_b(c_poly_b), .magic_b(c_magic_b),
      .ones_a(c_crc_a[6]), .ones_b(c_crc_b[4]), .width_a(c_crc_a[5:0]), .width_b(c_crc_b[3:0]),
      .bank(crc_bank), .state(crc_state), .width(crc_width), .ok(crc_ok)
  );

  // ------------------------------------------------------------------
  // TX: one queued item behind the shift register keeps the stream gapless
  // ------------------------------------------------------------------
  reg         hv;                       // queued item valid
  reg  [1:0]  hk;
  reg  [31:0] hd;
  reg  [5:0]  hn;
  reg  [6:0]  ha;
  reg         arm, arm_bank;            // start the CRC with the next item
  reg  [31:0] sh;                       // bits being encoded, bit 0 next
  reg  [5:0]  shn;
  reg         sh_crc;                   // these bits are the CRC itself
  reg  [6:0]  ts;                       // table state
  reg         tl_pend, tl_flush, flushed;
  reg  [3:0]  nx;                       // next symbol group
  reg  [2:0]  nxn;
  reg  [2:0]  cu;                       // rest of the current group
  reg  [1:0]  cun;
  reg         tbusy, tlev;
  reg  [15:0] tdiv;
  reg  [7:0]  tacc;
  reg         lost;

  wire sh_empty = (shn == 6'd0);
  wire tx_abort = (tx_cmd && tx_arg[4]);
  assign tx_rdy = !hv || lost;          // after losing arbitration, data is swallowed

  // Out of bits, the table still gets to insert what it owes (a stuff bit, the
  // rest of a long group) or what a new state begins with (a sync pattern, a
  // flag): look up bit 0 until an entry would consume it.
  wire want_flush = sh_empty && !flushed && !(hv && hk != 2'd1);
  assign tl_req  = !slot && !tl_pend && (nxn == 3'd0) && (!sh_empty || want_flush) && !lost;
  assign tl_addr = {ts, sh[0] && !sh_empty};

  wire tl_eat  = tl_pend && !tl_flush && tq[14];
  wire tl_emit = tl_pend && (!tl_flush || !tq[14]);

  wire pop_item = hv && sh_empty && !tl_pend && !tl_req && (hk != 2'd1 || flushed) &&
                  !(harm && hk == 2'd2);
  // "Start CRC" does not take a place in the queue, or it would tear a gap into
  // a fast stream: it marks the next item. Data restarts the CRC as it is taken;
  // "send CRC" (an empty message) first restarts it, then reads it.
  reg  harm;
  wire crc_tx_start = hv && harm && sh_empty && !tl_pend && !tl_req && (hk == 2'd0 || hk == 2'd2);

  wire [8:0] tacc_n = {1'b0, tacc} + {1'b0, c_frac};
  wire tick_tx  = tbusy ? (tdiv == 16'd0) : (nxn != 3'd0);
  wire take_nx  = tick_tx && (!tbusy || cun == 2'd0) && (nxn != 3'd0);
  wire sym_out  = take_nx || (tick_tx && tbusy && cun != 2'd0);
  wire sym      = (tbusy && cun != 2'd0) ? cu[0] : nx[0];
  // arbitration: we send 1 (released), the line is 0 in the middle of the symbol
  wire line_rx  = pins_in[c_rxp[4:0]];
  wire arb_lost = c_own[4] && tbusy && tlev && !line_rx && (tdiv == {1'b0, c_div[15:1]});

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      arm <= 1'b0; arm_bank <= 1'b0; harm <= 1'b0;
      hv <= 1'b0; hk <= 2'd0; hd <= 32'd0; hn <= 6'd0; ha <= 7'd0;
      sh <= 32'd0; shn <= 6'd0; sh_crc <= 1'b0; ts <= 7'd0;
      tl_pend <= 1'b0; tl_flush <= 1'b0; flushed <= 1'b1;
      nx <= 4'd0; nxn <= 3'd0; cu <= 3'd0; cun <= 2'd0;
      tbusy <= 1'b0; tlev <= 1'b1; tdiv <= 16'd0; tacc <= 8'd0; lost <= 1'b0;
    end else begin
      // queue
      if (tx_req && !hv && tx_kind == 2'd3) begin
        arm <= 1'b1; arm_bank <= tx_arg[1];
      end else if (tx_req && !hv) begin
        hv <= 1'b1; hk <= tx_kind; hd <= tx_data; hn <= tx_n; ha <= tx_arg;
        harm <= arm && (tx_kind != 2'd1);
        if (tx_kind != 2'd1) arm <= 1'b0;
      end
      if (crc_tx_start) harm <= 1'b0;
      if (pop_item) begin
        hv <= 1'b0;
        case (hk)
          2'd0: begin sh <= hd; shn <= hn; sh_crc <= 1'b0; end
          2'd1: begin ts <= ha; flushed <= 1'b0; end   // the new state may insert at once
          2'd2: begin
            sh     <= crc_state ^ {32{crc_bank ? c_crc_b[5] : c_crc_a[7]}};
            shn    <= crc_width;
            sh_crc <= 1'b1;
          end
          default: ;
        endcase
      end

      // table lookup
      tl_pend  <= tl_req;
      tl_flush <= tl_req && sh_empty;
      if (tl_emit) begin
        ts  <= tq[6:0];
        nx  <= tq[10:7];
        nxn <= tq[13:11];
      end
      if (tl_pend && tl_flush && tq[14]) flushed <= 1'b1;
      if (tl_eat) begin
        flushed <= 1'b0;
        sh  <= {1'b0, sh[31:1]};
        shn <= shn - 6'd1;
      end

      // symbol timer and output
      if (tick_tx) begin
        if (sym_out) begin
          tbusy <= 1'b1;
          tlev  <= sym;
          tdiv  <= per_m1 + {15'd0, tacc_n[8]};
          tacc  <= tacc_n[7:0];
          if (take_nx) begin
            cu  <= nx[3:1];
            cun <= nxn[1:0] - 2'd1;     // 1..4 -> 0..3
            nxn <= 3'd0;
          end else begin
            cu  <= {1'b0, cu[2:1]};
            cun <= cun - 2'd1;
          end
        end else begin
          tbusy <= 1'b0;
          tacc  <= 8'd0;
        end
      end else if (tbusy) tdiv <= tdiv - 16'd1;

      if (arb_lost) lost <= 1'b1;
      if (arb_lost || lost || tx_abort) begin
        arm <= 1'b0; hv <= 1'b0; shn <= 6'd0; nxn <= 3'd0; cun <= 2'd0; tl_pend <= 1'b0;
        tbusy <= 1'b0; tlev <= 1'b1; tacc <= 8'd0; flushed <= 1'b1;
      end
      if (tx_cmd && tx_arg[2]) lost <= 1'b0;
    end
  end

  wire tx_active = tbusy || hv || !sh_empty || tl_pend || (nxn != 3'd0) || !flushed;

  // ------------------------------------------------------------------
  // RX
  // ------------------------------------------------------------------
  reg         rx_on, rx_run;            // armed; timer running (first edge seen)
  reg         rlast;
  reg  [15:0] rdiv;
  reg  [7:0]  racc;
  reg         rs_v, rs_b;               // sampled symbol waiting for a lookup
  reg  [6:0]  rs;                       // table state
  reg         rl_pend;
  reg  [3:0]  pd;                       // decoded bits, one per clock into the queue
  reg  [2:0]  pdn;
  reg         ev, ev_pend, ovf;
  reg  [15:0] rq;
  reg  [4:0]  rqn;

  wire pair_in  = pins_in[c_rxp[4:0] + 5'd1];
  wire edge_in  = (line_rx != rlast);
  wire resync   = edge_in && (!rx_run || c_rxp[6]);
  wire sample   = rx_on && rx_run && !resync && (rdiv == 16'd0);
  wire se       = c_rxp[5] && (pair_in == line_rx);
  wire [8:0] racc_n = {1'b0, racc} + {1'b0, c_frac};

  assign rl_req  = slot && rs_v && (pdn == 3'd0);
  assign rl_addr = {rs, rs_b};

  wire push    = (pdn != 3'd0);
  wire [15:0] rq_sh = rx_take ? (rq >> rx_n) : rq;
  wire [4:0]  rqn_s = rx_take ? (rqn - {1'b0, rx_n}) : rqn;

  assign rx_data = rq[7:0];
  assign rx_cnt  = rqn;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_on <= 1'b0; rx_run <= 1'b0; rlast <= 1'b1; rdiv <= 16'd0; racc <= 8'd0;
      rs_v <= 1'b0; rs_b <= 1'b0; rs <= 7'd0; rl_pend <= 1'b0;
      pd <= 4'd0; pdn <= 3'd0; ev <= 1'b0; ev_pend <= 1'b0; ovf <= 1'b0;
      rq <= 16'd0; rqn <= 5'd0;
    end else begin
      rlast <= line_rx;

      if (rx_on) begin
        if (resync) begin               // aim at the middle of the symbol
          rx_run <= 1'b1;
          rdiv   <= {1'b0, c_div[15:1]} - {15'd0, (c_div[15:1] != 15'd0)};
          racc   <= 8'd0;
        end else if (rx_run) begin
          if (rdiv == 16'd0) begin
            rdiv <= per_m1 + {15'd0, racc_n[8]};
            racc <= racc_n[7:0];
          end else rdiv <= rdiv - 16'd1;
        end
      end

      if (rl_req) rs_v <= 1'b0;
      if (sample) begin
        if (se) ev_pend <= 1'b1;
        else begin
          rs_v <= 1'b1;
          rs_b <= line_rx;
        end
      end
      rl_pend <= rl_req;
      if (rl_pend) begin
        rs  <= tq[6:0];
        pd  <= tq[10:7];
        pdn <= tq[13:11];
        if (tq[15]) ev_pend <= 1'b1;
        if (!tq[14] && !sample) rs_v <= 1'b1;   // same symbol again
      end else if (push) begin
        pd  <= {1'b0, pd[3:1]};
        pdn <= pdn - 3'd1;
      end

      // bit queue
      rq  <= rq_sh;
      rqn <= rqn_s;
      if (push && !rl_pend) begin
        if (rqn_s[4]) ovf <= 1'b1;
        else begin
          rq[rqn_s[3:0]] <= pd[0];
          rqn            <= rqn_s + 5'd1;
        end
      end

      // the event is reported after the last bit reached the queue
      if (ev_pend && !push && !rs_v && !rl_pend) begin
        ev <= 1'b1; ev_pend <= 1'b0;
        rx_on <= 1'b0; rx_run <= 1'b0;
      end

      if (rx_cmd && rx_arg[2]) begin ev <= 1'b0; ovf <= 1'b0; end
      if (rx_cmd && rx_arg[3]) begin rx_on <= 1'b0; rx_run <= 1'b0; end
      if (rx_arm) begin
        rx_on <= 1'b1; rx_run <= 1'b0; rs <= rx_arg; rs_v <= 1'b0; rl_pend <= 1'b0;
        pdn <= 3'd0; ev <= 1'b0; ev_pend <= 1'b0; ovf <= 1'b0; rqn <= 5'd0;
      end
    end
  end

  // ------------------------------------------------------------------
  // CRC taps: raw bits, before encoding (TX) or after decoding (RX)
  // ------------------------------------------------------------------
  wire crc_rx_start = rx_cmd && rx_arg[0];
  assign crc_init      = crc_tx_start || crc_rx_start;
  assign crc_init_bank = crc_rx_start ? rx_arg[1] : arm_bank;
  assign crc_step      = crc_on_rx ? (push && !rl_pend) : (tl_eat && !sh_crc);
  assign crc_din       = crc_on_rx ? pd[0] : sh[0];

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) crc_on_rx <= 1'b0;
    else if (crc_init) crc_on_rx <= crc_rx_start;
  end

  assign stat = {ovf, 1'b0, (rqn != 5'd0), rx_on, tx_active, crc_ok, lost, ev};

  // ------------------------------------------------------------------
  // pin requests (registered, like the state machines')
  // ------------------------------------------------------------------
  wire        p_go  = sym_out || arb_lost;
  wire        p_lev = arb_lost || sym;
  wire [15:0] p_m   = 16'd1 << c_txp[3:0];
  wire [15:0] p_m1  = c_txp[5] ? {p_m[14:0], 1'b0} : 16'd0;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      p_val  <= 24'd0;
      p_mask <= 24'd0;
    end else if (c_txp[6]) begin          // open drain: value stays 0, direction = !level
      p_mask <= p_go ? {p_m[7:0], 16'd0} : 24'd0;
      p_val  <= p_lev ? 24'd0 : {p_m[7:0], 16'd0};
    end else begin
      p_mask <= p_go ? {8'd0, p_m | p_m1} : 24'd0;
      p_val  <= {8'd0, p_lev ? p_m : p_m1};
    end
  end

  // ------------------------------------------------------------------
  // read-back
  // ------------------------------------------------------------------
  always @(*) begin
    case (h_raddr)
      5'h15:   h_rdata = t_addr;
      5'h17:   h_rdata = c_div[7:0];
      5'h18:   h_rdata = c_div[15:8];
      5'h19:   h_rdata = c_frac;
      5'h1A:   h_rdata = c_txp;
      5'h1B:   h_rdata = {1'b0, c_rxp};
      5'h1C:   h_rdata = {3'd0, c_own};
      5'h1F:   h_rdata = stat;
      default: h_rdata = 8'h00;
    endcase
  end

endmodule
