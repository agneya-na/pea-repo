/*
 * PEA - Protocol Emulator Array
 * Two programmable I/O state machines (PIO-class) on one execute unit.
 *
 * An instruction needs two clocks: one to fetch it from SRAM and one to
 * execute it. So one SRAM and one execute unit serve two state machines, on
 * alternate clocks (slot), and neither can disturb the other.
 *
 * Time stays exact: a tick that falls in the other machine's slot executes
 * one clock later, but it sees the pins as they were at the tick, and its pin
 * writes reach the pins the same number of clocks after the tick (see "time").
 *
 * 32-bit instruction word:
 *   [31:24] delay   [23:22] 0   [21] memory access (MOV)
 *   [20] line status select (JMP, WAIT)
 *   [19:18] JMP address [7:6]   [17:15] opcode
 *   [14:10] side-set            [9:0] arguments
 * See docs/ISA.md for the full encoding.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module pe_pair #(
    parameter CW = 76
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          slot_n,        // !slot, one clock early: which machine executes next
    input  wire [1:0]    enable,
    input  wire [1:0]    restart,
    input  wire [47:0]   clkdiv,        // per machine {int[15:0], frac[7:0]}
    input  wire [2*CW-1:0] cfg,         // per machine, see pe_smio.v
    output wire [15:0]   pcs,

    // instruction memory
    output wire          f_req,
    output wire [7:0]    f_addr,
    output wire          f_we,          // a program stores f_wdata instead
    output wire [31:0]   f_wdata,
    input  wire [31:0]   f_data,        // valid in the clock after f_req

    // line-code engine, all for machine `slot`
    output reg           l_tx_req,      // queue {l_tx_kind, l_tx_data, l_tx_n}
    output reg  [1:0]    l_tx_kind,     // 0 data, 1 state change, 2 send CRC, 3 start CRC
    output wire [31:0]   l_tx_data,     // first bit on the wire = bit 0
    output wire [5:0]    l_tx_n,
    input  wire          l_tx_rdy,
    output reg           l_rx_take,     // remove l_tx_n bits from the RX queue
    input  wire [7:0]    l_rx_data,     // oldest bit = bit 0
    input  wire [4:0]    l_rx_cnt,
    output reg           l_rx_arm,      // start hunting in table state l_arg
    output reg           l_cmd,         // immediate command l_arg
    output wire [6:0]    l_arg,
    input  wire [7:0]    l_stat,

    // pins: two write requests per clock, "a" is applied first
    input  wire [31:0]   pins_next,     // what pins_now will be in the next clock
    input  wire [31:0]   pins_now,
    output wire [23:0]   pa_val,        // {dir[7:0], value[15:0]}
    output wire [23:0]   pa_mask,
    output wire [23:0]   pb_val,
    output wire [23:0]   pb_mask,

    // shared IRQ flags
    input  wire [7:0]    irq_in,
    output reg  [7:0]    irq_set,
    output reg  [7:0]    irq_clr,

    // FIFOs, per machine
    input  wire [1:0]    tx_empty_v,
    input  wire [63:0]   tx_data_v,
    output wire [1:0]    tx_pop_v,
    input  wire [1:0]    rx_full_v,
    output reg  [1:0]    rx_push_v,     // registered: one clock after the push
    output reg  [31:0]   rx_data_o
`ifdef FORMAL
    // for formal/isolation.v: all state of machine 0, and the shared stages
    , output wire [187:0] f_m0, output wire [CW+117:0] f_sel, output wire [32:0] f_fetch, output wire [49:0] f_e, output wire [45:0] f_q, output wire [48:0] f_o,
    output wire [31:0] f_pins_d, output wire f_slots
`endif
);

  // ------------------------------------------------------------------
  // helpers
  // ------------------------------------------------------------------
  function [31:0] rotl;
    input [31:0] v;
    input [4:0]  s;
    rotl = (v << s) | (v >> (6'd32 - {1'b0, s}));
  endfunction

  function [31:0] rotr;
    input [31:0] v;
    input [4:0]  s;
    rotr = (v >> s) | (v << (6'd32 - {1'b0, s}));
  endfunction

  function [31:0] maskn;          // n = 0..32 low ones
    input [5:0] n;
    maskn = n[5] ? 32'hFFFF_FFFF : ((32'd1 << n[4:0]) - 32'd1);
  endfunction

  function [31:0] bitrev;
    input [31:0] v;
    integer k;
    begin
      for (k = 0; k < 32; k = k + 1) bitrev[k] = v[31-k];
    end
  endfunction

  function [5:0] sat32;           // saturate 7-bit count to 32
    input [6:0] v;
    sat32 = (v > 7'd32) ? 6'd32 : v[5:0];
  endfunction

  // v - 1, given which of the three low bytes are zero: a borrow never ripples
  // through more than one byte
  function [31:0] dec;
    input [31:0] v;
    input [2:0]  z;
    dec = {(&z)    ? v[31:24] - 8'd1 : v[31:24],
           (&z[1:0]) ? v[23:16] - 8'd1 : v[23:16],
           z[0]    ? v[15:8]  - 8'd1 : v[15:8],
           v[7:0] - 8'd1};
  endfunction

  reg slot;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) slot <= 1'b0;
    else        slot <= slot_n;
  end

  // ------------------------------------------------------------------
  // Machine state is a ring of two. The execute unit always works on *_q and
  // writes *_w; the machines change places every clock. So no multiplexer
  // selects a machine, and nothing hangs on the slot bit.
  //
  // While a machine waits, whatever its next instruction may need is worked
  // out from *_w and registered along with *_q: is it time, the input pins and
  // their rotation, OSR or a fresh word, the zero flags. The execute clock then
  // starts with the answers.
  // ------------------------------------------------------------------
  reg [1:0] en, rs;                     // enable, restart: inputs come a clock early
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin en <= 2'b00; rs <= 2'b00; end
    else        begin en <= enable; rs <= restart; end
  end

  reg [7:0]  pc_q, pc_w, delay_q, delay_w;
  reg [31:0] x_q, x_w, y_q, y_w, isr_q, isr_w, osr_q, osr_w;
  reg [5:0]  isr_cnt_q, isr_cnt_w, osr_cnt_q, osr_cnt_w;
  reg        irqw_q, irqw_w;            // IRQ wait: flag already set
  reg        mcap_q, mcap_w;            // loaded word arrives in this slot
  reg        mskip_q, mskip_w;          // second tick of a memory access
  assign pcs = slot ? {pc_q, pc_w} : {pc_w, pc_q};

  // configuration of the machine in this slot (packed in pe_smio.v)
  wire [7:0] wrap_top, wrap_bottom;
  wire [4:0] jmp_pin, out_base, set_base, in_base, ss_base, pull_thresh, push_thresh;
  wire [4:0] out_count;
  wire [2:0] set_count, ss_count;
  wire       ss_opt, ss_pindirs, out_right, in_right, autopull, autopush;
  wire [7:0] start_unused;
  wire [CW-1:0] cfg_n = slot_n ? cfg[2*CW-1:CW] : cfg[CW-1:0];
  reg  [CW-1:0] cfg_q;                  // chosen one clock ahead
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) cfg_q <= {CW{1'b0}};
    else        cfg_q <= cfg_n;
  end
  assign {start_unused, wrap_top, wrap_bottom, jmp_pin, out_base, out_count, set_base, set_count,
          in_base, ss_base, ss_pindirs, ss_opt, ss_count, out_right, in_right, autopull,
          autopush, pull_thresh, push_thresh} = cfg_q;
  // of the waiting machine
  wire [4:0] w_jmp_pin     = cfg_n[51:47];
  wire [4:0] w_in_base     = cfg_n[28:24];
  wire       w_autopull    = cfg_n[11];
  wire [4:0] w_pull_thresh = cfg_n[9:5];

  // head of the TX FIFO, also chosen one clock ahead
  reg         tx_empty;
  reg  [31:0] tx_data;
  wire [31:0] w_tx_data = slot_n ? tx_data_v[63:32] : tx_data_v[31:0];
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      tx_empty <= 1'b1;
      tx_data  <= 32'h0;
    end else begin
      tx_empty <= tx_empty_v[slot_n];
      tx_data  <= w_tx_data;
    end
  end
  wire        rx_full  = rx_full_v[slot];
  reg         tx_pop, rx_push;
  reg  [31:0] rx_data;
  assign tx_pop_v  = {tx_pop && slot, tx_pop && !slot};
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      rx_push_v <= 2'b00;
      rx_data_o <= 32'h0;
    end else begin
      rx_push_v <= {rx_push && slot, rx_push && !slot};
      rx_data_o <= rx_data;
    end
  end

  // ------------------------------------------------------------------
  // time: a fractional divider per machine makes ticks, at any clock
  // ------------------------------------------------------------------
  reg  [15:0] div_cnt [0:1];
  reg  [7:0]  div_acc [0:1];
  reg  [1:0]  div_zero;                 // registered (div_cnt == 0)
  reg  [1:0]  near;                     // registered: ticks before its next slot but one
  reg         late;                     // this machine ticked in the other's slot
  reg  [2:0]  run_sr  [0:1];            // enable, delayed until the first fetch is done
  wire [1:0]  run      = {run_sr[1][2] && en[1], run_sr[0][2] && en[0]};
  wire [1:0]  tick_raw = run & div_zero;
  wire [1:0]  tick_nxt, near_nxt;       // tick_raw and near in the next clock

  genvar g;
  generate
    for (g = 0; g < 2; g = g + 1) begin : g_div
      wire [15:0] c_int  = clkdiv[24*g+8 +: 16];
      wire [7:0]  c_frac = clkdiv[24*g +: 8];
      wire [8:0]  acc_sum = {1'b0, div_acc[g]} + {1'b0, c_frac};
      // CLKDIV_INT values 0, 1 and 2 all give the minimum period of 2 clocks
      wire [15:0] reload  = ((c_int < 16'd2) ? 16'd1 : (c_int - 16'd1)) + {15'd0, acc_sum[8]};

      wire [2:0]  run_n   = (rs[g] || !en[g]) ? 3'd0 : {run_sr[g][1:0], 1'b1};
      wire        zero_n  = rs[g] || (run[g] ? (!div_zero[g] && div_cnt[g] == 16'd1) : div_zero[g]);
      wire        near_n  = rs[g] || (!run[g] ? near[g] :
                                      div_zero[g] ? (reload <= 16'd2) :
                                      div_cnt[g] == 16'd1 ? (reload == 16'd1) : (div_cnt[g] <= 16'd3));
      assign tick_nxt[g] = run_n[2] && zero_n && enable[g] && !restart[g];
      assign near_nxt[g] = near_n && enable[g] && !restart[g];

      always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
          div_cnt[g]  <= 16'd0;
          div_acc[g]  <= 8'd0;
          div_zero[g] <= 1'b1;
          near[g]     <= 1'b1;
          run_sr[g]   <= 3'd0;
        end else begin
          run_sr[g]   <= run_n;
          div_zero[g] <= zero_n;
          near[g]     <= near_n;
          if (rs[g]) begin
            div_cnt[g] <= 16'd0;
            div_acc[g] <= 8'd0;
          end else if (run[g]) begin
            if (div_zero[g]) begin
              div_cnt[g] <= reload;     // always >= 1
              div_acc[g] <= acc_sum[7:0];
            end else div_cnt[g] <= div_cnt[g] - 16'd1;
          end
        end
      end
    end
  endgenerate

  // It is time for the next machine if it ticks on time, or ticked just now, in
  // our slot. A late instruction sees the pins as they were at its tick.
  reg         tick, fetch;
  wire        late_n = tick_raw[slot_n] && !rs[slot_n];
  wire [31:0] pins_n = late_n ? pins_now : pins_next;
  reg  [31:0] pins_in, pins_rot;        // rotated by IN_BASE
  reg         jpin;                     // the JMP pin
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      late <= 1'b0; tick <= 1'b0; fetch <= 1'b0;
      pins_in <= 32'h0; pins_rot <= 32'h0; jpin <= 1'b0;
    end else begin
      late     <= late_n;
      tick     <= tick_nxt[slot_n] || (late_n && enable[slot_n] && !restart[slot_n]);
      fetch    <= near_nxt[slot_n] && (delay_w[7:1] == 7'd0);
      pins_in  <= pins_n;
      pins_rot <= rotr(pins_n, w_in_base);
      jpin     <= pins_n[w_jmp_pin];
    end
  end

  // fetch: a slot reads the next instruction if the machine may execute it in its
  // next slot. The other slots (period of 3 clocks or more, or delays) are free
  // for the host.
  reg  [31:0] instr_q;
  reg         fpend;
  reg  [2:0]  srcsel;                   // operand of MOV or IN
  wire [7:0]  pc_next;
  // A memory access takes the slot; the machine then skips one tick, in which
  // the word arrives and the next instruction is fetched.
  reg         mem_go, mem_we;
  assign f_req   = fetch || mem_go;
  assign f_we    = mem_we;
  assign f_addr  = mem_go ? y_q[7:0] : pc_next;
  assign f_wdata = isr_q;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      instr_q <= 32'h0; srcsel <= 3'd0;
    end else begin
      instr_q <= fpend ? f_data : 32'h0;
      srcsel  <= (f_data[17:15] == 3'b101) ? f_data[2:0] : f_data[9:7];
    end
  end
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) fpend <= 1'b0;
    else        fpend <= f_req && !f_we;
  end

  // ------------------------------------------------------------------
  // decode
  // ------------------------------------------------------------------
  wire [2:0] op = instr_q[17:15];
  wire [4:0] ds = instr_q[14:10];
  wire       xs = instr_q[20];                 // use line status
  wire       xm = instr_q[21];                 // memory access
  wire [9:0] a  = instr_q[9:0];

  wire [4:0] ss_data  = ds & ((5'd1 << ss_count) - 5'd1);
  wire       ss_en    = (ss_count != 3'd0) && (ss_opt ? ds[ss_count] : 1'b1);

  wire [5:0] push_thr = (push_thresh == 5'd0) ? 6'd32 : {1'b0, push_thresh};
  wire [5:0] nbits    = (a[4:0] == 5'd0) ? 6'd32 : {1'b0, a[4:0]};

  // prepared while the machine waited
  wire [5:0]  w_pull_thr = (w_pull_thresh == 5'd0) ? 6'd32 : {1'b0, w_pull_thresh};
  wire        w_osre     = (osr_cnt_w >= w_pull_thr);
  wire        w_refill   = w_autopull && w_osre;
  reg         osre, refill, x_zero, y_zero, xy_ne, waiting;
  reg  [2:0]  x_z, y_z;                 // low bytes that are zero
  reg  [31:0] osr_msb;                  // the word OUT takes its bits from, next bit in 31
  wire [31:0] w_osr      = w_refill ? w_tx_data : osr_w;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      osre <= 1'b1; refill <= 1'b0; osr_msb <= 32'h0;
      x_zero <= 1'b1; y_zero <= 1'b1; xy_ne <= 1'b0; waiting <= 1'b0;
      x_z <= 3'b111; y_z <= 3'b111;
    end else begin
      osre    <= w_osre;
      refill  <= w_refill;
      osr_msb <= cfg_n[13] ? bitrev(w_osr) : w_osr;       // [13] shift right
      x_zero  <= (x_w == 32'h0);
      y_zero  <= (y_w == 32'h0);
      x_z     <= {x_w[23:16] == 8'd0, x_w[15:8] == 8'd0, x_w[7:0] == 8'd0};
      y_z     <= {y_w[23:16] == 8'd0, y_w[15:8] == 8'd0, y_w[7:0] == 8'd0};
      xy_ne   <= (x_w != y_w);
      waiting <= (delay_w != 8'd0);
    end
  end
  wire [31:0] status_v = tx_empty ? 32'hFFFF_FFFF : 32'h0;

  // line-code engine: status and receive data
  wire [7:0] lst   = {l_stat[7], tx_empty, l_stat[5:0]};
  wire [7:0] lrx_r = {l_rx_data[0], l_rx_data[1], l_rx_data[2], l_rx_data[3],
                      l_rx_data[4], l_rx_data[5], l_rx_data[6], l_rx_data[7]};
  wire [2:0] lrx_sh = 3'd0 - a[2:0];             // 8 - n, n = 1..8
  wire [7:0] lrx_v = in_right ? l_rx_data : (lrx_r >> lrx_sh);
  wire       lrx_short = (l_rx_cnt < {1'b0, a[3:0]});

  // source mux shared by IN and MOV
  reg [31:0] src_v;
  always @(*) begin
    case (srcsel)
      3'd0:    src_v = pins_rot;
      3'd1:    src_v = x_q;
      3'd2:    src_v = y_q;
      3'd4:    src_v = (op == 3'b101) ? {24'h0, lst} : {24'h0, lrx_v};
      3'd5:    src_v = (op == 3'b101) ? status_v : 32'h0;
      3'd6:    src_v = isr_q;
      3'd7:    src_v = osr_q;
      default: src_v = 32'h0;
    endcase
  end

  // ------------------------------------------------------------------
  // shared data rotator for IN / OUT (only one of them runs per cycle).
  // Right rotations reuse the left rotator through bit reversal (free wiring).
  // ------------------------------------------------------------------
  wire        is_in    = (op == 3'b010);
  wire [31:0] m_n      = maskn(nbits);
  wire [31:0] rot_x    = !is_in ? osr_msb : in_right ? bitrev((isr_q & ~m_n) | (src_v & m_n)) : isr_q;
  wire [31:0] rot_y    = rotl(rot_x, nbits[4:0]);           // n = 32 -> identity

  // IN:  right -> ISR >> n with src[n-1:0] entering at the top
  //      left  -> ISR << n with src[n-1:0] entering at the bottom
  wire [31:0] in_res   = in_right ? bitrev(rot_y) : ((rot_y & ~m_n) | (src_v & m_n));
  // OUT: right -> data = OSR[n-1:0],        OSR >>= n
  //      left  -> data = OSR[31:32-n],      OSR <<= n
  wire [31:0] osr_lsb  = bitrev(osr_msb);                   // next bit in 0
  wire [31:0] osr_rest = rot_y & ~m_n;
  wire [31:0] out_data = (out_right ? osr_lsb : rot_y) & m_n;
  wire [31:0] out_sh   = out_right ? bitrev(osr_rest) : osr_rest;

  // ------------------------------------------------------------------
  // execute
  // ------------------------------------------------------------------
  reg [7:0]  pc_n;
  reg [31:0] x_n, y_n, isr_n, osr_n;
  reg [5:0]  isr_cnt_n, osr_cnt_n;
  reg [7:0]  delay_n;
  reg        irqw_n, mcap_n, mskip_n;
  reg        stall, do_jump, ss_go;
  reg [7:0]  jtarget;

  // pin write requested by the instruction itself
  reg        iw_en, iw_dir;
  reg [31:0] iw_data;
  reg [5:0]  iw_cnt;
  reg [4:0]  iw_base;

  // scratch
  reg [31:0] t_shift, t_data, t_osr_sh, t_mov;
  reg [6:0]  t_cnt;
  reg        t_refill, t_cond, t_wv;

  always @(*) begin
    pc_n      = pc_q;
    x_n       = x_q;
    y_n       = y_q;
    isr_n     = isr_q;
    osr_n     = mcap_q ? instr_q : osr_q;
    mcap_n    = 1'b0;
    mskip_n   = mskip_q;
    mem_go    = 1'b0;
    mem_we    = 1'b0;
    isr_cnt_n = isr_cnt_q;
    osr_cnt_n = osr_cnt_q;
    delay_n   = delay_q;
    irqw_n    = irqw_q;
    stall     = 1'b0;
    do_jump   = 1'b0;
    jtarget   = 8'd0;
    l_tx_req  = 1'b0;
    l_tx_kind = 2'd0;
    l_rx_take = 1'b0;
    l_rx_arm  = 1'b0;
    l_cmd     = 1'b0;
    ss_go     = 1'b0;
    iw_en     = 1'b0;
    iw_dir    = 1'b0;
    iw_data   = 32'h0;
    iw_cnt    = 6'd0;
    iw_base   = 5'd0;
    irq_set   = 8'h0;
    irq_clr   = 8'h0;
    tx_pop    = 1'b0;
    rx_push   = 1'b0;
    rx_data   = isr_q;
    t_shift   = 32'h0;
    t_data    = 32'h0;
    t_osr_sh  = 32'h0;
    t_mov     = 32'h0;
    t_cnt     = 7'd0;
    t_refill  = 1'b0;
    t_cond    = 1'b0;
    t_wv      = 1'b0;

    if (tick) begin
      if (mskip_q) begin
        mskip_n = 1'b0;
      end else if (waiting) begin
        delay_n = delay_q - 8'd1;
      end else begin
        ss_go = ss_en;
        case (op)
          // ---------------- JMP cond, addr
          3'b000: begin
            case (a[9:7])
              3'd0: t_cond = 1'b1;
              3'd1: t_cond = x_zero;
              3'd2: begin t_cond = !x_zero; x_n = dec(x_q, x_z); end
              3'd3: t_cond = y_zero;
              3'd4: begin t_cond = !y_zero; y_n = dec(y_q, y_z); end
              3'd5: t_cond = xy_ne;
              3'd6: t_cond = jpin;
              3'd7: t_cond = !osre;
            endcase
            if (xs) begin            // line status condition instead
              t_cond = lst[a[9:7]];
              x_n    = x_q;
              y_n    = y_q;
            end
            do_jump = t_cond;
            jtarget = {instr_q[19:18], a[5:0]};
          end

          // ---------------- WAIT pol, src, index
          3'b001: begin
            case (a[8:7])
              2'd0: t_wv = pins_in[a[4:0]];
              2'd1: t_wv = pins_rot[a[4:0]];
              2'd2: t_wv = irq_in[a[2:0]];
              2'd3: t_wv = jpin;
            endcase
            if (xs) t_wv = lst[a[2:0]];
            if (t_wv != a[9]) stall = 1'b1;
            else if (!xs && a[8:7] == 2'd2 && a[9]) irq_clr[a[2:0]] = 1'b1;
          end

          // ---------------- IN src, n
          3'b010: begin
            if (a[9:7] == 3'd4 && lrx_short) begin
              // fewer than n bits received: wait, unless the frame has ended
              stall = !l_stat[0];
            end else begin
              l_rx_take = (a[9:7] == 3'd4);
              t_shift = in_res;
              t_cnt = {1'b0, isr_cnt_q} + {1'b0, nbits};
              if (autopush && (t_cnt >= {1'b0, push_thr})) begin
                if (rx_full) stall = 1'b1;
                else begin
                  rx_push   = 1'b1;
                  rx_data   = t_shift;
                  isr_n     = 32'h0;
                  isr_cnt_n = 6'd0;
                end
              end else begin
                isr_n     = t_shift;
                isr_cnt_n = sat32(t_cnt);
              end
            end
          end

          // ---------------- OUT dst, n
          3'b011: begin
            t_refill = refill;
            if ((t_refill && tx_empty) || (a[9:7] == 3'd7 && !l_tx_rdy)) stall = 1'b1;
            else begin
              tx_pop   = t_refill;
              t_cnt    = (t_refill ? 7'd0 : {1'b0, osr_cnt_q}) + {1'b0, nbits};
              t_data   = out_data;
              t_osr_sh = out_sh;
              osr_n     = t_osr_sh;
              osr_cnt_n = sat32(t_cnt);
              case (a[9:7])
                3'd0: begin iw_en = 1'b1; iw_data = t_data; iw_cnt = {1'b0, out_count}; iw_base = out_base; end
                3'd1: x_n = t_data;
                3'd2: y_n = t_data;
                3'd4: begin iw_en = 1'b1; iw_dir = 1'b1; iw_data = t_data; iw_cnt = {1'b0, out_count}; iw_base = out_base; end
                3'd5: begin do_jump = 1'b1; jtarget = t_data[7:0]; end
                3'd6: begin isr_n = t_data; isr_cnt_n = nbits; end
                3'd7: l_tx_req = 1'b1;
                default: ;
              endcase
            end
          end

          // ---------------- PUSH / PULL
          3'b100: begin
            if (!a[9]) begin                                 // PUSH
              if (a[8] && (isr_cnt_q < push_thr)) ;           // iffull: nothing
              else if (rx_full) begin
                if (a[7]) stall = 1'b1;
                else begin isr_n = 32'h0; isr_cnt_n = 6'd0; end
              end else begin
                rx_push   = 1'b1;
                rx_data   = isr_q;
                isr_n     = 32'h0;
                isr_cnt_n = 6'd0;
              end
            end else begin                                   // PULL
              if (a[8] && !osre) ;                            // ifempty: nothing
              else if (tx_empty) begin
                if (a[7]) stall = 1'b1;
                else begin osr_n = x_q; osr_cnt_n = 6'd0; end
              end else begin
                tx_pop    = 1'b1;
                osr_n     = tx_data;
                osr_cnt_n = 6'd0;
              end
            end
          end

          // ---------------- MOV dst, op, src
          3'b101: begin
            case (a[6:5])
              2'd1:    t_mov = ~src_v;
              2'd2:    t_mov = bitrev(src_v);
              default: t_mov = src_v;
            endcase
            if (xm) begin                       // memory: address Y[7:0]
              mem_go  = 1'b1;
              mem_we  = a[0];
              mskip_n = 1'b1;
              if (a[1]) y_n = {y_q[31:8], y_q[7:0] + 8'd1};
              if (a[0]) begin isr_n = 32'h0; isr_cnt_n = 6'd0; end      // store ISR
              else      begin mcap_n = 1'b1; osr_cnt_n = 6'd0; end      // load OSR
            end else
            case (a[9:7])
              3'd0: begin iw_en = 1'b1; iw_data = t_mov; iw_cnt = {1'b0, out_count}; iw_base = out_base; end
              3'd1: x_n = t_mov;
              3'd2: y_n = t_mov;
              3'd3: begin iw_en = 1'b1; iw_dir = 1'b1; iw_data = t_mov; iw_cnt = {1'b0, out_count}; iw_base = out_base; end
              3'd5: begin do_jump = 1'b1; jtarget = t_mov[7:0]; end
              3'd6: begin isr_n = t_mov; isr_cnt_n = 6'd0; end
              3'd7: begin osr_n = t_mov; osr_cnt_n = 6'd0; end
              default: ;
            endcase
          end

          // ---------------- IRQ clr, wait, index
          3'b110: begin
            if (a[6]) irq_clr[a[2:0]] = 1'b1;
            else if (a[5]) begin
              if (!irqw_q) begin
                irq_set[a[2:0]] = 1'b1;
                irqw_n = 1'b1;
                stall  = 1'b1;
              end else if (irq_in[a[2:0]]) begin
                stall = 1'b1;
              end else begin
                irqw_n = 1'b0;
              end
            end else irq_set[a[2:0]] = 1'b1;
          end

          // ---------------- SET dst, data(7 bit)
          3'b111: begin
            case (a[9:7])
              3'd0: begin iw_en = 1'b1; iw_data = {25'd0, a[6:0]}; iw_cnt = {3'd0, set_count}; iw_base = set_base; end
              3'd1: x_n = {25'd0, a[6:0]};
              3'd2: y_n = {25'd0, a[6:0]};
              3'd4: begin iw_en = 1'b1; iw_dir = 1'b1; iw_data = {25'd0, a[6:0]}; iw_cnt = {3'd0, set_count}; iw_base = set_base; end
              3'd5: begin l_tx_req = 1'b1; l_tx_kind = 2'd1; stall = !l_tx_rdy; end   // txcode
              3'd6: l_rx_arm = 1'b1;                                                  // rxcode
              3'd7: begin                                                            // line command
                if (a[6]) begin l_tx_req = 1'b1; l_tx_kind = {1'b1, a[5]}; stall = !l_tx_rdy; end
                else l_cmd = 1'b1;
              end
              default: ;
            endcase
          end
        endcase

        if (!stall) begin
          delay_n = instr_q[31:24];
          if (do_jump)                 pc_n = jtarget;
          else if (pc_q == wrap_top)   pc_n = wrap_bottom;
          else                         pc_n = pc_q + 8'd1;
        end else begin
          // a stalled instruction must not have side effects other than side-set
          // (WAIT/IRQ-wait bookkeeping is handled above)
          iw_en   = 1'b0;
          tx_pop  = 1'b0;
          rx_push = 1'b0;
          l_rx_take = 1'b0;
          l_tx_req  = 1'b0;
        end
      end
    end
  end

  assign pc_next  = pc_n;
  assign l_tx_data = osr_lsb;
  assign l_tx_n    = nbits;
  assign l_arg     = a[6:0];

  // ------------------------------------------------------------------
  // pin write requests (side-set has priority over the instruction)
  // ------------------------------------------------------------------
  // Stage 1 holds the request, stage 2 (next clock) moves it to its pins. Both
  // machines use the same rotators. Only pins 0..15 have an output latch and
  // 0..7 a direction, so 16 bits of data are enough.
  reg         q_en, q_dir, q_sgo, q_sdir, q_late, q_who;
  reg  [15:0] q_data;
  reg  [4:0]  q_cnt, q_base, q_sdata, q_sbase;
  reg  [2:0]  q_scnt;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      {q_en, q_dir, q_sgo, q_sdir, q_late, q_who} <= 6'd0;
      q_data <= 16'd0; q_cnt <= 5'd0; q_base <= 5'd0;
      q_sdata <= 5'd0; q_sbase <= 5'd0; q_scnt <= 3'd0;
    end else begin
      q_en    <= iw_en;    q_dir  <= iw_dir;     q_data  <= iw_data[15:0];
      q_cnt   <= iw_cnt[4:0]; q_base <= iw_base;
      q_sgo   <= ss_go;    q_sdir <= ss_pindirs; q_sdata <= ss_data;
      q_scnt  <= ss_count; q_sbase <= ss_base;
      q_late  <= late;     q_who  <= slot;
    end
  end

  wire        unused_bits = &{instr_q[23:22], iw_data[31:16], iw_cnt[5], l_stat[6], start_unused, near,
                              jmp_pin, in_base, autopull, pull_thresh,
                              iw_v[31:16], ss_v[31:16], 1'b0};
  wire [31:0] iw_m  = rotl(maskn({1'b0, q_cnt}), q_base);
  wire [31:0] iw_v  = rotl({16'd0, q_data}, q_base) & iw_m;
  wire [31:0] ss_m  = rotl(maskn({3'd0, q_scnt}), q_sbase);
  wire [31:0] ss_v  = rotl({27'd0, q_sdata}, q_sbase) & ss_m;

  wire [23:0] i_m = {(q_en && q_dir) ? iw_m[7:0] : 8'h0, (q_en && !q_dir) ? iw_m[15:0] : 16'h0};
  wire [23:0] s_m = {(q_sgo && q_sdir) ? ss_m[7:0] : 8'h0, (q_sgo && !q_sdir) ? ss_m[15:0] : 16'h0};
  wire [23:0] r_m = i_m | s_m;
  wire [23:0] r_v = ({iw_v[7:0], iw_v[15:0]} & i_m & ~s_m) | ({ss_v[7:0], ss_v[15:0]} & s_m);

  // A write reaches the pin latch 3 clocks after its tick: one executed on
  // time waits in the hold stage, one executed late goes straight out.
  reg  [23:0] e_val, e_mask, o_val, o_mask;
  reg         e_late, e_who, o_who;
  wire [23:0] late_mask = e_late ? e_mask : 24'h0;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      e_val <= 24'h0; e_mask <= 24'h0; e_late <= 1'b0; e_who <= 1'b0;
      o_val <= 24'h0; o_mask <= 24'h0; o_who <= 1'b0;
    end else begin
      e_val  <= r_v;
      e_mask <= r_m;
      e_late <= q_late;
      e_who  <= q_who;
      o_val  <= e_val;
      o_mask <= e_late ? 24'h0 : e_mask;
      o_who  <= e_who;
    end
  end
  // both can be valid in one clock (never from the same machine): machine 1 wins
  assign pa_val  = o_who ? e_val     : o_val;
  assign pa_mask = o_who ? late_mask : o_mask;
  assign pb_val  = o_who ? o_val     : e_val;
  assign pb_mask = o_who ? o_mask    : late_mask;

  // ------------------------------------------------------------------
  // the ring: this machine's next state goes to the waiting place, and the
  // waiting machine takes its turn
  // ------------------------------------------------------------------
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pc_w      <= 8'd0;
      x_w       <= 32'h0;
      y_w       <= 32'h0;
      isr_w     <= 32'h0;
      osr_w     <= 32'h0;
      isr_cnt_w <= 6'd0;
      osr_cnt_w <= 6'd32;
      delay_w   <= 8'd0;
      irqw_w    <= 1'b0;
      mcap_w    <= 1'b0;
      mskip_w   <= 1'b0;
    end else if (rs[slot]) begin
      pc_w      <= slot ? cfg[2*CW-1 -: 8] : cfg[CW-1 -: 8];
      x_w       <= 32'h0;
      y_w       <= 32'h0;
      isr_w     <= 32'h0;
      osr_w     <= 32'h0;
      isr_cnt_w <= 6'd0;
      osr_cnt_w <= 6'd32;
      delay_w   <= 8'd0;
      irqw_w    <= 1'b0;
      mcap_w    <= 1'b0;
      mskip_w   <= 1'b0;
    end else begin
      pc_w      <= pc_n;
      x_w       <= x_n;
      y_w       <= y_n;
      isr_w     <= isr_n;
      osr_w     <= osr_n;
      isr_cnt_w <= isr_cnt_n;
      osr_cnt_w <= osr_cnt_n;
      delay_w   <= delay_n;
      irqw_w    <= irqw_n;
      mcap_w    <= mcap_n;
      mskip_w   <= mskip_n;
    end
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      pc_q      <= 8'd0;
      x_q       <= 32'h0;
      y_q       <= 32'h0;
      isr_q     <= 32'h0;
      osr_q     <= 32'h0;
      isr_cnt_q <= 6'd0;
      osr_cnt_q <= 6'd32;
      delay_q   <= 8'd0;
      irqw_q    <= 1'b0;
      mcap_q    <= 1'b0;
      mskip_q   <= 1'b0;
    end else if (rs[!slot]) begin
      pc_q      <= slot ? cfg[CW-1 -: 8] : cfg[2*CW-1 -: 8];
      x_q       <= 32'h0;
      y_q       <= 32'h0;
      isr_q     <= 32'h0;
      osr_q     <= 32'h0;
      isr_cnt_q <= 6'd0;
      osr_cnt_q <= 6'd32;
      delay_q   <= 8'd0;
      irqw_q    <= 1'b0;
      mcap_q    <= 1'b0;
      mskip_q   <= 1'b0;
    end else begin
      pc_q      <= pc_w;
      x_q       <= x_w;
      y_q       <= y_w;
      isr_q     <= isr_w;
      osr_q     <= osr_w;
      isr_cnt_q <= isr_cnt_w;
      osr_cnt_q <= osr_cnt_w;
      delay_q   <= delay_w;
      irqw_q    <= irqw_w;
      mcap_q    <= mcap_w;
      mskip_q   <= mskip_w;
    end
  end

`ifdef FORMAL
  wire [158:0] f_now  = {pc_q, x_q, y_q, isr_q, osr_q, isr_cnt_q, osr_cnt_q, delay_q, irqw_q, mcap_q, mskip_q};
  wire [158:0] f_wait = {pc_w, x_w, y_w, isr_w, osr_w, isr_cnt_w, osr_cnt_w, delay_w, irqw_w, mcap_w, mskip_w};
  assign f_m0 = {slot ? f_wait : f_now, div_cnt[0], div_acc[0], div_zero[0], near[0], run_sr[0]};
  assign f_sel = {cfg_q, tx_empty, tx_data, late, en[0], rs[0], tick, fetch, osre, refill, x_zero, y_zero,
                  xy_ne, waiting, x_z, y_z, osr_msb, pins_rot, jpin, srcsel};
  assign f_fetch  = {fpend, instr_q};
  assign f_e      = {e_who, e_late, e_mask, e_val};
  assign f_q      = {q_who, q_late, q_en, q_dir, q_sgo, q_sdir, q_data, q_cnt, q_base, q_sdata, q_sbase, q_scnt, 1'b0};
  assign f_o      = {o_who, o_mask, o_val};
  assign f_pins_d = pins_in;
  assign f_slots  = slot;
`endif

endmodule
