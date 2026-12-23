// Two state machines share an execute unit and a memory port. This proves that
// one cannot disturb the other: two copies of the unit get the same inputs for
// machine 0 and unrelated inputs for machine 1 (enable, restart, divider,
// configuration, program, FIFOs). Everything machine 0 does stays identical,
// clock for clock. Unbounded (induction). IRQ flags are inputs here: they are
// the one intended way for the machines to influence each other.
`default_nettype none
module isolation_check (
    input wire clk,
    input wire en0, input wire rs0, input wire [23:0] div0, input wire [75:0] cfg0,
    input wire te0, input wire [31:0] td0, input wire rf0,
    input wire en1a, input wire rs1a, input wire [23:0] div1a, input wire [75:0] cfg1a,
    input wire te1a, input wire [31:0] td1a, input wire rf1a,
    input wire en1b, input wire rs1b, input wire [23:0] div1b, input wire [75:0] cfg1b,
    input wire te1b, input wire [31:0] td1b, input wire rf1b,
    input wire [31:0] fda, input wire [31:0] fdb, input wire [31:0] pinsn, input wire [7:0] irq,
    input wire lra, input wire lrb, input wire [7:0] ld, input wire [4:0] lc, input wire [7:0] ls
);
  reg rst_n = 0, slot = 0, was0 = 0;
  reg [31:0] pins = 0;
  always @(posedge clk) pins <= pinsn;
  always @(posedge clk) begin
    rst_n <= 1;
    slot  <= rst_n ? !slot : 1'b0;
    was0  <= rst_n && !slot;
  end
  wire       fr [0:1], txq [0:1], rt [0:1], ra [0:1], cm [0:1];
  wire [7:0] fa [0:1], is [0:1], ic [0:1];
  wire [23:0] av [0:1], am [0:1], bv [0:1], bm [0:1];
  wire [1:0] tk [0:1], tp [0:1], rp [0:1];
  wire [31:0] tdq [0:1], rxd [0:1];
  wire [5:0] tn [0:1];
  wire [6:0] ar [0:1];
  wire [187:0] m0a, m0b;
  wire [193:0] sa, sb;                    // everything prepared for the machine in this slot
  wire [32:0] fta, ftb;
  wire [49:0] ea, eb;                     // {who, late, mask, value}
  wire [45:0] qa, qb;                     // {who, request}
  wire [48:0] oa, ob;                     // {who, mask, value}
  wire [31:0] pda, pdb;
  wire        sla, slb, fw [0:1];
  wire [31:0] fd [0:1];
  // during machine 0's slot the engine answers both copies alike
  always @(*) if (!slot) assume (lra == lrb);
  // the memory returns the same word for machine 0's fetch
  always @(*) if (was0) assume (fda == fdb);

  pe_pair a (.clk(clk), .rst_n(rst_n), .slot_n(rst_n && !slot), .enable({en1a, en0}), .restart({rs1a, rs0}),
      .clkdiv({div1a, div0}), .cfg({cfg1a, cfg0}), .pcs(), .f_req(fr[0]), .f_addr(fa[0]), .f_we(fw[0]), .f_wdata(fd[0]), .f_data(fda),
      .l_tx_req(txq[0]), .l_tx_kind(tk[0]), .l_tx_data(tdq[0]), .l_tx_n(tn[0]), .l_tx_rdy(lra), .l_rx_take(rt[0]),
      .l_rx_data(ld), .l_rx_cnt(lc), .l_rx_arm(ra[0]), .l_cmd(cm[0]), .l_arg(ar[0]), .l_stat(ls), .pins_now(pins), .pins_next(pinsn),
      .pa_val(av[0]), .pa_mask(am[0]), .pb_val(bv[0]), .pb_mask(bm[0]), .irq_in(irq), .irq_set(is[0]), .irq_clr(ic[0]),
      .tx_empty_v({te1a, te0}), .tx_data_v({td1a, td0}), .tx_pop_v(tp[0]), .rx_full_v({rf1a, rf0}), .rx_push_v(rp[0]), .rx_data_o(rxd[0]),
      .f_m0(m0a), .f_fetch(fta), .f_e(ea), .f_q(qa), .f_o(oa), .f_pins_d(pda), .f_sel(sa), .f_slots(sla));
  pe_pair b (.clk(clk), .rst_n(rst_n), .slot_n(rst_n && !slot), .enable({en1b, en0}), .restart({rs1b, rs0}),
      .clkdiv({div1b, div0}), .cfg({cfg1b, cfg0}), .pcs(), .f_req(fr[1]), .f_addr(fa[1]), .f_we(fw[1]), .f_wdata(fd[1]), .f_data(fdb),
      .l_tx_req(txq[1]), .l_tx_kind(tk[1]), .l_tx_data(tdq[1]), .l_tx_n(tn[1]), .l_tx_rdy(lrb), .l_rx_take(rt[1]),
      .l_rx_data(ld), .l_rx_cnt(lc), .l_rx_arm(ra[1]), .l_cmd(cm[1]), .l_arg(ar[1]), .l_stat(ls), .pins_now(pins), .pins_next(pinsn),
      .pa_val(av[1]), .pa_mask(am[1]), .pb_val(bv[1]), .pb_mask(bm[1]), .irq_in(irq), .irq_set(is[1]), .irq_clr(ic[1]),
      .tx_empty_v({te1b, te0}), .tx_data_v({td1b, td0}), .tx_pop_v(tp[1]), .rx_full_v({rf1b, rf0}), .rx_push_v(rp[1]), .rx_data_o(rxd[1]),
      .f_m0(m0b), .f_fetch(ftb), .f_e(eb), .f_q(qb), .f_o(ob), .f_pins_d(pdb), .f_sel(sb), .f_slots(slb));

  // machine 0's pin writes: "a" always carries machine 0, "b" machine 1
  always @(*) if (rst_n) begin
    assert (am[0] == am[1]);
    assert (((av[0] ^ av[1]) & am[0]) == 0);
    assert (tp[0][0] == tp[1][0] && rp[0][0] == rp[1][0]);
    if (rp[0][0]) assert (rxd[0] == rxd[1]);
    if (!slot) begin
      assert (fr[0] == fr[1] && (!fr[0] || (fa[0] == fa[1] && fw[0] == fw[1])));
      if (fr[0] && fw[0]) assert (fd[0] == fd[1]);
      assert (is[0] == is[1] && ic[0] == ic[1]);
      assert (txq[0] == txq[1] && rt[0] == rt[1] && ra[0] == ra[1] && cm[0] == cm[1]);
      if (txq[0] || cm[0] || ra[0]) assert (tdq[0] == tdq[1] && tn[0] == tn[1] && ar[0] == ar[1] && tk[0] == tk[1]);
    end
    // induction invariants: all state of machine 0, and who owns each stage
    assert (sla == slot && slb == slot);
    assert (m0a == m0b);
    if (!slot) assert (sa == sb && pda == pdb);
    if (was0) assert (fta[32] == ftb[32]);           // fetch pending
    if (!slot) assert (fta[31:0] == ftb[31:0]);      // instruction
    assert (ea[49] == eb[49] && oa[48] == ob[48]);
    assert (qa[45] == qb[45]);
    if (!qa[45]) assert (qa == qb);
    if (!ea[49]) assert (ea == eb);
    if (!oa[48]) assert (oa == ob);
    if (age >= 1) assert (qa[45] == !slot);
    if (age >= 2) assert (ea[49] == slot);
    if (age >= 3) assert (oa[48] == !slot);
  end
  reg [1:0] age = 0;
  always @(posedge clk) if (rst_n && age != 3) age <= age + 1;
endmodule
