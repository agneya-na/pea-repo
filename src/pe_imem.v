/*
 * PEA - Protocol Emulator Array
 * Instruction memory of one execute unit: a 256 x 32 single-port SRAM shared
 * by its two state machines. Host accesses wait for a clock without a fetch,
 * so loading a program never disturbs a running one. (Only when both machines
 * run at the maximum rate is there no such clock.)
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module pe_imem (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        req,           // the execute unit's fetch
    input  wire [7:0]  addr,
    input  wire        we,            // req stores wdata instead (memory access instruction)
    input  wire [31:0] wdata,
    output wire [31:0] q,             // valid in the clock after a request

    input  wire        h_wr,          // one-clock pulses
    input  wire        h_rd,
    input  wire [7:0]  h_addr,
    input  wire [31:0] h_wdata,
    output reg  [31:0] h_rdata
);
  reg         wpend, rpend, rcap;
  reg  [7:0]  haddr;
  reg  [31:0] hdata;

  wire do_w   = wpend && !req;
  wire do_r   = rpend && !wpend && !req;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wpend   <= 1'b0;
      rpend   <= 1'b0;
      rcap    <= 1'b0;
      haddr   <= 8'd0;
      hdata   <= 32'd0;
      h_rdata <= 32'd0;
    end else begin
      if (h_wr) begin
        wpend <= 1'b1;
        haddr <= h_addr;
        hdata <= h_wdata;
      end else if (do_w) wpend <= 1'b0;
      if (h_rd) begin
        rpend <= 1'b1;
        haddr <= h_addr;
      end else if (do_r) rpend <= 1'b0;
      rcap <= do_r;
      if (rcap) h_rdata <= q;
    end
  end

  RM_IHPSG13_1P_256x32_c2_bm_bist u_sram (
      .A_CLK(clk), .A_MEN(req || do_w || do_r), .A_WEN(do_w || (req && we)), .A_REN((req && !we) || do_r),
      .A_ADDR(req ? addr : haddr),
      .A_DIN(we ? wdata : hdata), .A_BM(32'hFFFF_FFFF), .A_DLY(1'b1), .A_DOUT(q),
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
      .A_BIST_REN(1'b0), .A_BIST_ADDR(8'd0), .A_BIST_DIN(32'd0), .A_BIST_BM(32'd0)
  );
endmodule
