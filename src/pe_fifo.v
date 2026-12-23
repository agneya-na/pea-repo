/*
 * PEA - Protocol Emulator Array
 * Small synchronous FIFO (default 4 x 32 bit), first-word-fall-through.
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module pe_fifo #(
    parameter W = 32,
    parameter AW = 2               // depth = 2**AW
) (
    input  wire          clk,
    input  wire          rst_n,
    input  wire          clr,
    input  wire          push,
    input  wire [W-1:0]  din,
    input  wire          pop,
    output wire [W-1:0]  dout,
    output wire          empty,
    output wire          full,
    output wire [AW:0]   level
`ifdef FORMAL
    , output wire [2*AW-1:0] f_ptr, output wire [W*(1<<AW)-1:0] f_mem   // for formal/fifo.v
`endif
);
  localparam D = 1 << AW;

  reg [W-1:0]  mem [0:D-1];
  reg [AW-1:0] wp, rp;
  reg [AW:0]   cnt;

  wire do_push = push && !full;
  wire do_pop  = pop && !empty;

  assign empty = (cnt == 0);
  assign full  = (cnt == D[AW:0]);
  assign level = cnt;
  assign dout  = mem[rp];

  always @(posedge clk) begin
    if (do_push) mem[wp] <= din;
  end

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      wp  <= 0;
      rp  <= 0;
      cnt <= 0;
    end else if (clr) begin
      wp  <= 0;
      rp  <= 0;
      cnt <= 0;
    end else begin
      if (do_push) wp <= wp + 1'b1;
      if (do_pop)  rp <= rp + 1'b1;
      case ({do_push, do_pop})
        2'b10:   cnt <= cnt + 1'b1;
        2'b01:   cnt <= cnt - 1'b1;
        default: cnt <= cnt;
      endcase
    end
  end

`ifdef FORMAL
  assign f_ptr = {wp, rp};
  genvar fg;
  generate
    for (fg = 0; fg < D; fg = fg + 1) begin : g_f
      assign f_mem[W*fg +: W] = mem[fg];
    end
  endgenerate
`endif

endmodule
