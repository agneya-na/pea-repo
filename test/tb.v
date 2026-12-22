`default_nettype none
`timescale 1ns / 1ps

/* This testbench just instantiates the module and makes some convenient wires
   that can be driven / tested by the cocotb test.py.
*/
module tb ();

  initial begin
    $dumpfile("tb.fst");
`ifdef GL_TEST
    $dumpvars(1, tb);    // pins only: all nets of the netlist would take hours
`else
    $dumpvars(0, tb);
`endif
    #1;
  end

  reg clk;
  reg rst_n;
  reg ena;
  reg  [7:0] ui_in;
  wire [7:0] uio_in;
  wire [7:0] uo_out;
  wire [7:0] uio_out;
  wire [7:0] uio_oe;

  // testbench side of the bidirectional pins
  reg  [7:0] tb_uio;       // value driven by external devices (push-pull)
  reg  [7:0] od_mask;      // 1 = open-drain line with pull-up
  reg  [7:0] od_low;       // external device pulls the open-drain line low

  genvar i;
  generate
    for (i = 0; i < 8; i = i + 1) begin : g_uio
      assign uio_in[i] = od_mask[i] ? ~((uio_oe[i] & ~uio_out[i]) | od_low[i])
                                    : (uio_oe[i] ? uio_out[i] : tb_uio[i]);
    end
  endgenerate

  tt_um_pea_protocol_emulator user_project (
      .ui_in  (ui_in),
      .uo_out (uo_out),
      .uio_in (uio_in),
      .uio_out(uio_out),
      .uio_oe (uio_oe),
      .ena    (ena),
      .clk    (clk),
      .rst_n  (rst_n)
  );

endmodule
