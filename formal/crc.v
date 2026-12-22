// CRC unit against the textbook MSB-first register, for every polynomial and
// data stream: the unit's state is its mirror image. Unbounded (k-induction).
`default_nettype none
module crc_check #(parameter W = 16) (
    input wire clk, input wire init, input wire step, input wire din
);
  (* anyconst *) reg [W-1:0] poly;        // MSB-first, top bit left out
  (* anyconst *) reg         ones;
  reg          rst_n = 0, ref_v = 0;
  reg  [W-1:0] r;
  always @(posedge clk) rst_n <= 1;
  reg [31:0] rpoly;
  integer i;
  always @(*) begin
    rpoly = 0;
    for (i = 0; i < W; i = i + 1) rpoly[i] = poly[W-1-i];
  end
  wire [31:0] state;
  wire [5:0]  width;
  wire        bank;
  pe_crc dut (.clk(clk), .rst_n(rst_n), .init(init), .init_bank(1'b0), .step(step), .din(din),
              .poly_a(rpoly), .magic_a(32'd0), .poly_b(8'd0), .magic_b(8'd0), .ones_a(ones), .ones_b(1'b0),
              .width_a(W[5:0]), .width_b(4'd0), .bank(bank), .state(state), .width(width), .ok());
  always @(posedge clk) if (rst_n) begin
    if (init) begin
      ref_v <= 1;
      r     <= {W{ones}};
    end else if (step) r <= (r << 1) ^ ((r[W-1] ^ din) ? poly : {W{1'b0}});
  end
  integer j;
  always @(*) if (rst_n && ref_v) begin
    for (j = 0; j < 32; j = j + 1) assert (state[j] == (j < W ? r[(j < W) ? W-1-j : 0] : 1'b0));
    assert (bank == 0);
  end
endmodule
