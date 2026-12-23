/*
 * PEA - Protocol Emulator Array
 * Bit-serial CRC, any polynomial up to 32 bits (bank A) plus a second one up
 * to 8 bits (bank B, for protocols with a separate header CRC such as USB).
 *
 * Right-shifting form: the bit that goes on the wire first is state bit 0.
 * MSB-first CRCs use the same hardware with bit-reversed constants.
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module pe_crc (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        init,
    input  wire        init_bank,
    input  wire        step,
    input  wire        din,
    input  wire [31:0] poly_a,
    input  wire [31:0] magic_a,       // state after a good frame incl. its CRC
    input  wire [7:0]  poly_b,
    input  wire [7:0]  magic_b,
    input  wire        ones_a,        // initial value all ones (within the width)
    input  wire        ones_b,
    input  wire [5:0]  width_a,
    input  wire [3:0]  width_b,
    output reg         bank,
    output reg  [31:0] state,
    output wire [5:0]  width,
    output wire        ok
);
  wire [31:0] mask_a = width_a[5] ? 32'hFFFF_FFFF : ((32'd1 << width_a[4:0]) - 32'd1);
  wire [7:0]  mask_b = width_b[3] ? 8'hFF : ((8'd1 << width_b[2:0]) - 8'd1);
  wire [31:0] poly   = bank ? {24'd0, poly_b} : poly_a;

  assign width = bank ? {2'd0, width_b} : width_a;
  assign ok    = (state == (bank ? {24'd0, magic_b} : magic_a));

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bank  <= 1'b0;
      state <= 32'd0;
    end else if (init) begin
      bank  <= init_bank;
      state <= init_bank ? (ones_b ? {24'd0, mask_b} : 32'd0)
                         : (ones_a ? mask_a : 32'd0);
    end else if (step) begin
      state <= {1'b0, state[31:1]} ^ ((state[0] ^ din) ? poly : 32'd0);
    end
  end
endmodule
