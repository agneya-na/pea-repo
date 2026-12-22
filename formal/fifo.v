// FIFO: every word comes out once, in order (tracked with a symbolic position);
// level, full and empty are consistent. Unbounded (k-induction).
`default_nettype none
module fifo_check (
    input wire clk, input wire clr, input wire push, input wire pop, input wire [3:0] din
);
  (* anyconst *) reg [7:0] k;             // the k-th word pushed ...
  reg         rst_n = 0;
  reg  [7:0]  np = 0, nr = 0;             // words pushed / popped
  reg  [3:0]  want;                       // ... is remembered here
  wire [3:0]  dout;
  wire        empty, full;
  wire [2:0]  level;
  wire [3:0]  ptr;
  wire [15:0] mem;
  always @(posedge clk) rst_n <= 1;

  pe_fifo #(.W(4), .AW(2)) dut (.clk(clk), .rst_n(rst_n), .clr(clr), .push(push), .din(din), .pop(pop),
                               .dout(dout), .empty(empty), .full(full), .level(level),
                               .f_ptr(ptr), .f_mem(mem));
  always @(posedge clk) begin
    if (clr || !rst_n) begin np <= 0; nr <= 0; end
    else begin
      if (push && !full) begin
        np <= np + 1;
        if (np == k) want <= din;
      end
      if (pop && !empty) nr <= nr + 1;
    end
  end
  wire [7:0] diff = np - nr;
  always @(*) if (rst_n) begin
    assume (np != 8'hFF);                 // the counters here do not wrap
    assert (level == diff && level <= 4);
    assert (empty == (level == 0) && full == (level == 4));
    if (pop && !empty && nr == k) assert (dout == want);
    // induction invariants
    assert (nr <= np);
    assert (ptr == {np[1:0], nr[1:0]});
    if (nr <= k && k < np) assert (mem[4*k[1:0] +: 4] == want);
  end
endmodule
