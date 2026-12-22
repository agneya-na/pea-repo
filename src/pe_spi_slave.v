/*
 * PEA - Protocol Emulator Array
 * Host interface: SPI slave, mode 0, MSB first, oversampled by clk.
 * SCK must be <= clk/8.
 *
 * Transaction:  CMD  ADDR  DATA...
 *   CMD = 0x02 write, 0x03 read
 *   The address auto-increments after every data byte, except for
 *   "port" addresses (IMEM_DATA and the FIFO ports) which stay put.
 *
 * SPDX-License-Identifier: Apache-2.0
 */
`default_nettype none

module pe_spi_slave (
    input  wire       clk,
    input  wire       rst_n,
    input  wire       sck_pin,
    input  wire       csn_pin,
    input  wire       mosi_pin,
    output wire       miso,

    output reg        wr_en,
    output reg  [7:0] wr_addr,
    output reg  [7:0] wr_data,

    output wire [7:0] rd_addr,     // address whose data is being fetched
    input  wire [7:0] rd_data,     // combinational read data for rd_addr
    output wire       rd_load,     // rd_data is being captured at this clock edge
    output reg        rd_done,     // a read data byte was fully shifted out
    output reg  [7:0] rd_done_addr,
    output wire       idle         // CS inactive
);

  reg [2:0] sck_s;
  reg [1:0] csn_s;
  reg [1:0] mosi_s;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      sck_s  <= 3'b000;
      csn_s  <= 2'b11;
      mosi_s <= 2'b00;
    end else begin
      sck_s  <= {sck_s[1:0], sck_pin};
      csn_s  <= {csn_s[0], csn_pin};
      mosi_s <= {mosi_s[0], mosi_pin};
    end
  end

  wire cs_act = !csn_s[1];
  wire sck_r  = (sck_s[2:1] == 2'b01);
  wire sck_f  = (sck_s[2:1] == 2'b10);
  assign idle = !cs_act;

  reg [2:0] bitc;
  reg [6:0] in_sh;
  reg [7:0] out_sh;
  (* fsm_encoding = "none" *) reg [1:0] phase;      // 0 cmd, 1 addr, 2 data
  reg       is_read;
  reg [7:0] addr;
  (* fsm_encoding = "none" *) reg [1:0] load_pend;     // 2 -> 1 -> capture (lets rd_done side effects settle)

  assign miso    = out_sh[7];
  assign rd_addr = addr;
  assign rd_load = cs_act && (load_pend == 2'd1);

  wire [7:0] byte_in = {in_sh, mosi_s[1]};
  wire       is_port = (addr == 8'h09) || (addr == 8'h16) || (addr == 8'h1E) || (addr[7:2] == 6'b000100);
  wire [7:0] addr_nx = is_port ? addr : addr + 8'd1;

  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      bitc      <= 3'd0;
      in_sh     <= 7'd0;
      out_sh    <= 8'd0;
      phase     <= 2'd0;
      is_read   <= 1'b0;
      addr      <= 8'd0;
      load_pend <= 2'd0;
      wr_en     <= 1'b0;
      wr_addr   <= 8'd0;
      wr_data   <= 8'd0;
      rd_done   <= 1'b0;
      rd_done_addr <= 8'd0;
    end else begin
      wr_en   <= 1'b0;
      rd_done <= 1'b0;

      if (!cs_act) begin
        bitc      <= 3'd0;
        phase     <= 2'd0;
        out_sh    <= 8'd0;
        load_pend <= 2'd0;
      end else begin
        if (load_pend == 2'd1) begin
          out_sh    <= rd_data;
          load_pend <= 2'd0;
        end else if (load_pend == 2'd2) begin
          load_pend <= 2'd1;
        end else if (sck_f && bitc != 3'd0) begin
          out_sh <= {out_sh[6:0], 1'b0};
        end

        if (sck_r) begin
          in_sh <= byte_in[6:0];
          bitc  <= bitc + 3'd1;
          if (bitc == 3'd7) begin
            case (phase)
              2'd0: begin
                is_read <= (byte_in == 8'h03);
                phase   <= 2'd1;
              end
              2'd1: begin
                addr  <= byte_in;
                phase <= 2'd2;
                if (is_read) load_pend <= 2'd2;
              end
              default: begin
                if (is_read) begin
                  rd_done      <= 1'b1;
                  rd_done_addr <= addr;
                  load_pend    <= 2'd2;
                end else begin
                  wr_en   <= 1'b1;
                  wr_addr <= addr;
                  wr_data <= byte_in;
                end
                addr <= addr_nx;
              end
            endcase
          end
        end
      end
    end
  end

endmodule
