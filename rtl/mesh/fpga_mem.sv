`timescale 1ns/1ps
// fpga_mem.sv — BRAM-backed backing memory per tile (XC7Z020 RAMB36E1 inference)
// Optimization: dedicated unreset always_ff @(posedge clk) for mem array so
// Vivado/Yosys infer Block RAM cleanly while preserving 1-cycle clean zero fill.
`ifndef FPGA_MEM_SV
`define FPGA_MEM_SV

module fpga_mem import tile_pkg::*; #(
  parameter int MEM_LINES = 256
) (
  input  logic                 clk,
  input  logic                 rst_n,
  input  logic                 mem_rd,
  input  logic                 mem_wr,
  input  logic [ADDR_W-1:0]    mem_addr,
  input  logic [LINE_BITS-1:0] mem_wdata,
  output logic [LINE_BITS-1:0] mem_rdata,
  output logic                 mem_ready
);

  localparam int IDX_W = $clog2(MEM_LINES);
  localparam logic [ADDR_W-1:0] WINDOW_END = 32'(64 * MEM_LINES);

  (* ram_style = "block" *)
  logic [LINE_BITS-1:0] mem [0:MEM_LINES-1];
  logic [MEM_LINES-1:0] written;
  logic [IDX_W-1:0]     idx;
  logic [LINE_BITS-1:0] mem_rdata_q;
  logic                 in_window;

  assign in_window = (mem_addr < WINDOW_END);
  assign idx       = mem_addr[IDX_W+5:6];
  assign mem_ready = 1'b1;
  assign mem_rdata = mem_rdata_q;

  // Dedicated unreset Block RAM process with synchronous zero-fill
  always_ff @(posedge clk) begin
    if (mem_wr && in_window) mem[idx] <= mem_wdata;
    if (mem_rd) begin
      if (in_window && written[idx]) mem_rdata_q <= mem[idx];
      else                           mem_rdata_q <= '0;
    end
  end

  // Control metadata (async reset safe)
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      written <= '0;
    end else begin
      if (mem_wr && in_window)
        written[idx] <= 1'b1;
    end
  end
endmodule

`endif
