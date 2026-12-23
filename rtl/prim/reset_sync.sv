`timescale 1ns/1ps
// reset_sync.sv — Async-assert, 2-FF synchronous-release reset synchronizer
// Supports active-HIGH external button (ZedBoard BTNC P16) -> internal active-LOW rst_n
`ifndef RESET_SYNC_SV
`define RESET_SYNC_SV

module reset_sync #(
  parameter bit ACTIVE_HIGH = 1'b1
) (
  input  logic clk,
  input  logic rst_ext,
  output logic rst_n
);
  wire async_rst_n = ACTIVE_HIGH ? ~rst_ext : rst_ext;

  (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "NO" *)
  logic rst_sync_meta;
  (* ASYNC_REG = "TRUE", SHREG_EXTRACT = "NO" *)
  logic rst_sync_q;

  always_ff @(posedge clk or negedge async_rst_n) begin
    if (!async_rst_n) begin
      rst_sync_meta <= 1'b0;
      rst_sync_q    <= 1'b0;
    end else begin
      rst_sync_meta <= 1'b1;
      rst_sync_q    <= rst_sync_meta;
    end
  end

  assign rst_n = rst_sync_q;
endmodule

`endif
