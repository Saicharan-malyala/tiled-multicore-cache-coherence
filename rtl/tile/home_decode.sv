`timescale 1ns/1ps
// home_decode.sv — Intra-tile home tile comparison from header DEST[56 +: TILE_ID_W]
`ifndef HOME_DECODE_SV
`define HOME_DECODE_SV

module home_decode import tile_pkg::*; #(
  parameter bit [TILE_ID_W-1:0] TILE_ID = '0
) (
  input  logic [TILE_ID_W-1:0] dest_tile,
  output logic                 is_local
);
  assign is_local = (dest_tile == TILE_ID);
endmodule

`endif
