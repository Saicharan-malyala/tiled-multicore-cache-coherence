`timescale 1ns/1ps
// l2_bank.sv — 2 KB shared L2 cache bank (8 sets x 4 ways x 64 B)
// XC7Z020 optimization: way_data is stored in an unreset flat 32x512 array
// with synchronous read-first/write ports so Vivado infers Block RAM instead
// of 16,384 slice flip-flops per tile.
`ifndef L2_BANK_SV
`define L2_BANK_SV

module l2_bank import tile_pkg::*; (
  input  logic                      clk,
  input  logic                      rst_n,
  input  logic                      req_valid,
  output logic                      req_ready,
  input  logic [ADDR_W-1:0]         req_addr,
  input  logic                      req_we,
  input  logic                      req_dirty,
  input  logic [LINE_BITS-1:0]      req_wdata,
  output logic                      resp_hit,
  output logic [LINE_BITS-1:0]      resp_rdata,
  output logic                      resp_dirty,
  output logic [L2_ADDR_TAG_W-1:0]  resp_tag,
  output logic [LINE_BITS-1:0]      victim_data,
  output logic                      victim_dirty,
  output logic [L2_ADDR_TAG_W-1:0]  victim_tag,
  output logic [ADDR_W-1:0]          victim_addr,
  output logic                      victim_valid
);
  localparam int WAY_W   = $clog2(L2_WAYS); // 2
  localparam int TAG_W   = L2_ADDR_TAG_W;   // 21
  localparam int SLOT_W  = L2_SET_W + WAY_W; // 5 (32 entries)

  // Valid & PLRU in small FFs; tag & dirty in 4 per-way 8x22 Distributed LUTRAMs
  localparam int L2_META_W = 1 + TAG_W; // {dirty(1), tag(21)}
  logic                 way_valid [L2_SETS][L2_WAYS];
  logic [PLRU_BITS-1:0] plru      [L2_SETS];
  logic [TAG_W-1:0]     way_tag_rd   [L2_WAYS];
  logic                 way_dirty_rd [L2_WAYS];

  // Line data array: NO reset -> Vivado infers BRAM (READ_FIRST single-port)
  (* ram_style = "block" *)
  logic [LINE_BITS-1:0] way_data [0:L2_LINES-1];

  logic [ADDR_W-OFFSET_W-1:0] victim_laddr;
  assign victim_addr = {victim_laddr, {OFFSET_W{1'b0}}};

  logic busy;

  logic [L2_SET_W-1:0] req_set;
  logic [TAG_W-1:0]    req_tag;
  assign req_set = req_addr[L2_SET_HI:L2_SET_LO];
  assign req_tag = {req_addr[ADDR_W-1:HOME_HI+1], req_addr[L1_SET_HI:L1_SET_LO]};

  // Tag compare across 4 ways
  logic             hit;
  logic [WAY_W-1:0] hit_way;
  always_comb begin
    hit     = 1'b0;
    hit_way = '0;
    for (int w = 0; w < L2_WAYS; w++) begin
      if (!hit && way_valid[req_set][w] && (way_tag_rd[w] == req_tag)) begin
        hit     = 1'b1;
        hit_way = WAY_W'(w);
      end
    end
  end

  // Tree-PLRU victim selection
  logic [WAY_W-1:0] plru_victim;
  always_comb begin
    if (plru[req_set][PLRU_BITS-1])
      plru_victim = plru[req_set][0] ? WAY_W'(3) : WAY_W'(2);
    else
      plru_victim = plru[req_set][1] ? WAY_W'(1) : WAY_W'(0);
  end

  function automatic logic [PLRU_BITS-1:0] plru_mru(
    input logic [PLRU_BITS-1:0] cur,
    input logic [WAY_W-1:0]     way
  );
    plru_mru = cur;
    case (way)
      WAY_W'(0): begin plru_mru[PLRU_BITS-1] = 1'b1; plru_mru[1] = 1'b1; end
      WAY_W'(1): begin plru_mru[PLRU_BITS-1] = 1'b1; plru_mru[1] = 1'b0; end
      WAY_W'(2): begin plru_mru[PLRU_BITS-1] = 1'b0; plru_mru[0] = 1'b1; end
      default:   begin plru_mru[PLRU_BITS-1] = 1'b0; plru_mru[0] = 1'b0; end
    endcase
  endfunction

  logic             found_free;
  logic [WAY_W-1:0] wr_way;
  logic             wr_evict;
  always_comb begin
    found_free = 1'b0;
    wr_way     = '0;
    wr_evict   = 1'b0;
    if (hit) begin
      wr_way = hit_way;
    end else begin
      for (int w = 0; w < L2_WAYS; w++) begin
        if (!found_free && !way_valid[req_set][w]) begin
          wr_way     = WAY_W'(w);
          found_free = 1'b1;
        end
      end
      if (!found_free) begin
        wr_way   = plru_victim;
        wr_evict = 1'b1;
      end
    end
  end

  wire              accept    = req_valid && req_ready;
  wire [SLOT_W-1:0] wr_slot   = {req_set, wr_way};

  logic [LINE_BITS-1:0] bram_dout_q;

  // 4 per-way 8x22 Distributed LUTRAMs for {dirty, tag}
  generate
    for (genvar gw = 0; gw < L2_WAYS; gw++) begin : g_l2_meta
      (* ram_style = "distributed" *)
      logic [L2_META_W-1:0] way_meta_ram [0:L2_SETS-1];
      always_ff @(posedge clk) begin
        if (accept && req_we && (wr_way == WAY_W'(gw)))
          way_meta_ram[req_set] <= {req_dirty, req_tag};
      end
      assign {way_dirty_rd[gw], way_tag_rd[gw]} = way_meta_ram[req_set];
    end
  endgenerate

  // Dedicated single-port synchronous READ_FIRST BRAM process (saves 7 BRAM36/tile + removes address mux)
  always_ff @(posedge clk) begin
    if (accept) begin
      bram_dout_q <= way_data[wr_slot];
      if (req_we)
        way_data[wr_slot] <= req_wdata;
    end
  end

  // Control & valid/PLRU metadata process with async active-low reset
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      busy         <= 1'b0;
      resp_hit     <= 1'b0;
      resp_dirty   <= 1'b0;
      resp_tag     <= '0;
      victim_dirty <= 1'b0;
      victim_tag   <= '0;
      victim_laddr <= '0;
      victim_valid <= 1'b0;
      for (int s = 0; s < L2_SETS; s++) begin
        plru[s] <= '0;
        for (int w = 0; w < L2_WAYS; w++) begin
          way_valid[s][w] <= 1'b0;
        end
      end
    end else begin
      busy <= 1'b0;
      if (accept) begin
        busy       <= 1'b1;
        resp_hit   <= hit;
        resp_dirty <= hit ? way_dirty_rd[hit_way] : 1'b0;
        resp_tag   <= req_tag;
        if (req_we) begin
          way_valid[req_set][wr_way] <= 1'b1;
          plru[req_set]              <= plru_mru(plru[req_set], wr_way);
          if (wr_evict) begin
            victim_valid <= 1'b1;
            victim_dirty <= way_dirty_rd[wr_way];
            victim_tag   <= way_tag_rd[wr_way];
            // Register only the line-address bits: constant bits inside a
            // registered value are what Synth 8-7137 flags as set/reset.
            victim_laddr <= {way_tag_rd[wr_way][TAG_W-1:L1_SET_W],
                             req_addr[HOME_HI:HOME_LO], req_set,
                             way_tag_rd[wr_way][L1_SET_W-1:0]};
          end else begin
            victim_valid <= 1'b0;
            victim_dirty <= 1'b0;
            victim_tag   <= '0;
          end
        end else begin
          if (hit) plru[req_set] <= plru_mru(plru[req_set], hit_way);
          victim_valid <= 1'b0;
          victim_dirty <= 1'b0;
          victim_tag   <= '0;
        end
      end else begin
        // One-cycle victim pulse: the adapter must consume it before the next
        // bank access changes the address context used to rebuild its address.
        victim_valid <= 1'b0;
      end
    end
  end

  assign resp_rdata  = bram_dout_q;
  assign victim_data = bram_dout_q;
  assign req_ready   = !busy;

  wire _unused_ok = &{1'b0, req_addr[HOME_HI:L2_SET_HI+1], req_addr[L1_SET_LO-1:0], 1'b0};
endmodule

`endif
