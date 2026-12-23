`timescale 1ns/1ps
// l2_ctrl.sv — L2 bank controller + round-robin 3-source arbiter + DTR
// XC7Z020 optimization: per-source 512-bit request data queues stored in
// unreset Distributed LUTRAM (saves 6,144 FFs/tile).
`ifndef L2_CTRL_SV
`define L2_CTRL_SV

module l2_ctrl import tile_pkg::*; #(
  parameter int BANK_LATENCY = 1
) (
  input  logic                        clk,
  input  logic                        rst_n,
  // 1. Local L1 port
  input  logic                        l1_req_valid,
  input  logic [ADDR_W-1:0]           l1_req_addr,
  input  logic                        l1_req_we,
  input  logic                        l1_req_dirty,
  input  logic [LINE_BITS-1:0]        l1_req_wdata,
  output logic                        l1_req_ready,
  output logic                        l1_resp_valid,
  output logic                        l1_resp_hit,
  output logic [LINE_BITS-1:0]        l1_resp_data,
  // 2. Remote (directory) port
  input  logic                        rem_req_valid,
  input  logic [ADDR_W-1:0]           rem_req_addr,
  input  logic                        rem_req_we,
  input  logic                        rem_req_dirty,
  input  logic [LINE_BITS-1:0]        rem_req_wdata,
  output logic                        rem_req_ready,
  output logic                        rem_resp_valid,
  output logic                        rem_resp_hit,
  output logic [LINE_BITS-1:0]        rem_resp_data,
  output logic                        rem_resp_dirty,
  // 3. Memory-tap / adapter install port
  input  logic                        tap_req_valid,
  input  logic [ADDR_W-1:0]           tap_req_addr,
  input  logic                        tap_req_we,
  input  logic                        tap_req_dirty,
  input  logic [LINE_BITS-1:0]        tap_req_wdata,
  output logic                        tap_req_ready,
  // DTR status
  output logic                        dtr_busy,
  output pending_op_t                 dtr_pending_op,
  output logic [ADDR_W-1:0]           dtr_addr,
  input  logic                        dtr_set_valid,
  input  pending_op_t                 dtr_set_op,
  input  logic [ADDR_W-1:0]           dtr_set_addr,
  input  logic                        dtr_clear,
  // Victim info from bank
  output logic                        victim_valid,
  output logic                        victim_dirty,
  output logic [L2_ADDR_TAG_W-1:0]    victim_tag,
  output logic [ADDR_W-1:0]           victim_addr,
  output logic [LINE_BITS-1:0]        victim_data
);
  localparam int ARB_DEPTH = 4;
  localparam int ARB_PTR_W = $clog2(ARB_DEPTH);
  localparam int LAT       = (BANK_LATENCY < 1) ? 1 : BANK_LATENCY;

  typedef enum logic [1:0] {
    ARB_L1  = 2'd0,
    ARB_REM = 2'd1,
    ARB_TAP = 2'd2
  } src_t;

  // L1 depth-4 metadata queue in FFs + 4x512 unreset LUTRAM; REM/TAP use depth-1 staging regs
  logic [ADDR_W-1:0]    l1_q_addr  [ARB_DEPTH];
  logic                 l1_q_we    [ARB_DEPTH];
  logic                 l1_q_dirty [ARB_DEPTH];
  logic [ARB_PTR_W-1:0] l1_q_wr, l1_q_rd;
  logic [ARB_PTR_W:0]   l1_q_cnt;
  (* ram_style = "distributed" *)
  logic [LINE_BITS-1:0] q_wdata_l1 [0:ARB_DEPTH-1];

  logic                 rem_q_vld, rem_q_we, rem_q_dirty;
  logic [ADDR_W-1:0]    rem_q_addr;
  logic [LINE_BITS-1:0] rem_q_wdata;

  logic                 tap_q_vld, tap_q_we, tap_q_dirty;
  logic [ADDR_W-1:0]    tap_q_addr;
  logic [LINE_BITS-1:0] tap_q_wdata;

  logic [1:0] rr_ptr;
  logic [1:0] granted_src;
  logic       grant_valid;

  logic                 bank_req_valid;
  logic [ADDR_W-1:0]    bank_req_addr;
  logic                 bank_req_we;
  logic                 bank_req_dirty;
  logic [LINE_BITS-1:0] bank_req_wdata;
  logic                 bank_req_ready;
  logic                 bank_resp_hit;
  logic [LINE_BITS-1:0] bank_resp_data;
  logic                 bank_resp_dirty;
  logic [L2_ADDR_TAG_W-1:0] bank_resp_tag;

  logic [1:0] rsp_src_d [LAT];
  logic       rsp_v_d   [LAT];

  wire push_l1  = l1_req_valid  && l1_req_ready;
  wire push_rem = rem_req_valid && rem_req_ready;
  wire push_tap = tap_req_valid && tap_req_ready;

  wire bank_accept = bank_req_valid && bank_req_ready;
  wire pop_l1   = bank_accept && (granted_src == ARB_L1);
  wire pop_rem  = bank_accept && (granted_src == ARB_REM);
  wire pop_tap  = bank_accept && (granted_src == ARB_TAP);

  assign l1_req_ready  = (l1_q_cnt != (ARB_PTR_W + 1)'(ARB_DEPTH));
  assign rem_req_ready = !rem_q_vld;
  assign tap_req_ready = !tap_q_vld;

  // Unreset storage writes for 512-bit payloads
  always_ff @(posedge clk) begin
    if (push_l1)  q_wdata_l1[l1_q_wr] <= l1_req_wdata;
    if (push_rem) rem_q_wdata         <= rem_req_wdata;
    if (push_tap) tap_q_wdata         <= tap_req_wdata;
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      l1_q_wr     <= '0;
      l1_q_rd     <= '0;
      l1_q_cnt    <= '0;
      rem_q_vld   <= 1'b0;
      rem_q_addr  <= '0;
      rem_q_we    <= 1'b0;
      rem_q_dirty <= 1'b0;
      tap_q_vld   <= 1'b0;
      tap_q_addr  <= '0;
      tap_q_we    <= 1'b0;
      tap_q_dirty <= 1'b0;
      for (int d = 0; d < ARB_DEPTH; d++) begin
        l1_q_addr[d]  <= '0;
        l1_q_we[d]    <= 1'b0;
        l1_q_dirty[d] <= 1'b0;
      end
    end else begin
      if (push_l1) begin
        l1_q_addr[l1_q_wr]  <= l1_req_addr;
        l1_q_we[l1_q_wr]    <= l1_req_we;
        l1_q_dirty[l1_q_wr] <= l1_req_dirty;
        l1_q_wr             <= l1_q_wr + 1'b1;
      end
      if (pop_l1) l1_q_rd <= l1_q_rd + 1'b1;
      l1_q_cnt <= l1_q_cnt + (push_l1 ? 3'd1 : 3'd0) - (pop_l1 ? 3'd1 : 3'd0);

      if (push_rem) begin
        rem_q_vld   <= 1'b1;
        rem_q_addr  <= rem_req_addr;
        rem_q_we    <= rem_req_we;
        rem_q_dirty <= rem_req_dirty;
      end else if (pop_rem) begin
        rem_q_vld <= 1'b0;
      end

      if (push_tap) begin
        tap_q_vld   <= 1'b1;
        tap_q_addr  <= tap_req_addr;
        tap_q_we    <= tap_req_we;
        tap_q_dirty <= tap_req_dirty;
      end else if (pop_tap) begin
        tap_q_vld <= 1'b0;
      end
    end
  end

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) rr_ptr <= 2'd0;
    else if (bank_accept)
      rr_ptr <= (granted_src == ARB_TAP) ? 2'd0 : (granted_src + 2'd1);
  end

  always_comb begin
    grant_valid = 1'b0;
    granted_src = ARB_L1;
    case (rr_ptr)
      2'd0: begin
        if      (l1_q_cnt != 0) begin grant_valid = 1'b1; granted_src = ARB_L1;  end
        else if (rem_q_vld)     begin grant_valid = 1'b1; granted_src = ARB_REM; end
        else if (tap_q_vld)     begin grant_valid = 1'b1; granted_src = ARB_TAP; end
      end
      2'd1: begin
        if      (rem_q_vld)     begin grant_valid = 1'b1; granted_src = ARB_REM; end
        else if (tap_q_vld)     begin grant_valid = 1'b1; granted_src = ARB_TAP; end
        else if (l1_q_cnt != 0) begin grant_valid = 1'b1; granted_src = ARB_L1;  end
      end
      default: begin
        if      (tap_q_vld)     begin grant_valid = 1'b1; granted_src = ARB_TAP; end
        else if (l1_q_cnt != 0) begin grant_valid = 1'b1; granted_src = ARB_L1;  end
        else if (rem_q_vld)     begin grant_valid = 1'b1; granted_src = ARB_REM; end
      end
    endcase
  end

  always_comb begin
    case (granted_src)
      ARB_TAP: begin
        bank_req_valid = grant_valid;
        bank_req_addr  = tap_q_addr;
        bank_req_we    = tap_q_we;
        bank_req_dirty = tap_q_dirty;
        bank_req_wdata = tap_q_wdata;
      end
      ARB_REM: begin
        bank_req_valid = grant_valid;
        bank_req_addr  = rem_q_addr;
        bank_req_we    = rem_q_we;
        bank_req_dirty = rem_q_dirty;
        bank_req_wdata = rem_q_wdata;
      end
      default: begin
        bank_req_valid = grant_valid;
        bank_req_addr  = l1_q_addr[l1_q_rd];
        bank_req_we    = l1_q_we[l1_q_rd];
        bank_req_dirty = l1_q_dirty[l1_q_rd];
        bank_req_wdata = q_wdata_l1[l1_q_rd];
      end
    endcase
  end

  l2_bank u_bank (
    .clk          (clk),
    .rst_n        (rst_n),
    .req_valid    (bank_req_valid),
    .req_ready    (bank_req_ready),
    .req_addr     (bank_req_addr),
    .req_we       (bank_req_we),
    .req_dirty    (bank_req_dirty),
    .req_wdata    (bank_req_wdata),
    .resp_hit     (bank_resp_hit),
    .resp_rdata   (bank_resp_data),
    .resp_dirty   (bank_resp_dirty),
    .resp_tag     (bank_resp_tag),
    .victim_data  (victim_data),
    .victim_dirty (victim_dirty),
    .victim_tag   (victim_tag),
    .victim_addr  (victim_addr),
    .victim_valid (victim_valid)
  );

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int i = 0; i < LAT; i++) begin
        rsp_src_d[i] <= ARB_L1;
        rsp_v_d[i]   <= 1'b0;
      end
    end else begin
      for (int i = LAT - 1; i > 0; i--) begin
        rsp_src_d[i] <= rsp_src_d[i-1];
        rsp_v_d[i]   <= rsp_v_d[i-1];
      end
      rsp_src_d[0] <= ARB_L1;
      rsp_v_d[0]   <= 1'b0;
      if (bank_accept) begin
        rsp_src_d[0] <= granted_src;
        rsp_v_d[0]   <= 1'b1;
      end
    end
  end

  assign l1_resp_valid  = rsp_v_d[LAT-1] && (rsp_src_d[LAT-1] == ARB_L1);
  assign l1_resp_hit    = l1_resp_valid && bank_resp_hit;
  assign l1_resp_data   = bank_resp_data;
  assign rem_resp_valid = rsp_v_d[LAT-1] && (rsp_src_d[LAT-1] == ARB_REM);
  assign rem_resp_hit   = rem_resp_valid && bank_resp_hit;
  assign rem_resp_data  = bank_resp_data;
  assign rem_resp_dirty = rem_resp_valid ? bank_resp_dirty : 1'b0;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      dtr_busy       <= 1'b0;
      dtr_pending_op <= POP_NONE;
      dtr_addr       <= '0;
    end else begin
      if (dtr_clear) begin
        dtr_busy       <= 1'b0;
        dtr_pending_op <= POP_NONE;
        dtr_addr       <= '0;
      end else if (dtr_set_valid && !dtr_busy) begin
        dtr_busy       <= 1'b1;
        dtr_pending_op <= dtr_set_op;
        dtr_addr       <= dtr_set_addr;
      end
    end
  end

  logic _unused_ok;
  assign _unused_ok = &{1'b0, bank_resp_tag, 1'b0};
endmodule

`endif
