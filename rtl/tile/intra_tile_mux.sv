`timescale 1ns/1ps
// intra_tile_mux.sv — 3-source x 4-VC class-priority intra-tile flit switch
// XC7Z020 optimizations applied:
//   1. Continuous directory credit check using (dir_rx_vc_occ[v] + dir_just_pushed[v] < DIR_RXQ_DEPTH).
//   2. Power-of-2 QDEPTH = 32 (RAM32M-aligned) unreset Distributed LUTRAM packing 4-bit push-time
//      route metadata ({is_start, is_long, target_t}) with the 64-bit flit:
//      - Eliminates q_start[3][4][32] (384 reset FFs/tile).
//      - Replaces 12 read-side home_decode/route_of decoders with 3 push-side decoders.
//      - Replaces in-loop 64-bit flit muxes with compact 4-bit index selection + 1 post-loop mux/output.
`ifndef INTRA_TILE_MUX_SV
`define INTRA_TILE_MUX_SV

module intra_tile_mux import tile_pkg::*; #(
  parameter bit [TILE_ID_W-1:0] TILE_ID = '0
) (
  input  logic                  clk,
  input  logic                  rst_n,
  // L1 side
  input  logic                  l1_req_valid,
  input  logic [FLIT_W-1:0]     l1_req_flit,
  output logic                  l1_req_ready,
  output logic                  l1_rsp_valid,
  output logic [FLIT_W-1:0]     l1_rsp_flit,
  input  logic                  l1_rsp_ready,
  // Directory side
  output logic                  dir_req_valid,
  output logic [FLIT_W-1:0]     dir_req_flit,
  input  logic                  dir_req_ready,
  input  logic                  dir_rsp_valid,
  input  logic [FLIT_W-1:0]     dir_rsp_flit,
  output logic                  dir_rsp_ready,
  input  logic [NUM_VCS-1:0][7:0] dir_rx_vc_occ,
  input  logic                  dir_rx_oflow,
  // NIC side
  output logic                  nic_req_valid,
  output logic [FLIT_W-1:0]     nic_req_flit,
  input  logic                  nic_req_ready,
  input  logic                  nic_rsp_valid,
  input  logic [FLIT_W-1:0]     nic_rsp_flit,
  output logic                  nic_rsp_ready,
  // Status
  output logic [NUM_VCS-1:0]    ovf_l1,
  output logic [NUM_VCS-1:0]    ovf_dir,
  output logic [NUM_VCS-1:0]    ovf_nic,
  output logic [NUM_VCS-1:0]    len_mismatch,
  output logic                  rx_oflow
);

  localparam logic [1:0] MSRC_L1  = 2'd0;
  localparam logic [1:0] MSRC_DIR = 2'd1;
  localparam logic [1:0] MSRC_NIC = 2'd2;
  localparam int NSRC          = 3;
  localparam int QDEPTH        = 32; // RAM32M power-of-2 depth
  localparam int QAW           = 5;  // $clog2(32)
  localparam int DIR_RXQ_DEPTH = 4;

  localparam logic [QAW:0] QDEPTH_VAL = (QAW+1)'(QDEPTH);

  logic [QAW-1:0]    q_wr    [NSRC][NUM_VCS];
  logic [QAW-1:0]    q_rd    [NSRC][NUM_VCS];
  logic [QAW:0]      q_cnt   [NSRC][NUM_VCS];

  logic       src_active [NSRC];
  logic [3:0] src_rem    [NSRC];
  logic [1:0] src_lane   [NSRC];

  logic [NUM_VCS-1:0] ovf_l1_q, ovf_dir_q, ovf_nic_q, len_mismatch_q;
  logic [1:0]         rr_src [NUM_VCS];
  logic [NUM_VCS-1:0] dir_pipe_tail;
  logic [NUM_VCS-1:0] dir_credit_ok;
  logic               dir_req_valid_q;
  logic [FLIT_W-1:0]  dir_req_flit_q;

  logic       lock_dir, lock_nic, lock_l1;
  logic [1:0] lock_dir_vc, lock_nic_vc, lock_l1_vc;
  logic [1:0] lock_dir_src, lock_nic_src, lock_l1_src;
  logic [3:0] lock_dir_len, lock_nic_len, lock_l1_len;
  logic [3:0] lock_dir_cnt, lock_nic_cnt, lock_l1_cnt;

  logic               sel_dir_valid, sel_nic_valid, sel_l1_valid;
  logic [1:0]         sel_dir_vc, sel_nic_vc, sel_l1_vc;
  logic [1:0]         sel_dir_src, sel_nic_src, sel_l1_src;
  logic               sel_dir_long, sel_nic_long, sel_l1_long;
  logic [FLIT_W-1:0]  sel_dir_flit, sel_nic_flit, sel_l1_flit;
  logic               sel_dir_finishing;

  wire hdr_l1  = !src_active[MSRC_L1]  && l1_req_flit[HDR_HEAD];
  wire hdr_dir = !src_active[MSRC_DIR] && dir_rsp_flit[HDR_HEAD];
  wire hdr_nic = !src_active[MSRC_NIC] && nic_rsp_flit[HDR_HEAD];

  logic       push_l1, push_dir, push_nic;
  logic       pop_dir, pop_nic, pop_l1;
  logic [1:0] lane_l1, lane_dir, lane_nic;

  typedef enum logic [1:0] { T_DIR = 2'd0, T_NIC = 2'd1, T_L1 = 2'd2 } target_t;

  function automatic msg_type_t msg_of(input logic [3:0] raw);
    msg_of = decode_msg(raw);
  endfunction

  function automatic logic is_dir_msg(input msg_type_t m);
    case (m)
      MSG_GETS, MSG_GETM, MSG_PUTS, MSG_PUTM, MSG_UNBLOCK,
      MSG_INVACK, MSG_DATAFWD, MSG_DMA_WRITE: is_dir_msg = 1'b1;
      default: is_dir_msg = 1'b0;
    endcase
  endfunction

  function automatic logic [1:0] lane_of(input logic [3:0] raw);
    lane_of = msg_to_vc(msg_of(raw));
  endfunction

  function automatic logic len_bad(input logic [3:0] raw_msg, input logic [5:0] raw_len);
    len_bad = (raw_len != msg_to_len(msg_of(raw_msg)));
  endfunction

  function automatic logic [3:0] pkt_len_of(input logic [5:0] hlen);
    pkt_len_of = (hlen == 6'd1) ? 4'd1 : 4'(LINE_PKT_LEN);
  endfunction

  function automatic logic [1:0] next_src(input logic [1:0] s);
    next_src = (s == 2'd2) ? 2'd0 : (s + 2'd1);
  endfunction

  function automatic logic [1:0] rr_idx(input logic [1:0] base, input logic [1:0] step);
    case ({base, step})
      4'b00_00: rr_idx = 2'd0;
      4'b00_01: rr_idx = 2'd1;
      4'b00_10: rr_idx = 2'd2;
      4'b01_00: rr_idx = 2'd1;
      4'b01_01: rr_idx = 2'd2;
      4'b01_10: rr_idx = 2'd0;
      4'b10_00: rr_idx = 2'd2;
      4'b10_01: rr_idx = 2'd0;
      default:  rr_idx = 2'd1;
    endcase
  endfunction

  function automatic logic [1:0] route_of(input logic [3:0] raw_msg, input logic is_local);
    if (!is_local)                     route_of = T_NIC;
    else if (is_dir_msg(msg_of(raw_msg))) route_of = T_DIR;
    else                               route_of = T_L1;
  endfunction

  function automatic logic vc_used(input int s, input int v);
    if (s == int'(MSRC_L1))       vc_used = (v == int'(VC_REQ)) || (v == int'(VC_RESP));
    else if (s == int'(MSRC_DIR)) vc_used = (v != int'(VC_REQ));
    else                          vc_used = 1'b1;
  endfunction

  // Stored 68-bit entry: {is_start[3], is_long[2], target_t[1:0], flit[63:0]}
  logic [FLIT_W-1:0] head_flit  [NSRC][NUM_VCS];
  logic [3:0]        head_meta  [NSRC][NUM_VCS];
  logic              src_push   [NSRC];
  logic [1:0]        src_wr_vc  [NSRC];
  logic [FLIT_W-1:0] src_wr_flit[NSRC];
  logic              src_local  [NSRC];
  logic [3:0]        src_wr_meta[NSRC];

  always_comb begin
    src_push[MSRC_L1]     = push_l1;
    src_wr_vc[MSRC_L1]    = lane_l1;
    src_wr_flit[MSRC_L1]  = l1_req_flit;
    src_push[MSRC_DIR]    = push_dir;
    src_wr_vc[MSRC_DIR]   = lane_dir;
    src_wr_flit[MSRC_DIR] = dir_rsp_flit;
    src_push[MSRC_NIC]    = push_nic;
    src_wr_vc[MSRC_NIC]   = lane_nic;
    src_wr_flit[MSRC_NIC] = nic_rsp_flit;
  end

  generate
    for (genvar s = 0; s < NSRC; s++) begin : g_head
      home_decode #(.TILE_ID(TILE_ID)) u_home (
        .dest_tile (src_wr_flit[s][HDR_DEST_LO +: TILE_ID_W]),
        .is_local  (src_local[s])
      );
      assign src_wr_meta[s] = {
        (!src_active[s] && src_wr_flit[s][HDR_HEAD]),
        (src_wr_flit[s][HDR_LEN_HI:HDR_LEN_LO] != 6'd1),
        route_of(src_wr_flit[s][HDR_MSG_HI:HDR_MSG_LO], src_local[s])
      };
      for (genvar v = 0; v < NUM_VCS; v++) begin : g_head_vc
        if (vc_used(s, v)) begin : g_bank
          (* ram_style = "distributed" *)
          logic [FLIT_W+3:0] q_bank_ram [0:QDEPTH-1];
          always_ff @(posedge clk) begin
            if (src_push[s] && (src_wr_vc[s] == v[1:0]))
              q_bank_ram[q_wr[s][v]] <= {src_wr_meta[s], src_wr_flit[s]};
          end
          assign {head_meta[s][v], head_flit[s][v]} = q_bank_ram[q_rd[s][v]];
        end else begin : g_unused
          assign head_meta[s][v] = 4'd0;
          assign head_flit[s][v] = '0;
        end
      end
    end
  endgenerate

  always_comb begin
    lane_l1  = (!src_active[MSRC_L1]  && l1_req_flit[HDR_HEAD])  ? lane_of(l1_req_flit[HDR_MSG_HI:HDR_MSG_LO])  : src_lane[MSRC_L1];
    lane_dir = (!src_active[MSRC_DIR] && dir_rsp_flit[HDR_HEAD]) ? lane_of(dir_rsp_flit[HDR_MSG_HI:HDR_MSG_LO]) : src_lane[MSRC_DIR];
    lane_nic = (!src_active[MSRC_NIC] && nic_rsp_flit[HDR_HEAD]) ? lane_of(nic_rsp_flit[HDR_MSG_HI:HDR_MSG_LO]) : src_lane[MSRC_NIC];
    push_l1  = l1_req_valid  && (q_cnt[MSRC_L1][lane_l1]   != QDEPTH_VAL);
    push_dir = dir_rsp_valid && (q_cnt[MSRC_DIR][lane_dir] != QDEPTH_VAL);
    push_nic = nic_rsp_valid && (q_cnt[MSRC_NIC][lane_nic] != QDEPTH_VAL);
  end

  assign l1_req_ready  = (q_cnt[MSRC_L1][lane_l1]   != QDEPTH_VAL);
  assign dir_rsp_ready = (q_cnt[MSRC_DIR][lane_dir] != QDEPTH_VAL);
  assign nic_rsp_ready = (q_cnt[MSRC_NIC][lane_nic] != QDEPTH_VAL);

  localparam logic [7:0] VC_PRIO = {VC_REQ, VC_FWD, VC_INV, VC_RESP}; // index 0 = highest: RESP > INV > FWD > REQ

  always_comb begin
    for (int v = 0; v < NUM_VCS; v++)
      dir_credit_ok[v] = ((dir_rx_vc_occ[v] + {7'd0, dir_pipe_tail[v]}) < 8'(DIR_RXQ_DEPTH));
  end

  always_comb begin
    sel_dir_valid = 1'b0; sel_dir_vc = '0; sel_dir_src = MSRC_L1;
    sel_nic_valid = 1'b0; sel_nic_vc = '0; sel_nic_src = MSRC_L1;
    sel_l1_valid  = 1'b0; sel_l1_vc  = '0; sel_l1_src  = MSRC_DIR;

    if (lock_dir) begin
      sel_dir_valid = (q_cnt[lock_dir_src][lock_dir_vc] != '0);
      sel_dir_vc    = lock_dir_vc;
      sel_dir_src   = lock_dir_src;
    end
    if (lock_nic) begin
      sel_nic_valid = (q_cnt[lock_nic_src][lock_nic_vc] != '0);
      sel_nic_vc    = lock_nic_vc;
      sel_nic_src   = lock_nic_src;
    end
    if (lock_l1) begin
      sel_l1_valid = (q_cnt[lock_l1_src][lock_l1_vc] != '0);
      sel_l1_vc    = lock_l1_vc;
      sel_l1_src   = lock_l1_src;
    end

    for (int k = 0; k < NUM_VCS; k++) begin
      logic [1:0] vc;
      vc = VC_PRIO[2*k +: 2];
      for (int i = 0; i < NSRC; i++) begin
        logic [1:0] src;
        logic [1:0] rt;
        src = rr_idx(rr_src[vc], 2'(i));
        rt  = head_meta[src][vc][1:0];
        if (((src != MSRC_L1)  || (vc == VC_REQ || vc == VC_RESP)) &&
            ((src != MSRC_DIR) || (vc != VC_REQ)) &&
            q_cnt[src][vc] != '0 && head_meta[src][vc][3]) begin
          if (rt == T_DIR && (src != MSRC_DIR)) begin
            if (!lock_dir && !sel_dir_valid && dir_credit_ok[vc]) begin
              sel_dir_valid = 1'b1;
              sel_dir_src   = src[1:0];
              sel_dir_vc    = vc[1:0];
            end
          end else if (rt == T_NIC && (src != MSRC_NIC)) begin
            if (!lock_nic && !sel_nic_valid) begin
              sel_nic_valid = 1'b1;
              sel_nic_src   = src[1:0];
              sel_nic_vc    = vc[1:0];
            end
          end else if (rt == T_L1 && (src != MSRC_L1)) begin
            if (!lock_l1 && !sel_l1_valid) begin
              sel_l1_valid = 1'b1;
              sel_l1_src   = src[1:0];
              sel_l1_vc    = vc[1:0];
            end
          end
        end
      end
    end

    // Narrow output muxes per target (pruned to valid source/VC pairs)
    sel_dir_flit = sel_dir_valid
      ? ((sel_dir_src == MSRC_NIC) ? head_flit[MSRC_NIC][sel_dir_vc] : head_flit[MSRC_L1][sel_dir_vc])
      : '0;
    sel_nic_flit = sel_nic_valid
      ? ((sel_nic_src == MSRC_DIR) ? head_flit[MSRC_DIR][sel_nic_vc] : head_flit[MSRC_L1][sel_nic_vc])
      : '0;
    sel_l1_flit  = sel_l1_valid
      ? ((sel_l1_src == MSRC_NIC)  ? head_flit[MSRC_NIC][sel_l1_vc]  : head_flit[MSRC_DIR][sel_l1_vc])
      : '0;
    sel_dir_long = (sel_dir_src == MSRC_NIC) ? head_meta[MSRC_NIC][sel_dir_vc][2] : head_meta[MSRC_L1][sel_dir_vc][2];
    sel_nic_long = (sel_nic_src == MSRC_DIR) ? head_meta[MSRC_DIR][sel_nic_vc][2] : head_meta[MSRC_L1][sel_nic_vc][2];
    sel_l1_long  = (sel_l1_src  == MSRC_NIC) ? head_meta[MSRC_NIC][sel_l1_vc][2]  : head_meta[MSRC_DIR][sel_l1_vc][2];
    sel_dir_finishing = lock_dir ? (lock_dir_cnt + 4'd1 >= lock_dir_len) : !sel_dir_long;
  end

  assign dir_req_valid = dir_req_valid_q;
  assign dir_req_flit  = dir_req_flit_q;
  assign nic_req_valid = sel_nic_valid;
  assign nic_req_flit  = sel_nic_flit;
  assign l1_rsp_valid  = sel_l1_valid;
  assign l1_rsp_flit   = sel_l1_flit;

  assign pop_dir = sel_dir_valid && (!dir_req_valid_q || dir_req_ready);
  assign pop_nic = nic_req_valid && nic_req_ready;
  assign pop_l1  = l1_rsp_valid  && l1_rsp_ready;

  assign ovf_l1       = ovf_l1_q;
  assign ovf_dir      = ovf_dir_q;
  assign ovf_nic      = ovf_nic_q;
  assign len_mismatch = len_mismatch_q;
  assign rx_oflow     = dir_rx_oflow | (|ovf_l1_q) | (|ovf_dir_q) | (|ovf_nic_q);

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      ovf_l1_q <= '0; ovf_dir_q <= '0; ovf_nic_q <= '0; len_mismatch_q <= '0;
      lock_dir <= 1'b0; lock_nic <= 1'b0; lock_l1 <= 1'b0;
      lock_dir_vc <= '0; lock_nic_vc <= '0; lock_l1_vc <= '0;
      lock_dir_src <= '0; lock_nic_src <= '0; lock_l1_src <= '0;
      lock_dir_len <= '0; lock_nic_len <= '0; lock_l1_len <= '0;
      lock_dir_cnt <= '0; lock_nic_cnt <= '0; lock_l1_cnt <= '0;
      dir_pipe_tail   <= '0;
      dir_req_valid_q <= 1'b0;
      dir_req_flit_q  <= '0;
      for (int v = 0; v < NUM_VCS; v++) rr_src[v] <= '0;
      for (int s = 0; s < NSRC; s++) begin
        src_active[s] <= 1'b0;
        src_rem[s]    <= '0;
        src_lane[s]   <= '0;
        for (int v = 0; v < NUM_VCS; v++) begin
          q_wr[s][v]  <= '0;
          q_rd[s][v]  <= '0;
          q_cnt[s][v] <= '0;
        end
      end
    end else begin
      if (l1_req_valid  && !push_l1)  ovf_l1_q[lane_l1]   <= 1'b1;
      if (dir_rsp_valid && !push_dir) ovf_dir_q[lane_dir] <= 1'b1;
      if (nic_rsp_valid && !push_nic) ovf_nic_q[lane_nic] <= 1'b1;
      if (push_l1  && hdr_l1  && len_bad(l1_req_flit[HDR_MSG_HI:HDR_MSG_LO], l1_req_flit[HDR_LEN_HI:HDR_LEN_LO]))
        len_mismatch_q[lane_l1]  <= 1'b1;
      if (push_dir && hdr_dir && len_bad(dir_rsp_flit[HDR_MSG_HI:HDR_MSG_LO], dir_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]))
        len_mismatch_q[lane_dir] <= 1'b1;
      if (push_nic && hdr_nic && len_bad(nic_rsp_flit[HDR_MSG_HI:HDR_MSG_LO], nic_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]))
        len_mismatch_q[lane_nic] <= 1'b1;

      if (push_l1) begin
        if (lane_l1 == VC_REQ || lane_l1 == VC_RESP)
          q_wr[MSRC_L1][lane_l1] <= q_wr[MSRC_L1][lane_l1] + 5'd1;
        if (!src_active[MSRC_L1]) begin
          src_active[MSRC_L1] <= (pkt_len_of(l1_req_flit[HDR_LEN_HI:HDR_LEN_LO]) != 4'd1);
          src_lane[MSRC_L1]   <= lane_l1;
          src_rem[MSRC_L1]    <= pkt_len_of(l1_req_flit[HDR_LEN_HI:HDR_LEN_LO]) - 4'd1;
        end else if (src_rem[MSRC_L1] <= 4'd1) begin
          src_active[MSRC_L1] <= 1'b0;
        end else begin
          src_rem[MSRC_L1] <= src_rem[MSRC_L1] - 4'd1;
        end
      end
      if (push_dir) begin
        if (lane_dir != VC_REQ)
          q_wr[MSRC_DIR][lane_dir] <= q_wr[MSRC_DIR][lane_dir] + 5'd1;
        if (!src_active[MSRC_DIR]) begin
          src_active[MSRC_DIR] <= (pkt_len_of(dir_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]) != 4'd1);
          src_lane[MSRC_DIR]   <= lane_dir;
          src_rem[MSRC_DIR]    <= pkt_len_of(dir_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]) - 4'd1;
        end else if (src_rem[MSRC_DIR] <= 4'd1) begin
          src_active[MSRC_DIR] <= 1'b0;
        end else begin
          src_rem[MSRC_DIR] <= src_rem[MSRC_DIR] - 4'd1;
        end
      end
      if (push_nic) begin
        q_wr[MSRC_NIC][lane_nic] <= q_wr[MSRC_NIC][lane_nic] + 5'd1;
        if (!src_active[MSRC_NIC]) begin
          src_active[MSRC_NIC] <= (pkt_len_of(nic_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]) != 4'd1);
          src_lane[MSRC_NIC]   <= lane_nic;
          src_rem[MSRC_NIC]    <= pkt_len_of(nic_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]) - 4'd1;
        end else if (src_rem[MSRC_NIC] <= 4'd1) begin
          src_active[MSRC_NIC] <= 1'b0;
        end else begin
          src_rem[MSRC_NIC] <= src_rem[MSRC_NIC] - 4'd1;
        end
      end

      for (int v = 0; v < NUM_VCS; v++) begin
        if (vc_used(int'(MSRC_L1), v)) begin
          q_cnt[MSRC_L1][v] <= q_cnt[MSRC_L1][v]
            + ((push_l1  && lane_l1  == v[1:0]) ? 6'd1 : 6'd0)
            - ((pop_dir && sel_dir_src == MSRC_L1 && sel_dir_vc == v[1:0]) ? 6'd1 : 6'd0)
            - ((pop_nic && sel_nic_src == MSRC_L1 && sel_nic_vc == v[1:0]) ? 6'd1 : 6'd0);
        end
        if (vc_used(int'(MSRC_DIR), v)) begin
          q_cnt[MSRC_DIR][v] <= q_cnt[MSRC_DIR][v]
            + ((push_dir && lane_dir == v[1:0]) ? 6'd1 : 6'd0)
            - ((pop_nic && sel_nic_src == MSRC_DIR && sel_nic_vc == v[1:0]) ? 6'd1 : 6'd0)
            - ((pop_l1  && sel_l1_src  == MSRC_DIR && sel_l1_vc  == v[1:0]) ? 6'd1 : 6'd0);
        end
        q_cnt[MSRC_NIC][v] <= q_cnt[MSRC_NIC][v]
          + ((push_nic && lane_nic == v[1:0]) ? 6'd1 : 6'd0)
          - ((pop_dir && sel_dir_src == MSRC_NIC && sel_dir_vc == v[1:0]) ? 6'd1 : 6'd0)
          - ((pop_l1  && sel_l1_src  == MSRC_NIC && sel_l1_vc  == v[1:0]) ? 6'd1 : 6'd0);
      end

      if (pop_dir && sel_dir_src == MSRC_L1 && (sel_dir_vc == VC_REQ || sel_dir_vc == VC_RESP))
        q_rd[MSRC_L1][sel_dir_vc]  <= q_rd[MSRC_L1][sel_dir_vc]  + 5'd1;
      if (pop_nic && sel_nic_src == MSRC_L1 && (sel_nic_vc == VC_REQ || sel_nic_vc == VC_RESP))
        q_rd[MSRC_L1][sel_nic_vc]  <= q_rd[MSRC_L1][sel_nic_vc]  + 5'd1;
      if (pop_nic && sel_nic_src == MSRC_DIR && (sel_nic_vc != VC_REQ))
        q_rd[MSRC_DIR][sel_nic_vc] <= q_rd[MSRC_DIR][sel_nic_vc] + 5'd1;
      if (pop_l1  && sel_l1_src  == MSRC_DIR && (sel_l1_vc  != VC_REQ))
        q_rd[MSRC_DIR][sel_l1_vc]  <= q_rd[MSRC_DIR][sel_l1_vc]  + 5'd1;
      if (pop_dir && sel_dir_src == MSRC_NIC) q_rd[MSRC_NIC][sel_dir_vc] <= q_rd[MSRC_NIC][sel_dir_vc] + 5'd1;
      if (pop_l1  && sel_l1_src  == MSRC_NIC) q_rd[MSRC_NIC][sel_l1_vc]  <= q_rd[MSRC_NIC][sel_l1_vc]  + 5'd1;

      if (pop_dir) begin
        dir_req_valid_q <= 1'b1;
        dir_req_flit_q  <= sel_dir_flit;
        dir_pipe_tail   <= sel_dir_finishing ? (4'd1 << sel_dir_vc) : 4'd0;
        if (lock_dir) begin
          lock_dir_cnt <= lock_dir_cnt + 4'd1;
          if (lock_dir_cnt + 4'd1 >= lock_dir_len) begin
            lock_dir <= 1'b0;
            rr_src[sel_dir_vc] <= next_src(sel_dir_src);
          end
        end else begin
          lock_dir_vc  <= sel_dir_vc;
          lock_dir_src <= sel_dir_src;
          lock_dir_len <= sel_dir_long ? 4'(LINE_PKT_LEN) : 4'd1;
          lock_dir_cnt <= 4'd1;
          lock_dir     <= sel_dir_long;
          if (!sel_dir_long)
            rr_src[sel_dir_vc] <= next_src(sel_dir_src);
        end
      end else if (dir_req_valid_q && dir_req_ready) begin
        dir_req_valid_q <= 1'b0;
        dir_pipe_tail   <= 4'd0;
      end

      if (pop_nic) begin
        if (lock_nic) begin
          lock_nic_cnt <= lock_nic_cnt + 4'd1;
          if (lock_nic_cnt + 4'd1 >= lock_nic_len) begin
            lock_nic <= 1'b0;
            rr_src[sel_nic_vc] <= next_src(sel_nic_src);
          end
        end else begin
          lock_nic_vc  <= sel_nic_vc;
          lock_nic_src <= sel_nic_src;
          lock_nic_len <= sel_nic_long ? 4'(LINE_PKT_LEN) : 4'd1;
          lock_nic_cnt <= 4'd1;
          lock_nic     <= sel_nic_long;
          if (!sel_nic_long)
            rr_src[sel_nic_vc] <= next_src(sel_nic_src);
        end
      end

      if (pop_l1) begin
        if (lock_l1) begin
          lock_l1_cnt <= lock_l1_cnt + 4'd1;
          if (lock_l1_cnt + 4'd1 >= lock_l1_len) begin
            lock_l1 <= 1'b0;
            rr_src[sel_l1_vc] <= next_src(sel_l1_src);
          end
        end else begin
          lock_l1_vc  <= sel_l1_vc;
          lock_l1_src <= sel_l1_src;
          lock_l1_len <= sel_l1_long ? 4'(LINE_PKT_LEN) : 4'd1;
          lock_l1_cnt <= 4'd1;
          lock_l1     <= sel_l1_long;
          if (!sel_l1_long)
            rr_src[sel_l1_vc] <= next_src(sel_l1_src);
        end
      end
    end
  end
endmodule

`endif
