`timescale 1ns/1ps
// router.sv — 2-stage input-buffered 5-port x 4-VC wormhole XY mesh router (V4 XC7Z020 fit + 100 MHz timing)
// Optimizations applied:
//   1. Collapses 4-stage RC/VA/SA/ST + per-VC out_fifo pipeline into 2 stages
//      (Input VC LUTRAM -> Direct Output Switch + Registered Link Stage).
//   2. Push-time route & packet-length metadata capture (in_slot_route, in_slot_is_long,
//      in_slot_len_m1) decouples RAM32M LUTRAM reads from comb_in/comb_arb/link_rem,
//      cutting the 15-level -6.351 ns critical path in half for 100 MHz closure.
//   3. PORT_MASK prunes unused edge ports (e.g., 5->3 ports/tile on 2x2 mesh), cutting
//      ~40% of router LUTs/LUTRAMs and shrinking switch muxes without changing protocol.
`ifndef ROUTER_SV
`define ROUTER_SV

module router import tile_pkg::*; #(
  parameter logic [NUM_PORTS-1:0] PORT_MASK = 5'b11111
) (
  input  logic                                    clk,
  input  logic                                    rst_n,
  input  logic [TILE_ID_W-1:0]                    tile_id,
  // Inputs: 0 = LOCAL, 1 = N, 2 = S, 3 = E, 4 = W
  input  logic [NUM_PORTS-1:0]                    in_valid,
  output logic [NUM_PORTS-1:0]                    in_ready,
  input  logic [NUM_PORTS-1:0][1:0]               in_vc,
  input  logic [NUM_PORTS-1:0][FLIT_W-1:0]        in_flit,
  output logic [NUM_PORTS-1:0][NUM_VCS-1:0]       in_credit_ret,
  // Outputs: 0 = LOCAL, 1 = N, 2 = S, 3 = E, 4 = W
  output logic [NUM_PORTS-1:0]                    out_valid,
  input  logic [NUM_PORTS-1:0]                    out_ready,
  output logic [NUM_PORTS-1:0][FLIT_W-1:0]        out_flit,
  output logic [NUM_PORTS-1:0][1:0]               out_vc,
  output logic [NUM_PORTS-1:0][NUM_VCS-1:0][CREDIT_W-1:0] out_credit
`ifdef FORMAL_ROUTER
  ,
  output logic [NUM_PORTS-1:0]                    wb_link_act,
  output logic [NUM_PORTS-1:0][1:0]               wb_link_vc,
  output logic [NUM_PORTS-1:0][5:0]               wb_link_rem,
  output logic [NUM_PORTS-1:0]                    wb_out_vld_q,
  output logic [NUM_PORTS-1:0]                    wb_fifo_inv_ok,
  output logic [NUM_PORTS-1:0][NUM_VCS-1:0]       wb_vc_inv_ok,
  output logic [NUM_PORTS-1:0]                    wb_link_inv_ok,
  output logic [NUM_PORTS-1:0][NUM_VCS-1:0]       wb_in_head_exp
`endif
);

  localparam int PTR_W   = $clog2(VC_DEPTH);     // 2
  localparam int CNT_W   = $clog2(VC_DEPTH + 1); // 3
  localparam int ROUTE_W = 3;
  localparam int LEN_W   = 6;
  localparam int VC_W    = $clog2(NUM_VCS);      // 2
  localparam int COORD_W = $clog2(N);            // 1 for 2x2

  // Input VC FIFO metadata arrays (64-bit flits stored in per-VC 4x64 Distributed LUTRAMs)
  logic [PTR_W-1:0]   in_wr    [NUM_PORTS][NUM_VCS];
  logic [PTR_W-1:0]   in_rd    [NUM_PORTS][NUM_VCS];
  logic [CNT_W-1:0]   in_cnt   [NUM_PORTS][NUM_VCS];
  logic [FLIT_W-1:0]  in_head  [NUM_PORTS][NUM_VCS];
  logic [AGE_W-1:0]   age      [NUM_PORTS][NUM_VCS];
  logic [ROUTE_W-1:0] route    [NUM_PORTS][NUM_VCS];
  logic               pkt_vld  [NUM_PORTS][NUM_VCS];
  logic [LEN_W-1:0]   rem      [NUM_PORTS][NUM_VCS];

  // Push-side captured header metadata per VC slot (eliminates LUTRAM read from critical path)
  logic [ROUTE_W-1:0] in_slot_route   [NUM_PORTS][NUM_VCS][VC_DEPTH];
  logic               in_slot_is_long [NUM_PORTS][NUM_VCS][VC_DEPTH];
  logic [LEN_W-1:0]   in_slot_len_m1  [NUM_PORTS][NUM_VCS][VC_DEPTH];

  // Stage-2 registered output link stage + packet-atomic wormhole lock
  logic                out_vld_q   [NUM_PORTS];
  logic [VC_W-1:0]     out_vc_q    [NUM_PORTS];
  logic [FLIT_W-1:0]   out_flit_q  [NUM_PORTS];

  logic [ROUTE_W-1:0]  link_p      [NUM_PORTS];
  logic [VC_W-1:0]     link_vc     [NUM_PORTS];
  logic                link_act    [NUM_PORTS];
  logic [LEN_W-1:0]    link_rem    [NUM_PORTS];
  logic [ROUTE_W-1:0]  sa_rr_p     [NUM_PORTS];

  // Combinational route & switch arbitration signals
  logic                in_push       [NUM_PORTS][NUM_VCS];
  logic                in_pop        [NUM_PORTS][NUM_VCS];
  logic [ROUTE_W-1:0]  push_route    [NUM_PORTS];
  logic                push_is_long  [NUM_PORTS];
  logic [LEN_W-1:0]    push_len_m1   [NUM_PORTS];
  logic [ROUTE_W-1:0]  head_route    [NUM_PORTS][NUM_VCS];
  logic                head_is_long  [NUM_PORTS][NUM_VCS];
  logic [LEN_W-1:0]    head_len_m1   [NUM_PORTS][NUM_VCS];
  logic [ROUTE_W-1:0]  eff_route     [NUM_PORTS][NUM_VCS];
  logic                out_slot_free [NUM_PORTS];
  logic                pick_hit      [NUM_PORTS];
  logic [ROUTE_W-1:0]  pick_p        [NUM_PORTS];
  logic [VC_W-1:0]     pick_v        [NUM_PORTS];
  logic                pick_is_long  [NUM_PORTS];
  logic [LEN_W-1:0]    pick_len_m1   [NUM_PORTS];
  logic [NUM_PORTS-1:0][NUM_VCS-1:0] cr_next;

  logic [COORD_W-1:0] tile_x;
  logic [COORD_W-1:0] tile_y;
  assign tile_x = tile_id[COORD_W +: COORD_W];
  assign tile_y = tile_id[0 +: COORD_W];

  function automatic logic [ROUTE_W-1:0] xy_route(
    input logic [2*COORD_W-1:0] dest,
    input logic [COORD_W-1:0]   tx,
    input logic [COORD_W-1:0]   ty
  );
    logic [COORD_W-1:0] dx;
    logic [COORD_W-1:0] dy;
    begin
      dx = dest[COORD_W +: COORD_W];
      dy = dest[0 +: COORD_W];
      if (dx != tx)      xy_route = (dx > tx) ? PORT_E : PORT_W;
      else if (dy != ty) xy_route = (dy > ty) ? PORT_N : PORT_S;
      else               xy_route = PORT_LOCAL;
    end
  endfunction

  `ifdef FORMAL_ROUTER
  logic               wb_slot_head [NUM_PORTS][NUM_VCS][VC_DEPTH];
  logic [LEN_W-1:0]   wb_slot_len  [NUM_PORTS][NUM_VCS][VC_DEPTH];
  `endif

  // Single-write, single-read Distributed LUTRAMs per active (port, VC) -> Xilinx RAM32M
  for (genvar gp = 0; gp < NUM_PORTS; gp++) begin : g_in_ram
    if (PORT_MASK[gp]) begin : g_p_on
      wire [LEN_W-1:0] push_hlen_w = in_flit[gp][HDR_LEN_HI:HDR_LEN_LO];
      assign push_route[gp]   = xy_route(in_flit[gp][HDR_DEST_LO +: 2*COORD_W], tile_x, tile_y);
      assign push_is_long[gp] = (push_hlen_w > LEN_W'(1));
      assign push_len_m1[gp]  = push_is_long[gp] ? (push_hlen_w - LEN_W'(1)) : LEN_W'(0);

      for (genvar gv = 0; gv < NUM_VCS; gv++) begin : g_in_vc
        (* ram_style = "distributed" *)
        logic [FLIT_W-1:0] mem [0:VC_DEPTH-1];
        always_ff @(posedge clk) begin
          if (in_push[gp][gv]) begin
            mem[in_wr[gp][gv]]             <= in_flit[gp];
            in_slot_route[gp][gv][in_wr[gp][gv]]   <= push_route[gp];
            in_slot_is_long[gp][gv][in_wr[gp][gv]] <= push_is_long[gp];
            in_slot_len_m1[gp][gv][in_wr[gp][gv]]  <= push_len_m1[gp];
          end
        end
        assign in_head[gp][gv] = mem[in_rd[gp][gv]];
  `ifdef FORMAL_ROUTER
        for (genvar gs = 0; gs < VC_DEPTH; gs++) begin : g_wb_slot
          assign wb_slot_head[gp][gv][gs] = mem[gs][HDR_HEAD];
          assign wb_slot_len[gp][gv][gs]  = mem[gs][HDR_LEN_HI:HDR_LEN_LO];
        end
  `endif
      end
    end else begin : g_p_off
      assign push_route[gp]   = '0;
      assign push_is_long[gp] = 1'b0;
      assign push_len_m1[gp]  = '0;
      for (genvar gv = 0; gv < NUM_VCS; gv++) begin : g_in_vc_off
        assign in_head[gp][gv] = '0;
  `ifdef FORMAL_ROUTER
        for (genvar gs = 0; gs < VC_DEPTH; gs++) begin : g_wb_slot_off
          assign wb_slot_head[gp][gv][gs] = 1'b0;
          assign wb_slot_len[gp][gv][gs]  = '0;
        end
  `endif
      end
    end
  end

  for (genvar go = 0; go < NUM_PORTS; go++) begin : g_out
    if (PORT_MASK[go]) begin : g_o_on
      assign out_valid[go] = out_vld_q[go];
      assign out_vc[go]    = out_vc_q[go];
      assign out_flit[go]  = out_flit_q[go];
      for (genvar gv = 0; gv < NUM_VCS; gv++) begin : g_out_cr
        assign out_credit[go][gv] = (out_vld_q[go] && (out_vc_q[go] == gv[VC_W-1:0]))
                                  ? CREDIT_W'(0) : CREDIT_W'(1);
        assign cr_next[go][gv]    = in_pop[go][gv];
      end
    end else begin : g_o_off
      assign out_valid[go] = 1'b0;
      assign out_vc[go]    = '0;
      assign out_flit[go]  = '0;
      for (genvar gv = 0; gv < NUM_VCS; gv++) begin : g_out_cr_off
        assign out_credit[go][gv] = '0;
        assign cr_next[go][gv]    = 1'b0;
      end
    end
  end

  localparam logic [7:0] VC_PRIO_ORD = {2'd0, 2'd1, 2'd3, 2'd2}; // VC_RESP(2) > VC_INV(3) > VC_FWD(1) > VC_REQ(0)

  // Input push & FF-backed head metadata lookup (zero LUTRAM in arbitration path)
  always_comb begin : comb_in
    int p, v;
    for (p = 0; p < NUM_PORTS; p++) begin
      in_ready[p] = 1'b0;
      if (PORT_MASK[p]) begin
        for (v = 0; v < NUM_VCS; v++) begin
          if (in_vc[p] == v[VC_W-1:0]) in_ready[p] = (in_cnt[p][v] != CNT_W'(VC_DEPTH));
        end
        for (v = 0; v < NUM_VCS; v++) begin
          in_push[p][v]      = in_valid[p] && in_ready[p] && (in_vc[p] == v[VC_W-1:0]);
          head_route[p][v]   = in_slot_route[p][v][in_rd[p][v]];
          head_is_long[p][v] = in_slot_is_long[p][v][in_rd[p][v]];
          head_len_m1[p][v]  = in_slot_len_m1[p][v][in_rd[p][v]];
          eff_route[p][v]    = pkt_vld[p][v] ? route[p][v] : head_route[p][v];
        end
      end else begin
        for (v = 0; v < NUM_VCS; v++) begin
          in_push[p][v]      = 1'b0;
          head_route[p][v]   = '0;
          head_is_long[p][v] = 1'b0;
          head_len_m1[p][v]  = '0;
          eff_route[p][v]    = '0;
        end
      end
    end
  end

  // Direct Switch + Wormhole Link Arbitration (VC priority + aging + RR port fairness)
  always_comb begin : comb_arb
    int o, k, j, p, pp, v, best_age;
    logic [VC_W-1:0] best_v;
    logic port_found, vc_found, qual, elig;

    port_found = 1'b0; vc_found = 1'b0; qual = 1'b0; elig = 1'b0;
    o = 0; k = 0; j = 0; p = 0; pp = 0; v = 0; best_v = '0; best_age = 0;

    for (o = 0; o < NUM_PORTS; o++) begin
      out_slot_free[o] = PORT_MASK[o] && (!out_vld_q[o] || out_ready[o]);
      pick_hit[o]      = 1'b0;
      pick_p[o]        = '0;
      pick_v[o]        = '0;
      pick_is_long[o]  = 1'b0;
      pick_len_m1[o]   = '0;

      if (PORT_MASK[o]) begin
        if (link_act[o]) begin
          if (out_slot_free[o] && (in_cnt[link_p[o]][link_vc[o]] != '0)) begin
            pick_hit[o] = 1'b1;
            pick_p[o]   = link_p[o];
            pick_v[o]   = link_vc[o];
          end
        end else if (out_slot_free[o]) begin
          port_found = 1'b0;
          for (k = 0; k < NUM_PORTS; k++) begin
            pp = int'(sa_rr_p[o]) + k;
            if (pp >= NUM_PORTS) pp = pp - NUM_PORTS;

            if (!port_found && PORT_MASK[pp]) begin
              qual = 1'b0;
              for (v = 0; v < NUM_VCS; v++) begin
                if ((in_cnt[pp][v] != '0) && !pkt_vld[pp][v] &&
                    (eff_route[pp][v] == o[ROUTE_W-1:0]) &&
                    (age[pp][v] >= AGE_W'(AGE_THRESH)))
                  qual = 1'b1;
              end

              // Ruling B1: fixed class priority, but the oldest aged VC wins the escape.
              vc_found = 1'b0;
              best_v   = '0;
              best_age = 0;
              for (j = 0; j < NUM_VCS; j++) begin
                v    = int'(VC_PRIO_ORD[2*j +: 2]);
                elig = (in_cnt[pp][v] != '0) && !pkt_vld[pp][v] &&
                       (eff_route[pp][v] == o[ROUTE_W-1:0]);
                if (elig && (!qual || (age[pp][v] >= AGE_W'(AGE_THRESH)))) begin
                  if (!vc_found || (qual && int'(age[pp][v]) > best_age)) begin
                    vc_found = 1'b1;
                    best_v   = v[VC_W-1:0];
                    best_age = int'(age[pp][v]);
                  end
                end
              end

              if (vc_found) begin
                port_found  = 1'b1;
                pick_hit[o] = 1'b1;
                pick_p[o]   = pp[ROUTE_W-1:0];
                pick_v[o]   = best_v;
              end
            end
          end
        end

        pick_is_long[o] = head_is_long[pick_p[o]][pick_v[o]];
        pick_len_m1[o]  = head_len_m1[pick_p[o]][pick_v[o]];
      end
    end

    for (p = 0; p < NUM_PORTS; p++)
      for (v = 0; v < NUM_VCS; v++)
        in_pop[p][v] = 1'b0;

    for (o = 0; o < NUM_PORTS; o++)
      if (PORT_MASK[o] && pick_hit[o])
        in_pop[pick_p[o]][pick_v[o]] = 1'b1;
  end

  // Unreset output flit registers (gated by out_vld_q)
  always_ff @(posedge clk) begin
    for (int o = 0; o < NUM_PORTS; o++) begin
      if (PORT_MASK[o] && pick_hit[o])
        out_flit_q[o] <= in_head[pick_p[o]][pick_v[o]];
    end
  end

  // Sequential control core
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      in_credit_ret <= '0;
      for (int p = 0; p < NUM_PORTS; p++) begin
        sa_rr_p[p]   <= '0;
        link_p[p]    <= '0;
        link_vc[p]   <= '0;
        link_act[p]  <= 1'b0;
        link_rem[p]  <= '0;
        out_vld_q[p] <= 1'b0;
        out_vc_q[p]  <= '0;
        for (int v = 0; v < NUM_VCS; v++) begin
          in_wr[p][v]   <= '0;
          in_rd[p][v]   <= '0;
          in_cnt[p][v]  <= '0;
          age[p][v]     <= '0;
          route[p][v]   <= '0;
          pkt_vld[p][v] <= 1'b0;
          rem[p][v]     <= '0;
        end
      end
    end else begin
      for (int p = 0; p < NUM_PORTS; p++) begin
        if (PORT_MASK[p]) begin
          for (int v = 0; v < NUM_VCS; v++) begin
            if (in_push[p][v]) in_wr[p][v] <= in_wr[p][v] + 2'd1;
            if (in_pop[p][v]) begin
              in_rd[p][v] <= in_rd[p][v] + 2'd1;
              if (pkt_vld[p][v]) begin
                rem[p][v] <= rem[p][v] - LEN_W'(1);
                if (rem[p][v] <= LEN_W'(1)) pkt_vld[p][v] <= 1'b0;
              end else begin
                rem[p][v]     <= head_is_long[p][v] ? head_len_m1[p][v] : LEN_W'(0);
                pkt_vld[p][v] <= head_is_long[p][v];
                route[p][v]   <= eff_route[p][v];
              end
            end

            in_cnt[p][v] <= in_cnt[p][v]
                          + (in_push[p][v] ? CNT_W'(1) : CNT_W'(0))
                          - (in_pop[p][v]  ? CNT_W'(1) : CNT_W'(0));

            if (in_pop[p][v]) begin
              age[p][v] <= '0;
            end else if ((in_cnt[p][v] != '0) || in_push[p][v]) begin
              age[p][v] <= (age[p][v] == AGE_W'(7)) ? age[p][v] : (age[p][v] + 3'd1);
            end else begin
              age[p][v] <= '0;
            end
          end
        end
      end

      for (int o = 0; o < NUM_PORTS; o++) begin
        if (PORT_MASK[o]) begin
          if (pick_hit[o]) begin
            out_vld_q[o] <= 1'b1;
            out_vc_q[o]  <= pick_v[o];
          end else if (out_slot_free[o]) begin
            out_vld_q[o] <= 1'b0;
          end

          if (link_act[o]) begin
            if (pick_hit[o]) begin
              if (link_rem[o] <= LEN_W'(1)) begin
                link_act[o] <= 1'b0;
                link_rem[o] <= '0;
              end else begin
                link_rem[o] <= link_rem[o] - LEN_W'(1);
              end
            end
          end else if (pick_hit[o]) begin
            sa_rr_p[o] <= (pick_p[o] == ROUTE_W'(NUM_PORTS-1)) ? '0 : (pick_p[o] + 3'd1);
            if (pick_is_long[o]) begin
              link_act[o] <= 1'b1;
              link_p[o]   <= pick_p[o];
              link_vc[o]  <= pick_v[o];
              link_rem[o] <= pick_len_m1[o];
            end
          end
        end
      end

      in_credit_ret <= cr_next;
    end
  end

`ifdef FORMAL_ROUTER
  logic [LEN_W-1:0] wr_rem [NUM_PORTS][NUM_VCS];

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      for (int p = 0; p < NUM_PORTS; p++)
        for (int v = 0; v < NUM_VCS; v++)
          wr_rem[p][v] <= '0;
    end else begin
      for (int p = 0; p < NUM_PORTS; p++) begin
        if (PORT_MASK[p]) begin
          for (int v = 0; v < NUM_VCS; v++) begin
            if (in_push[p][v]) begin
              if (wr_rem[p][v] == '0) wr_rem[p][v] <= push_len_m1[p];
              else                    wr_rem[p][v] <= wr_rem[p][v] - LEN_W'(1);
            end
          end
        end
      end
    end
  end

  always_comb begin
    logic ptr_ok, cnt_ok, pkt_ok, slots_ok;
    logic [PTR_W-1:0] idx;
    logic [LEN_W-1:0] exp_rem;

    ptr_ok   = 1'b0;
    cnt_ok   = 1'b0;
    pkt_ok   = 1'b0;
    slots_ok = 1'b0;
    idx      = '0;
    exp_rem  = '0;
    wb_fifo_inv_ok = '0;
    wb_vc_inv_ok   = '0;
    wb_link_inv_ok = '0;

    for (int p = 0; p < NUM_PORTS; p++) begin
      wb_link_act[p]    = link_act[p];
      wb_link_vc[p]     = link_vc[p];
      wb_link_rem[p]    = link_rem[p];
      wb_out_vld_q[p]   = out_vld_q[p];
      wb_fifo_inv_ok[p] = 1'b1;
      for (int v = 0; v < NUM_VCS; v++) begin
        wb_in_head_exp[p][v] = (wr_rem[p][v] == '0);
        if (!PORT_MASK[p]) begin
          wb_vc_inv_ok[p][v] = (in_cnt[p][v] == '0) && (in_wr[p][v] == '0) && (in_rd[p][v] == '0) &&
                               !pkt_vld[p][v] && (rem[p][v] == '0) && (wr_rem[p][v] == '0);
        end else begin
          ptr_ok = ((in_rd[p][v] + in_cnt[p][v][PTR_W-1:0]) == in_wr[p][v]);
          cnt_ok = (in_cnt[p][v] <= CNT_W'(VC_DEPTH));
          pkt_ok = !pkt_vld[p][v]
                 ? (rem[p][v] == '0)
                 : ((rem[p][v] >= LEN_W'(1)) && (rem[p][v] <= LEN_W'(8)) && PORT_MASK[route[p][v]]);
          slots_ok = 1'b1;
          exp_rem  = pkt_vld[p][v] ? rem[p][v] : LEN_W'(0);
          for (int s = 0; s < VC_DEPTH; s++) begin
            if (CNT_W'(s) < in_cnt[p][v]) begin
              idx = in_rd[p][v] + PTR_W'(s);
              if (!PORT_MASK[in_slot_route[p][v][idx]]) slots_ok = 1'b0;
              if (in_slot_len_m1[p][v][idx] != (in_slot_is_long[p][v][idx] ? LEN_W'(8) : LEN_W'(0)))
                slots_ok = 1'b0;
              if (exp_rem == '0) begin
                if (!wb_slot_head[p][v][idx]) slots_ok = 1'b0;
                if (wb_slot_len[p][v][idx] != (in_slot_is_long[p][v][idx] ? LEN_W'(9) : LEN_W'(1)))
                  slots_ok = 1'b0;
                exp_rem = in_slot_len_m1[p][v][idx];
              end else begin
                if (wb_slot_head[p][v][idx]) slots_ok = 1'b0;
                exp_rem = exp_rem - LEN_W'(1);
              end
            end
          end
          if (exp_rem != wr_rem[p][v]) slots_ok = 1'b0;
          wb_vc_inv_ok[p][v] = ptr_ok && cnt_ok && pkt_ok && slots_ok && (wr_rem[p][v] <= LEN_W'(8));
        end
        wb_fifo_inv_ok[p] = wb_fifo_inv_ok[p] & wb_vc_inv_ok[p][v];
      end

      if (!PORT_MASK[p]) begin
        wb_link_inv_ok[p] = !link_act[p] && !out_vld_q[p] && (link_rem[p] == '0);
      end else if (!link_act[p]) begin
        wb_link_inv_ok[p] = (link_rem[p] == '0);
      end else begin
        wb_link_inv_ok[p] = PORT_MASK[link_p[p]] &&
                            (link_rem[p] >= LEN_W'(1)) && (link_rem[p] <= LEN_W'(8)) &&
                            pkt_vld[link_p[p]][link_vc[p]] &&
                            (rem[link_p[p]][link_vc[p]] == link_rem[p]) &&
                            (route[link_p[p]][link_vc[p]] == p[ROUTE_W-1:0]);
      end
    end
  end
`endif

  wire _unused_router = &{1'b0, in_valid, in_vc, in_flit, out_ready, 1'b0};
endmodule

`endif
