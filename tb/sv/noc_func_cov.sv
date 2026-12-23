`timescale 1ns/1ps
// noc_func_cov.sv — Non-intrusive SystemVerilog Functional Coverage monitor
// Bound to mesh_top in QuestaSim (zero RTL edits required).
// Measures TRUE functional coverage (covergroups / coverpoints / crosses),
// distinct from Questa -cover bcesft structural code coverage.
module noc_func_cov import tile_pkg::*; (
  input logic                                    clk,
  input logic                                    rst_n,
  input logic [TILE_COUNT-1:0]                   core_req_valid,
  input logic [TILE_COUNT-1:0]                   core_req_ready,
  input logic [TILE_COUNT-1:0][1:0]              core_req_type,
  input logic [TILE_COUNT-1:0]                   core_req_is_write,
  input logic [TILE_COUNT-1:0][ADDR_W-1:0]       core_req_addr,
  input logic [TILE_COUNT-1:0]                   core_rsp_valid,
  input logic [TILE_COUNT-1:0]                   core_rsp_hit,
  input logic [TILE_COUNT-1:0]                   core_rsp_ack,
  input logic [TILE_COUNT-1:0]                   mem_rd,
  input logic [TILE_COUNT-1:0]                   mem_wr,
  input logic [TILE_COUNT-1:0]                   mem_ready,
  input logic [TILE_COUNT-1:0][3:0]              mesi_state,
  input logic [TILE_COUNT-1:0][2:0]              dir_state,
  input logic [TILE_COUNT-1:0][TILE_ID_W-1:0]    dir_owner,
  input logic [TILE_COUNT-1:0][TILE_COUNT-1:0]   dir_sharers,
  input logic [TILE_COUNT-1:0]                   dir_valid,
  input logic [TILE_COUNT-1:0]                   rx_oflow,
  input logic [TILE_COUNT-1:0][NUM_VCS-1:0]      len_mismatch
);

`ifndef VERILATOR
  covergroup cg_tile_coh (input int t) @(posedge clk);
    option.per_instance = 1;
    option.name = $sformatf("cg_tile_coh_T%0d", t);

    cp_mesi: coverpoint mesi_state[t] iff (rst_n) {
      bins b_I    = {L1_I};
      bins b_S    = {L1_S};
      bins b_E    = {L1_E};
      bins b_M    = {L1_M};
      bins b_IS_D = {L1_IS_D};
      bins b_IM_D = {L1_IM_D};
      bins b_SM_D = {L1_SM_D};
      bins b_EI_A = {L1_EI_A};
      bins b_MI_A = {L1_MI_A};
    }

    cp_mesi_trans: coverpoint mesi_state[t] iff (rst_n) {
      bins t_I_to_IS  = (L1_I => L1_IS_D);
      bins t_I_to_IM  = (L1_I => L1_IM_D);
      bins t_S_to_SM  = (L1_S => L1_SM_D);
      bins t_IS_to_S  = (L1_IS_D => L1_S);
      bins t_IS_to_E  = (L1_IS_D => L1_E);
      bins t_IM_to_M  = (L1_IM_D => L1_M);
      bins t_SM_to_M  = (L1_SM_D => L1_M);
      bins t_E_to_M   = (L1_E => L1_M);
      bins t_M_to_MI  = (L1_M => L1_MI_A);
      bins t_E_to_EI  = (L1_E => L1_EI_A);
      bins t_M_to_I   = (L1_M => L1_I);
      bins t_S_to_I   = (L1_S => L1_I);
    }

    cp_dir: coverpoint dir_state[t] iff (rst_n) {
      bins b_I        = {DIR_I};
      bins b_S        = {DIR_S};
      bins b_E        = {DIR_E};
      bins b_M        = {DIR_M};
      bins b_MEM_WAIT = {DIR_MEM_WAIT};
      bins b_FWD_WAIT = {DIR_FWD_WAIT};
      bins b_INV_WAIT = {DIR_INV_WAIT};
      bins b_EVICT    = {DIR_EVICT};
    }

    cp_dir_evict_trans: coverpoint dir_state[t] iff (rst_n) {
      bins ev_enter = (DIR_I, DIR_S, DIR_E, DIR_M => DIR_EVICT);
      bins ev_exit  = (DIR_EVICT => DIR_MEM_WAIT);
    }

    cp_req_op: coverpoint core_req_type[t] iff (rst_n && core_req_valid[t] && core_req_ready[t]) {
      bins op_load  = {CORE_LOAD};
      bins op_store = {CORE_STORE};
      bins op_flush = {CORE_FLUSH};
    }

    cp_req_home: coverpoint core_req_addr[t][HOME_HI:HOME_LO] iff (rst_n && core_req_valid[t] && core_req_ready[t]) {
      bins h0 = {2'd0};
      bins h1 = {2'd1};
      bins h2 = {2'd2};
      bins h3 = {2'd3};
    }

    cx_op_x_home: cross cp_req_op, cp_req_home;

    cp_rsp_hit: coverpoint core_rsp_hit[t] iff (rst_n && core_rsp_valid[t] && core_rsp_ack[t]) {
      bins miss = {1'b0};
      bins hit  = {1'b1};
    }

    cp_mem_rd_wr_rdy: coverpoint {mem_rd[t], mem_wr[t], mem_ready[t]} iff (rst_n) {
      bins idle_rdy   = {3'b001};
      bins rd_rdy     = {3'b101};
      bins wr_rdy     = {3'b011};
      bins stalled_0  = {3'b000};
      bins stalled_rd = {3'b100};
      bins stalled_wr = {3'b010};
    }

    cp_sharers_cnt: coverpoint $countones(dir_sharers[t]) iff (rst_n && dir_valid[t]) {
      bins zero  = {0};
      bins one   = {1};
      bins two   = {2};
      bins three = {3};
      bins four  = {4};
    }

    cp_owner: coverpoint dir_owner[t] iff (rst_n && (dir_state[t] == DIR_E || dir_state[t] == DIR_M)) {
      bins own0 = {2'd0};
      bins own1 = {2'd1};
      bins own2 = {2'd2};
      bins own3 = {2'd3};
    }
  endgroup

  cg_tile_coh u_cg0 = new(0);
  cg_tile_coh u_cg1 = new(1);
  cg_tile_coh u_cg2 = new(2);
  cg_tile_coh u_cg3 = new(3);
`endif

  // Silence unused warnings cleanly across simulators
  wire _unused_ok = &{1'b0, clk, rst_n, core_req_valid, core_req_ready,
                      core_req_type, core_req_is_write, core_req_addr,
                      core_rsp_valid, core_rsp_hit, core_rsp_ack,
                      mem_rd, mem_wr, mem_ready, mesi_state, dir_state,
                      dir_owner, dir_sharers, dir_valid, rx_oflow, len_mismatch, 1'b0};
endmodule
