`timescale 1ns/1ps
// mesh_top.sv — 2x2 Cache-Coherent Mesh NoC Top (4 CPU tiles on N/S/E/W XY grid)
`ifndef MESH_TOP_SV
`define MESH_TOP_SV

module mesh_top import tile_pkg::*; #(
  parameter logic                  DMA_EN    = 1'b0,
  parameter logic [TILE_COUNT-1:0] L1_ACTIVE = {TILE_COUNT{1'b1}}
) (
  input  logic                                    clk,
  input  logic                                    rst_n,
  // 4 Tile Core Ports
  input  logic [TILE_COUNT-1:0]                   core_req_valid,
  output logic [TILE_COUNT-1:0]                   core_req_ready,
  input  logic [TILE_COUNT-1:0][1:0]              core_req_type,
  input  logic [TILE_COUNT-1:0]                   core_req_is_write,
  input  logic [TILE_COUNT-1:0][ADDR_W-1:0]      core_req_addr,
  input  logic [TILE_COUNT-1:0][LINE_BITS-1:0]   core_req_wdata,
  input  logic [TILE_COUNT-1:0]                   core_evict_valid,
  output logic [TILE_COUNT-1:0]                   core_rsp_valid,
  output logic [TILE_COUNT-1:0][LINE_BITS-1:0]   core_rsp_rdata,
  output logic [TILE_COUNT-1:0]                   core_rsp_hit,
  output logic [TILE_COUNT-1:0]                   core_rsp_ack,
  // 4 Backing Memory Channels
  output logic [TILE_COUNT-1:0]                   mem_rd,
  output logic [TILE_COUNT-1:0]                   mem_wr,
  output logic [TILE_COUNT-1:0][ADDR_W-1:0]      mem_addr,
  output logic [TILE_COUNT-1:0][LINE_BITS-1:0]   mem_wdata,
  input  logic [TILE_COUNT-1:0][LINE_BITS-1:0]   mem_rdata,
  input  logic [TILE_COUNT-1:0]                   mem_ready,
  // Observability
  output logic [TILE_COUNT-1:0][NUM_VCS-1:0]      ovf_l1,
  output logic [TILE_COUNT-1:0][NUM_VCS-1:0]      ovf_dir,
  output logic [TILE_COUNT-1:0][NUM_VCS-1:0]      ovf_nic,
  output logic [TILE_COUNT-1:0][NUM_VCS-1:0]      len_mismatch,
  output logic [TILE_COUNT-1:0]                   rx_oflow,
  output logic [TILE_COUNT-1:0]                   nic_len_mismatch,
  output logic [TILE_COUNT-1:0]                   nic_vc_mismatch,
  output logic [TILE_COUNT-1:0][NUM_VCS-1:0][CREDIT_W-1:0] nic_credit,
  output logic [TILE_COUNT-1:0][NUM_PORTS-1:0][NUM_VCS-1:0][CREDIT_W-1:0] router_credit,
  output logic [TILE_COUNT-1:0][3:0]              mesi_state,
  output logic [TILE_COUNT-1:0][2:0]              dir_state,
  output logic [TILE_COUNT-1:0][TILE_ID_W-1:0]    dir_owner,
  output logic [TILE_COUNT-1:0][TILE_COUNT-1:0]   dir_sharers,
  output logic [TILE_COUNT-1:0]                   dir_valid,
  output logic [TILE_COUNT-1:0][3:0][NUM_VCS-1:0] mesh_in_credit_ret
);

  function automatic int peer_of(input int t, input int p);
    int x, y;
    begin
      x = t / N;
      y = t % N;
      case (p)
        0: peer_of = (y + 1 < N) ? (x * N + (y + 1)) : -1; // N (+Y)
        1: peer_of = (y > 0)     ? (x * N + (y - 1)) : -1; // S (-Y)
        2: peer_of = (x + 1 < N) ? ((x + 1) * N + y) : -1; // E (+X)
        3: peer_of = (x > 0)     ? ((x - 1) * N + y) : -1; // W (-X)
        default: peer_of = -1;
      endcase
    end
  endfunction

  function automatic int opp_of(input int p);
    case (p)
      0: opp_of = 1;
      1: opp_of = 0;
      2: opp_of = 3;
      3: opp_of = 2;
      default: opp_of = 0;
    endcase
  endfunction

  logic              l_in_valid  [TILE_COUNT][4];
  logic [1:0]        l_in_vc     [TILE_COUNT][4];
  logic [FLIT_W-1:0] l_in_flit   [TILE_COUNT][4];
  logic              l_out_valid [TILE_COUNT][4];
  logic [FLIT_W-1:0] l_out_flit  [TILE_COUNT][4];
  logic [1:0]        l_out_vc    [TILE_COUNT][4];
  logic              l_out_ready [TILE_COUNT][4];

  logic [3:0]              t_in_valid  [TILE_COUNT];
  logic [3:0][1:0]         t_in_vc     [TILE_COUNT];
  logic [3:0][FLIT_W-1:0]  t_in_flit   [TILE_COUNT];
  logic [3:0]              t_in_ready  [TILE_COUNT];
  logic [3:0][NUM_VCS-1:0] t_in_cr     [TILE_COUNT];
  logic [3:0]              t_out_valid [TILE_COUNT];
  logic [3:0][FLIT_W-1:0]  t_out_flit  [TILE_COUNT];
  logic [3:0][1:0]         t_out_vc    [TILE_COUNT];
  logic [3:0]              t_out_ready [TILE_COUNT];

  for (genvar t = 0; t < TILE_COUNT; t++) begin : g_link
    for (genvar p = 0; p < 4; p++) begin : g_port
      localparam int PEER   = peer_of(t, p);
      localparam int FACING = opp_of(p);
      if (PEER < 0) begin : g_off
        assign l_in_valid[t][p]  = 1'b0;
        assign l_in_vc[t][p]     = '0;
        assign l_in_flit[t][p]   = '0;
        assign l_out_ready[t][p] = 1'b0;
      end else begin : g_on
        assign l_in_valid[t][p]  = l_out_valid[PEER][FACING];
        assign l_in_vc[t][p]     = l_out_vc[PEER][FACING];
        assign l_in_flit[t][p]   = l_out_flit[PEER][FACING];
        assign l_out_ready[t][p] = t_in_ready[PEER][FACING];
      end
    end
  end

  for (genvar t = 0; t < TILE_COUNT; t++) begin : g_pack
    assign t_in_valid[t]  = {l_in_valid[t][3], l_in_valid[t][2], l_in_valid[t][1], l_in_valid[t][0]};
    assign t_in_vc[t]     = {l_in_vc[t][3], l_in_vc[t][2], l_in_vc[t][1], l_in_vc[t][0]};
    assign t_in_flit[t]   = {l_in_flit[t][3], l_in_flit[t][2], l_in_flit[t][1], l_in_flit[t][0]};
    assign t_out_ready[t] = {l_out_ready[t][3], l_out_ready[t][2], l_out_ready[t][1], l_out_ready[t][0]};
  end

  for (genvar t = 0; t < TILE_COUNT; t++) begin : g_unpack
    for (genvar p = 0; p < 4; p++) begin : g_p
      assign l_out_valid[t][p] = t_out_valid[t][p];
      assign l_out_flit[t][p]  = t_out_flit[t][p];
      assign l_out_vc[t][p]    = t_out_vc[t][p];
    end
  end

  for (genvar t = 0; t < TILE_COUNT; t++) begin : g_tile
    localparam int TID_I = t;
    localparam logic [NUM_PORTS-1:0] TILE_PORT_MASK = {
      (peer_of(t, 3) >= 0),
      (peer_of(t, 2) >= 0),
      (peer_of(t, 1) >= 0),
      (peer_of(t, 0) >= 0),
      1'b1
    };
    cpu_tile #(
      .TILE_ID   (TID_I[TILE_ID_W-1:0]),
      .PORT_MASK (TILE_PORT_MASK),
      .CORE_EN   (L1_ACTIVE[t])
    ) u_cpu_tile (
      .clk                (clk),
      .rst_n              (rst_n),
      .core_req_valid     (core_req_valid[t]),
      .core_req_ready     (core_req_ready[t]),
      .core_req_type      (decode_core_req(core_req_type[t])),
      .core_req_is_write  (core_req_is_write[t]),
      .core_req_addr      (core_req_addr[t]),
      .core_req_wdata     (core_req_wdata[t]),
      .core_evict_valid   (core_evict_valid[t]),
      .core_rsp_valid     (core_rsp_valid[t]),
      .core_rsp_rdata     (core_rsp_rdata[t]),
      .core_rsp_hit       (core_rsp_hit[t]),
      .core_rsp_ack       (core_rsp_ack[t]),
      .mesh_in_valid      (t_in_valid[t]),
      .mesh_in_ready      (t_in_ready[t]),
      .mesh_in_vc         (t_in_vc[t]),
      .mesh_in_flit       (t_in_flit[t]),
      .mesh_in_credit_ret (t_in_cr[t]),
      .mesh_out_valid     (t_out_valid[t]),
      .mesh_out_ready     (t_out_ready[t]),
      .mesh_out_flit      (t_out_flit[t]),
      .mesh_out_vc        (t_out_vc[t]),
      .mem_rd             (mem_rd[t]),
      .mem_wr             (mem_wr[t]),
      .mem_addr           (mem_addr[t]),
      .mem_wdata          (mem_wdata[t]),
      .mem_rdata          (mem_rdata[t]),
      .mem_ready          (mem_ready[t]),
      .ovf_l1             (ovf_l1[t]),
      .ovf_dir            (ovf_dir[t]),
      .ovf_nic            (ovf_nic[t]),
      .len_mismatch       (len_mismatch[t]),
      .rx_oflow           (rx_oflow[t]),
      .nic_len_mismatch   (nic_len_mismatch[t]),
      .nic_vc_mismatch    (nic_vc_mismatch[t]),
      .nic_credit         (nic_credit[t]),
      .router_credit      (router_credit[t]),
      .mesi_state         (mesi_state[t]),
      .dir_state          (dir_state[t]),
      .dir_owner          (dir_owner[t]),
      .dir_sharers        (dir_sharers[t]),
      .dir_valid          (dir_valid[t])
    );
    assign mesh_in_credit_ret[t] = t_in_cr[t];
  end

  wire _unused_ok = &{1'b0, DMA_EN, 1'b0};
endmodule

`endif
