`timescale 1ns/1ps
// cpu_tile.sv — Integrated CPU tile (L1 + Dir + L2 + Adapter + Mux + NIC + Router)
// Fixes applied:
//   1. Wired u_mux.l1_req_ready to u_l1.noc_req_ready (closes backpressure hole).
//   2. Parameterized dir_ctrl #(.DMA_EN(1'b0)) for 2x2 XC7Z020 build.
`ifndef CPU_TILE_SV
`define CPU_TILE_SV

module cpu_tile import tile_pkg::*; #(
  parameter bit [TILE_ID_W-1:0] TILE_ID   = '0,
  parameter logic [NUM_PORTS-1:0] PORT_MASK = 5'b11111,
  parameter bit                 CORE_EN   = 1'b1
) (
  input  logic                                    clk,
  input  logic                                    rst_n,
  // Core interface
  input  logic                                    core_req_valid,
  output logic                                    core_req_ready,
  input  core_req_e                               core_req_type,
  input  logic                                    core_req_is_write,
  input  logic [ADDR_W-1:0]                       core_req_addr,
  input  logic [LINE_BITS-1:0]                    core_req_wdata,
  input  logic                                    core_evict_valid,
  output logic                                    core_rsp_valid,
  output logic [LINE_BITS-1:0]                    core_rsp_rdata,
  output logic                                    core_rsp_hit,
  output logic                                    core_rsp_ack,
  // 4 Mesh ports (0=N, 1=S, 2=E, 3=W)
  input  logic [3:0]                              mesh_in_valid,
  output logic [3:0]                              mesh_in_ready,
  input  logic [3:0][1:0]                         mesh_in_vc,
  input  logic [3:0][FLIT_W-1:0]                  mesh_in_flit,
  output logic [3:0][NUM_VCS-1:0]                 mesh_in_credit_ret,
  output logic [3:0]                              mesh_out_valid,
  input  logic [3:0]                              mesh_out_ready,
  output logic [3:0][FLIT_W-1:0]                  mesh_out_flit,
  output logic [3:0][1:0]                         mesh_out_vc,
  // Backing memory channel
  output logic                                    mem_rd,
  output logic                                    mem_wr,
  output logic [ADDR_W-1:0]                       mem_addr,
  output logic [LINE_BITS-1:0]                    mem_wdata,
  input  logic [LINE_BITS-1:0]                    mem_rdata,
  input  logic                                    mem_ready,
  // Observability
  output logic [NUM_VCS-1:0]                      ovf_l1,
  output logic [NUM_VCS-1:0]                      ovf_dir,
  output logic [NUM_VCS-1:0]                      ovf_nic,
  output logic [NUM_VCS-1:0]                      len_mismatch,
  output logic                                    rx_oflow,
  output logic                                    nic_len_mismatch,
  output logic                                    nic_vc_mismatch,
  output logic [NUM_VCS-1:0][CREDIT_W-1:0]        nic_credit,
  output logic [NUM_PORTS-1:0][NUM_VCS-1:0][CREDIT_W-1:0] router_credit,
  output logic [3:0]                              mesi_state,
  output logic [2:0]                              dir_state,
  output logic [TILE_ID_W-1:0]                    dir_owner,
  output logic [TILE_COUNT-1:0]                   dir_sharers,
  output logic                                    dir_valid
);

  localparam int ACC_W = LINE_BITS - 64;

  logic [19:0]                u_bit;
  logic [2:0][TILE_ID_W-1:0]  u_tile;
  logic [1:0][2:0]            u_op;
  logic [3:0][3:0]            u_nib;
  logic [7:0][31:0]           u_word;
  logic [63:0]                u_dword;
  logic [3:0][LINE_BITS-1:0]  u_line;
  logic [3:0]                 u_src;

  // L1 MESI controller
  logic              l1_noc_req_valid;
  logic              l1_noc_req_ready;
  logic [FLIT_W-1:0] l1_noc_req_flit;
  logic              mux_l1_rsp_valid;
  logic              mux_l1_rsp_ready;
  logic [FLIT_W-1:0] mux_l1_rsp_flit;

  l1_mesi_ctrl #(.CORE_EN(CORE_EN)) u_l1 (
    .clk                (clk),
    .rst_n              (rst_n),
    .tile_id            (TILE_ID),
    .core_req_valid     (core_req_valid),
    .core_req_ready     (core_req_ready),
    .core_req_type      (core_req_type),
    .core_req_is_write  (core_req_is_write),
    .core_req_addr      (core_req_addr),
    .core_req_wdata     (core_req_wdata),
    .core_evict_valid   (core_evict_valid),
    .core_rsp_valid     (core_rsp_valid),
    .core_rsp_rdata     (core_rsp_rdata),
    .core_rsp_hit       (core_rsp_hit),
    .core_rsp_ack       (core_rsp_ack),
    .bank_req_valid     (u_bit[0]),
    .bank_req_is_write  (u_bit[1]),
    .bank_req_addr      (u_word[0]),
    .bank_req_wdata     (u_line[0]),
    .bank_req_wstrb     (u_dword),
    .bank_req_source    (u_src[1:0]),
    .bank_rsp_valid     (1'b0),
    .bank_rsp_rdata     ('0),
    .bank_rsp_rstrb     ('0),
    .bank_rsp_rlast     (1'b0),
    .noc_req_valid      (l1_noc_req_valid),
    .noc_req_flit       (l1_noc_req_flit),
    .noc_req_ready      (l1_noc_req_ready),
    .noc_rsp_valid      (mux_l1_rsp_valid),
    .noc_rsp_flit       (mux_l1_rsp_flit),
    .noc_rsp_ready      (mux_l1_rsp_ready),
    .mesi_state         (mesi_state),
    .line_addr          (u_word[1]),
    .line_data          (u_line[1]),
    .vic_valid_o        (u_bit[2]),
    .vic_state_o        (u_nib[0]),
    .vic_addr_o         (u_word[2]),
    .rx_oflow_o         (u_bit[3]),
    .tx_oflow_o         (u_bit[4]),
    .dispatch_o         (u_bit[5]),
    .rx_msg_o           (u_nib[1]),
    .abort_o            (u_bit[6])
  );

  // Router (0=LOCAL, 1..4=N/S/E/W)
  logic [NUM_PORTS-1:0]              rt_in_valid;
  logic [NUM_PORTS-1:0]              rt_in_ready;
  logic [NUM_PORTS-1:0][1:0]         rt_in_vc;
  logic [NUM_PORTS-1:0][FLIT_W-1:0]  rt_in_flit;
  logic [NUM_PORTS-1:0][NUM_VCS-1:0] rt_in_credit_ret;
  logic [NUM_PORTS-1:0]              rt_out_valid;
  logic [NUM_PORTS-1:0]              rt_out_ready;
  logic [NUM_PORTS-1:0][FLIT_W-1:0]  rt_out_flit;
  logic [NUM_PORTS-1:0][1:0]         rt_out_vc;

  router #(.PORT_MASK(PORT_MASK)) u_router (
    .clk           (clk),
    .rst_n         (rst_n),
    .tile_id       (TILE_ID),
    .in_valid      (rt_in_valid),
    .in_ready      (rt_in_ready),
    .in_vc         (rt_in_vc),
    .in_flit       (rt_in_flit),
    .in_credit_ret (rt_in_credit_ret),
    .out_valid     (rt_out_valid),
    .out_ready     (rt_out_ready),
    .out_flit      (rt_out_flit),
    .out_vc        (rt_out_vc),
    .out_credit    (router_credit)
  );

  for (genvar g = 0; g < 4; g++) begin : g_mesh
    assign rt_in_valid[g+1]      = mesh_in_valid[g];
    assign rt_in_vc[g+1]         = mesh_in_vc[g];
    assign rt_in_flit[g+1]       = mesh_in_flit[g];
    assign mesh_in_ready[g]      = rt_in_ready[g+1];
    assign mesh_in_credit_ret[g] = rt_in_credit_ret[g+1];
    assign mesh_out_valid[g]     = rt_out_valid[g+1];
    assign mesh_out_flit[g]      = rt_out_flit[g+1];
    assign mesh_out_vc[g]        = rt_out_vc[g+1];
    assign rt_out_ready[g+1]     = mesh_out_ready[g];
  end

  // NIC
  logic                 nic_in_valid, nic_in_ready;
  logic [3:0]           nic_in_msg;
  logic [TILE_ID_W-1:0] nic_in_dst;
  logic [ADDR_W-1:0]    nic_in_addr;
  logic [LINE_BITS-1:0] nic_in_data;
  logic                 nic_in_we, nic_in_excl;
  logic                 nic_tx_valid, nic_tx_ready;
  logic [FLIT_W-1:0]    nic_tx_flit;
  logic [1:0]           nic_tx_vc;

  nic u_nic (
    .clk            (clk),
    .rst_n          (rst_n),
    .tile_id        (TILE_ID),
    .in_valid       (nic_in_valid),
    .in_ready       (nic_in_ready),
    .in_msg         (nic_in_msg),
    .in_dst         (nic_in_dst),
    .in_addr        (nic_in_addr),
    .in_data        (nic_in_data),
    .in_we          (nic_in_we),
    .in_excl        (nic_in_excl),
    .tx_valid       (nic_tx_valid),
    .tx_ready       (nic_tx_ready),
    .tx_flit        (nic_tx_flit),
    .tx_vc          (nic_tx_vc),
    .credit_ret     (rt_in_credit_ret[PORT_LOCAL]),
    .rx_valid       (1'b0),
    .rx_ready       (u_bit[7]),
    .rx_flit        ('0),
    .rx_vc          ('0),
    .msg_valid      (u_bit[8]),
    .msg_msg        (u_nib[2]),
    .msg_src        (u_tile[0]),
    .msg_addr       (u_word[3]),
    .msg_data       (u_line[2]),
    .msg_we         (u_bit[9]),
    .msg_excl       (u_bit[10]),
    .credit_o       (nic_credit),
    .len_mismatch_o (nic_len_mismatch),
    .vc_mismatch_o  (nic_vc_mismatch)
  );

  assign rt_in_valid[PORT_LOCAL] = nic_tx_valid;
  assign rt_in_vc[PORT_LOCAL]    = nic_tx_vc;
  assign rt_in_flit[PORT_LOCAL]  = nic_tx_flit;
  assign nic_tx_ready            = rt_in_ready[PORT_LOCAL];

  // MUX -> NIC bridge
  logic                 br_msg_valid;
  logic [3:0]           br_msg;
  logic [TILE_ID_W-1:0] br_dst;
  logic [ADDR_W-1:0]    br_addr;
  logic [LINE_BITS-1:0] br_data;
  logic                 br_we, br_excl;
  logic [3:0]           br_rem;
  logic [ACC_W-1:0]     br_acc;
  logic                 mux_nic_req_valid, mux_nic_req_ready;
  logic [FLIT_W-1:0]    mux_nic_req_flit;

  assign mux_nic_req_ready = (br_rem != 4'd0) || (!br_msg_valid);
  assign nic_in_valid      = br_msg_valid;
  assign nic_in_msg        = br_msg;
  assign nic_in_dst        = br_dst;
  assign nic_in_addr       = br_addr;
  assign nic_in_data       = br_data;
  assign nic_in_we         = br_we;
  assign nic_in_excl       = br_excl;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      br_msg_valid <= 1'b0;
      br_msg       <= '0;
      br_dst       <= '0;
      br_addr      <= '0;
      br_data      <= '0;
      br_we        <= 1'b0;
      br_excl      <= 1'b0;
      br_rem       <= 4'd0;
      br_acc       <= '0;
    end else begin
      if (br_msg_valid && nic_in_ready)
        br_msg_valid <= 1'b0;

      if (mux_nic_req_valid && mux_nic_req_ready) begin
        if (br_rem == 4'd0) begin
          br_msg  <= mux_nic_req_flit[HDR_MSG_HI:HDR_MSG_LO];
          br_dst  <= mux_nic_req_flit[HDR_DEST_LO +: TILE_ID_W];
          br_addr <= mux_nic_req_flit[HDR_ADDR_HI:HDR_ADDR_LO];
          br_we   <= mux_nic_req_flit[HDR_WE];
          br_excl <= mux_nic_req_flit[HDR_EXCL];
          br_acc  <= '0;
          if (mux_nic_req_flit[HDR_LEN_HI:HDR_LEN_LO] == 6'd1) begin
            br_msg_valid <= 1'b1;
            br_data      <= '0;
            br_rem       <= 4'd0;
          end else begin
            br_rem <= 4'(LINE_PKT_LEN - 1);
          end
        end else begin
          br_acc <= {mux_nic_req_flit[63:0], br_acc[ACC_W-1:64]};
          br_rem <= br_rem - 4'd1;
          if (br_rem == 4'd1) begin
            br_msg_valid <= 1'b1;
            br_data      <= {mux_nic_req_flit[63:0], br_acc};
          end
        end
      end
    end
  end

  // Directory controller (2x2 -> DMA_EN = 0)
  logic                   mux_dir_req_valid;
  logic [FLIT_W-1:0]      mux_dir_req_flit;
  logic                   dir_bank_req_valid, dir_bank_req_is_write, dir_bank_req_dirty;
  logic [ADDR_W-1:0]      dir_bank_req_addr;
  logic [LINE_BITS-1:0]   dir_bank_req_wdata;
  logic [LINE_BITS/8-1:0] dir_bank_req_wstrb;
  logic                   dir_bank_rsp_valid;
  logic                   dir_bank_rsp_ready;
  logic                   dir_bank_rsp_is_write;
  logic [LINE_BITS-1:0]   dir_bank_rsp_rdata;
  logic [LINE_BITS/8-1:0] dir_bank_rsp_rstrb;
  logic                   dir_bank_rsp_rlast;
  logic                   dir_noc_rsp_valid;
  logic [FLIT_W-1:0]      dir_noc_rsp_flit;
  logic [NUM_VCS-1:0][7:0] dir_rx_vc_occ;
  logic                   dir_rx_oflow;

  dir_ctrl #(.DMA_EN(1'b0), .PROBE_EN(1'b0)) u_dir (
    .clk                (clk),
    .rst_n              (rst_n),
    .tile_id            (TILE_ID),
    .bank_req_valid     (dir_bank_req_valid),
    .bank_req_is_write  (dir_bank_req_is_write),
    .bank_req_dirty     (dir_bank_req_dirty),
    .bank_req_addr      (dir_bank_req_addr),
    .bank_req_wdata     (dir_bank_req_wdata),
    .bank_req_wstrb     (dir_bank_req_wstrb),
    .bank_req_source    (u_src[3:2]),
    .bank_rsp_valid     (dir_bank_rsp_valid),
    .bank_rsp_ready     (dir_bank_rsp_ready),
    .bank_rsp_is_write  (dir_bank_rsp_is_write),
    .bank_rsp_rdata     (dir_bank_rsp_rdata),
    .bank_rsp_rstrb     (dir_bank_rsp_rstrb),
    .bank_rsp_rlast     (dir_bank_rsp_rlast),
    .noc_req_valid      (mux_dir_req_valid),
    .noc_req_flit       (mux_dir_req_flit),
    .noc_rsp_valid      (dir_noc_rsp_valid),
    .noc_rsp_flit       (dir_noc_rsp_flit),
    .dir_state_o        (dir_state),
    .owner_o            (dir_owner),
    .sharers_o          (dir_sharers),
    .dline_o            (u_word[4]),
    .pending_op_o       (u_op[0]),
    .req_tile_o         (u_tile[1]),
    .rxq_empty_o        (u_bit[11]),
    .rx_vc_occ_o        (dir_rx_vc_occ),
    .rx_msg_o           (u_nib[3]),
    .rx_src_o           (u_tile[2]),
    .rx_oflow_o         (dir_rx_oflow),
    .tx_oflow_o         (u_bit[12]),
    .dtr_busy           (u_bit[13]),
    .valid_o            (dir_valid),
    .dir_probe_idx      (5'd0),
    .dir_probe_word     (u_word[5]),
    .dir_probe_tag      (u_word[6])
  );

  // L2 slice + memory adapter
  logic                     l2_rem_req_valid, l2_rem_req_ready;
  logic [ADDR_W-1:0]        l2_rem_req_addr;
  logic                     l2_rem_req_we, l2_rem_req_dirty;
  logic [LINE_BITS-1:0]     l2_rem_req_wdata;
  logic                     l2_rem_resp_valid, l2_rem_resp_hit, l2_rem_resp_dirty;
  logic [LINE_BITS-1:0]     l2_rem_resp_data;
  logic                     l2_tap_req_valid, l2_tap_req_ready;
  logic [ADDR_W-1:0]        l2_tap_req_addr;
  logic                     l2_tap_req_we, l2_tap_req_dirty;
  logic [LINE_BITS-1:0]     l2_tap_req_wdata;
  logic                     l2_victim_valid, l2_victim_dirty;
  logic [L2_ADDR_TAG_W-1:0] l2_victim_tag;
  logic [ADDR_W-1:0]        l2_victim_addr;
  logic [LINE_BITS-1:0]     l2_victim_data;

  l2_ctrl u_l2 (
    .clk            (clk),
    .rst_n          (rst_n),
    .l1_req_valid   (1'b0),
    .l1_req_addr    ('0),
    .l1_req_we      (1'b0),
    .l1_req_dirty   (1'b0),
    .l1_req_wdata   ('0),
    .l1_req_ready   (u_bit[14]),
    .l1_resp_valid  (u_bit[15]),
    .l1_resp_hit    (u_bit[16]),
    .l1_resp_data   (u_line[3]),
    .rem_req_valid  (l2_rem_req_valid),
    .rem_req_addr   (l2_rem_req_addr),
    .rem_req_we     (l2_rem_req_we),
    .rem_req_dirty  (l2_rem_req_dirty),
    .rem_req_wdata  (l2_rem_req_wdata),
    .rem_req_ready  (l2_rem_req_ready),
    .rem_resp_valid (l2_rem_resp_valid),
    .rem_resp_hit   (l2_rem_resp_hit),
    .rem_resp_data  (l2_rem_resp_data),
    .rem_resp_dirty (l2_rem_resp_dirty),
    .tap_req_valid  (l2_tap_req_valid),
    .tap_req_addr   (l2_tap_req_addr),
    .tap_req_we     (l2_tap_req_we),
    .tap_req_dirty  (l2_tap_req_dirty),
    .tap_req_wdata  (l2_tap_req_wdata),
    .tap_req_ready  (l2_tap_req_ready),
    .dtr_busy       (u_bit[17]),
    .dtr_pending_op (u_op[1]),
    .dtr_addr       (u_word[7]),
    .dtr_set_valid  (1'b0),
    .dtr_set_op     (pending_op_t'(POP_NONE)),
    .dtr_set_addr   ('0),
    .dtr_clear      (1'b0),
    .victim_valid   (l2_victim_valid),
    .victim_dirty   (l2_victim_dirty),
    .victim_tag     (l2_victim_tag),
    .victim_addr    (l2_victim_addr),
    .victim_data    (l2_victim_data)
  );

  l2_mem_adapter u_adp (
    .clk              (clk),
    .rst_n            (rst_n),
    .dir_req_valid    (dir_bank_req_valid),
    .dir_req_is_write (dir_bank_req_is_write),
    .dir_req_dirty    (dir_bank_req_dirty),
    .dir_req_addr     (dir_bank_req_addr),
    .dir_req_wdata    (dir_bank_req_wdata),
    .dir_req_wstrb    (dir_bank_req_wstrb),
    .dir_rsp_valid    (dir_bank_rsp_valid),
    .dir_rsp_ready    (dir_bank_rsp_ready),
    .dir_rsp_is_write (dir_bank_rsp_is_write),
    .dir_rsp_rdata    (dir_bank_rsp_rdata),
    .dir_rsp_rstrb    (dir_bank_rsp_rstrb),
    .dir_rsp_rlast    (dir_bank_rsp_rlast),
    .rem_req_valid    (l2_rem_req_valid),
    .rem_req_addr     (l2_rem_req_addr),
    .rem_req_we       (l2_rem_req_we),
    .rem_req_dirty    (l2_rem_req_dirty),
    .rem_req_wdata    (l2_rem_req_wdata),
    .rem_req_ready    (l2_rem_req_ready),
    .rem_resp_valid   (l2_rem_resp_valid),
    .rem_resp_hit     (l2_rem_resp_hit),
    .rem_resp_data    (l2_rem_resp_data),
    .rem_resp_dirty   (l2_rem_resp_dirty),
    .tap_req_valid    (l2_tap_req_valid),
    .tap_req_addr     (l2_tap_req_addr),
    .tap_req_we       (l2_tap_req_we),
    .tap_req_dirty    (l2_tap_req_dirty),
    .tap_req_wdata    (l2_tap_req_wdata),
    .tap_req_ready    (l2_tap_req_ready),
    .victim_valid     (l2_victim_valid),
    .victim_dirty     (l2_victim_dirty),
    .victim_tag       (l2_victim_tag),
    .victim_addr      (l2_victim_addr),
    .victim_data      (l2_victim_data),
    .mem_rd           (mem_rd),
    .mem_wr           (mem_wr),
    .mem_addr         (mem_addr),
    .mem_wdata        (mem_wdata),
    .mem_rdata        (mem_rdata),
    .mem_ready        (mem_ready),
    .ovf              (u_bit[18])
  );

  // Router LOCAL output -> Mux skid register
  logic              loc_valid;
  logic [FLIT_W-1:0] loc_flit;
  logic              loc_pop;
  logic              mux_nic_rsp_ready;
  logic              mux_rx_oflow;

  assign loc_pop = mux_nic_rsp_ready;
  assign rt_out_ready[PORT_LOCAL] = (!loc_valid) || loc_pop;

  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      loc_valid <= 1'b0;
      loc_flit  <= '0;
    end else begin
      if (loc_valid && loc_pop) loc_valid <= 1'b0;
      if (rt_out_valid[PORT_LOCAL] && rt_out_ready[PORT_LOCAL]) begin
        loc_valid <= 1'b1;
        loc_flit  <= rt_out_flit[PORT_LOCAL];
      end
    end
  end

  intra_tile_mux #(.TILE_ID(TILE_ID)) u_mux (
    .clk           (clk),
    .rst_n         (rst_n),
    .l1_req_valid  (l1_noc_req_valid),
    .l1_req_flit   (l1_noc_req_flit),
    .l1_req_ready  (l1_noc_req_ready),
    .l1_rsp_valid  (mux_l1_rsp_valid),
    .l1_rsp_flit   (mux_l1_rsp_flit),
    .l1_rsp_ready  (mux_l1_rsp_ready),
    .dir_req_valid (mux_dir_req_valid),
    .dir_req_flit  (mux_dir_req_flit),
    .dir_req_ready (1'b1),
    .dir_rsp_valid (dir_noc_rsp_valid),
    .dir_rsp_flit  (dir_noc_rsp_flit),
    .dir_rsp_ready (u_bit[19]),
    .dir_rx_vc_occ (dir_rx_vc_occ),
    .dir_rx_oflow  (dir_rx_oflow),
    .nic_req_valid (mux_nic_req_valid),
    .nic_req_flit  (mux_nic_req_flit),
    .nic_req_ready (mux_nic_req_ready),
    .nic_rsp_valid (loc_valid),
    .nic_rsp_flit  (loc_flit),
    .nic_rsp_ready (mux_nic_rsp_ready),
    .ovf_l1        (ovf_l1),
    .ovf_dir       (ovf_dir),
    .ovf_nic       (ovf_nic),
    .len_mismatch  (len_mismatch),
    .rx_oflow      (mux_rx_oflow)
  );

  assign rx_oflow = mux_rx_oflow | u_bit[3] | u_bit[4] | u_bit[6] | u_bit[12] | u_bit[18];

  logic _unused_ok;
  assign _unused_ok = &{1'b0, u_bit, u_tile, u_op, u_nib, u_word, u_dword,
                        u_line, u_src, rt_out_vc[PORT_LOCAL]};
endmodule

`endif
