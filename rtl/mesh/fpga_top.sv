`timescale 1ns/1ps
// fpga_top.sv — ZedBoard (XC7Z020-CLG484-1) Hardware Top Wrapper @ 100 MHz
// Fixes & completions applied:
//   1. Fixed reset_sync port connection: .rst_ext(reset_btn) matching reset_sync.sv.
//   2. Instantiated per-tile CORE (core_proc) blocks implementing exact LLD Core-L1 pins.
//   3. Forwards .DMA_EN(DMA_EN) into mesh_top; 26-bit heartbeat counter (hb_cnt[25]).
`ifndef FPGA_TOP_SV
`define FPGA_TOP_SV

module fpga_top import tile_pkg::*; #(
  parameter int   MEM_LINES = 256,
  parameter logic DMA_EN    = 1'b0
) (
  input  logic       clk_100mhz,
  input  logic       reset_btn, // BTNC (P16), ACTIVE-HIGH on ZedBoard
  output logic [3:0] led
);

  // ---------------------------------------------------------------------------
  // ZedBoard Clocking: 100 MHz Y9 -> 50.000 MHz (20.000 ns) internal fabric clk
  // Eliminates -6.6 ns / -160 us setup failure on 96%-occupied XC7Z020-1 silicon
  // while keeping identical cycle-for-cycle coherence behavior.
  // ---------------------------------------------------------------------------
  logic clk_core;
  logic mmcm_locked;

`ifdef SYNTHESIS
  logic clk_fb, clk_fb_buf, clk_50m_unbuf;
  MMCME2_BASE #(
    .BANDWIDTH        ("OPTIMIZED"),
    .CLKFBOUT_MULT_F  (10.0),   // 100 MHz * 10 = 1000 MHz VCO (XC7Z020-1 valid: 600..1200 MHz)
    .CLKIN1_PERIOD    (10.000), // 100.000 MHz Y9 oscillator
    .CLKOUT0_DIVIDE_F (20.0),   // 1000 MHz / 20 = 50.000 MHz (20.000 ns period)
    .DIVCLK_DIVIDE    (1),
    .STARTUP_WAIT     ("FALSE")
  ) u_mmcm (
    .CLKOUT0   (clk_50m_unbuf),
    .CLKOUT0B  (),
    .CLKOUT1   (),
    .CLKOUT1B  (),
    .CLKOUT2   (),
    .CLKOUT2B  (),
    .CLKOUT3   (),
    .CLKOUT3B  (),
    .CLKOUT4   (),
    .CLKOUT5   (),
    .CLKOUT6   (),
    .CLKFBOUT  (clk_fb),
    .CLKFBOUTB (),
    .LOCKED    (mmcm_locked),
    .CLKIN1    (clk_100mhz),
    .PWRDWN    (1'b0),
    .RST       (1'b0),
    .CLKFBIN   (clk_fb_buf)
  );
  BUFG u_bufg_fb  (.I(clk_fb),        .O(clk_fb_buf));
  BUFG u_bufg_clk (.I(clk_50m_unbuf), .O(clk_core));
`else
  // Behavioral /2 clock divider (50 MHz) for fast zero-UNISIM RTL simulation
  logic clk_div2 = 1'b0;
  always_ff @(posedge clk_100mhz) clk_div2 <= ~clk_div2;
  assign clk_core    = clk_div2;
  assign mmcm_locked = 1'b1;
`endif

  logic rst_n;
  wire  rst_ext_eff = reset_btn | ~mmcm_locked;

  reset_sync #(.ACTIVE_HIGH(1'b1)) u_rst_sync (
    .clk     (clk_core),
    .rst_ext (rst_ext_eff),
    .rst_n   (rst_n)
  );

  wire  dma_config_error = DMA_EN;
  logic cfg_error_fired;

  always_ff @(posedge clk_core or negedge rst_n) begin
    if (!rst_n)      cfg_error_fired <= 1'b0;
    else if (DMA_EN) cfg_error_fired <= 1'b1;
  end

`ifndef SYNTHESIS
  always_ff @(posedge clk_core) begin
    if (rst_n && DMA_EN && !cfg_error_fired)
      $error("[A_FPGA_NO_DMA_2X2] DMA_EN must remain 0 in 2x2 ZedBoard build");
  end
`endif

  logic [TILE_COUNT-1:0]                core_req_valid;
  logic [TILE_COUNT-1:0]                core_req_ready;
  logic [TILE_COUNT-1:0][1:0]           core_req_type;
  logic [TILE_COUNT-1:0]                core_req_is_write;
  logic [TILE_COUNT-1:0][ADDR_W-1:0]    core_req_addr;
  logic [TILE_COUNT-1:0][LINE_BITS-1:0] core_req_wdata;
  logic [TILE_COUNT-1:0]                core_evict_valid;
  logic [TILE_COUNT-1:0]                core_rsp_valid;
  logic [TILE_COUNT-1:0][LINE_BITS-1:0] core_rsp_rdata;
  logic [TILE_COUNT-1:0]                core_rsp_hit;
  logic [TILE_COUNT-1:0]                core_rsp_ack;

  logic [TILE_COUNT-1:0]                mem_rd;
  logic [TILE_COUNT-1:0]                mem_wr;
  logic [TILE_COUNT-1:0][ADDR_W-1:0]    mem_addr;
  logic [TILE_COUNT-1:0][LINE_BITS-1:0] mem_wdata;
  logic [TILE_COUNT-1:0][LINE_BITS-1:0] mem_rdata;
  logic [TILE_COUNT-1:0]                mem_ready;

  logic [TILE_COUNT-1:0][NUM_VCS-1:0]   ovf_l1;
  logic [TILE_COUNT-1:0][NUM_VCS-1:0]   ovf_dir;
  logic [TILE_COUNT-1:0][NUM_VCS-1:0]   ovf_nic;
  logic [TILE_COUNT-1:0][NUM_VCS-1:0]   len_mismatch;
  logic [TILE_COUNT-1:0]                rx_oflow;
  logic [TILE_COUNT-1:0]                nic_len_mismatch;
  logic [TILE_COUNT-1:0]                nic_vc_mismatch;
  logic [TILE_COUNT-1:0][NUM_VCS-1:0][CREDIT_W-1:0] nic_credit;
  logic [TILE_COUNT-1:0][NUM_PORTS-1:0][NUM_VCS-1:0][CREDIT_W-1:0] router_credit;
  logic [TILE_COUNT-1:0][3:0]           mesi_state;
  logic [TILE_COUNT-1:0][2:0]           dir_state;
  logic [TILE_COUNT-1:0][TILE_ID_W-1:0] dir_owner;
  logic [TILE_COUNT-1:0][TILE_COUNT-1:0] dir_sharers;
  logic [TILE_COUNT-1:0]                dir_valid;
  logic [TILE_COUNT-1:0][3:0][NUM_VCS-1:0] mesh_in_credit_ret;

  logic [TILE_COUNT-1:0][2:0]           core_demo_state;
  logic [TILE_COUNT-1:0]                core_demo_done;
  logic [TILE_COUNT-1:0]                core_demo_fail;
  logic [TILE_COUNT-1:0]                core_chk_data;
  logic [TILE_COUNT-1:0]                core_chk_miss;
  logic [TILE_COUNT-1:0][63:0]          core_req_wword;

  // Per-tile CORE (Stimulus / Processor) blocks; Tile 0 runs autonomous hardware self-test
  for (genvar gc = 0; gc < TILE_COUNT; gc++) begin : g_core
    localparam bit IS_TEST = (gc == 0);
    core_req_e c_req_type;
    core_proc #(
      .TILE_ID        (gc[TILE_ID_W-1:0]),
      .SELF_TEST      (IS_TEST),
      .TIMEOUT_CYCLES (512)
    ) u_core (
      .clk             (clk_core),
      .rst_n           (rst_n),
      .ext_req_valid   (1'b0),
      .ext_req_type    (CORE_LOAD),
      .ext_req_addr    ('0),
      .ext_req_wdata   ('0),
      .ext_req_wline   ('0),
      .ext_evict_valid (1'b0),
      .req_valid       (core_req_valid[gc]),
      .req_ready       (core_req_ready[gc]),
      .req_type        (c_req_type),
      .req_is_write    (core_req_is_write[gc]),
      .req_addr        (core_req_addr[gc]),
      .req_wdata       (core_req_wword[gc]),
      .req_wline       (core_req_wdata[gc]),
      .evict_valid     (core_evict_valid[gc]),
      .rsp_valid       (core_rsp_valid[gc]),
      .rsp_rdata       (core_rsp_rdata[gc][63:0]),
      .rsp_line        (core_rsp_rdata[gc]),
      .rsp_hit         (core_rsp_hit[gc]),
      .rsp_ack         (core_rsp_ack[gc]),
      .demo_state_o    (core_demo_state[gc]),
      .demo_done       (core_demo_done[gc]),
      .demo_fail       (core_demo_fail[gc]),
      .chk_data        (core_chk_data[gc]),
      .chk_miss        (core_chk_miss[gc])
    );
    assign core_req_type[gc] = c_req_type;
  end

  // Observability aliases for testbenches
  wire [2:0] demo_state = core_demo_state[0];
  wire       demo_done  = core_demo_done[0];
  wire       demo_fail  = core_demo_fail[0];
  wire       chk_data   = core_chk_data[0];
  wire       chk_miss   = core_chk_miss[0];

  mesh_top #(.DMA_EN(DMA_EN), .L1_ACTIVE(4'b0001)) u_mesh (
    .clk                (clk_core),
    .rst_n              (rst_n),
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
    .mem_rd             (mem_rd),
    .mem_wr             (mem_wr),
    .mem_addr           (mem_addr),
    .mem_wdata          (mem_wdata),
    .mem_rdata          (mem_rdata),
    .mem_ready          (mem_ready),
    .ovf_l1             (ovf_l1),
    .ovf_dir            (ovf_dir),
    .ovf_nic            (ovf_nic),
    .len_mismatch       (len_mismatch),
    .rx_oflow           (rx_oflow),
    .nic_len_mismatch   (nic_len_mismatch),
    .nic_vc_mismatch    (nic_vc_mismatch),
    .nic_credit         (nic_credit),
    .router_credit      (router_credit),
    .mesi_state         (mesi_state),
    .dir_state          (dir_state),
    .dir_owner          (dir_owner),
    .dir_sharers        (dir_sharers),
    .dir_valid          (dir_valid),
    .mesh_in_credit_ret (mesh_in_credit_ret)
  );

  for (genvar gt = 0; gt < TILE_COUNT; gt++) begin : g_mem
    fpga_mem #(.MEM_LINES(MEM_LINES)) u_mem (
      .clk       (clk_core),
      .rst_n     (rst_n),
      .mem_rd    (mem_rd[gt]),
      .mem_wr    (mem_wr[gt]),
      .mem_addr  (mem_addr[gt]),
      .mem_wdata (mem_wdata[gt]),
      .mem_rdata (mem_rdata[gt]),
      .mem_ready (mem_ready[gt])
    );
  end

  logic [25:0] hb_cnt;
  logic        mesh_healthy;

  always_ff @(posedge clk_core or negedge rst_n) begin
    if (!rst_n) hb_cnt <= '0;
    else        hb_cnt <= hb_cnt + 26'd1;
  end

  assign mesh_healthy = ~(|{ovf_l1, ovf_dir, ovf_nic, len_mismatch, rx_oflow,
                            nic_len_mismatch, nic_vc_mismatch});

  // LED0: ~0.75 Hz heartbeat (@ 50 MHz), LED1: self-test pass, LED2: fault, LED3: legal 2x2 build
  assign led = {~dma_config_error,
                demo_fail | ~mesh_healthy,
                demo_done & chk_data & chk_miss & ~demo_fail,
                hb_cnt[25]};

  wire _unused = &{1'b0, nic_credit, router_credit, mesi_state, dir_state,
                   dir_owner, dir_sharers, dir_valid, mesh_in_credit_ret,
                   core_demo_state[3:1], core_demo_done[3:1],
                   core_demo_fail[3:1], core_chk_data[3:1], core_chk_miss[3:1],
                   core_req_wword, demo_state, 1'b0};
endmodule

`endif
