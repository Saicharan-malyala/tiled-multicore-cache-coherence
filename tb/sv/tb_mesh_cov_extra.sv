`timescale 1ns/1ps
// tb_mesh_cov_extra.sv — Directed coverage-closure testbench for 2x2 mesh_top
// Supplements tb_mesh_2x2.sv and tb_independent.sv with targeted legal stimulus:
//   1. DIR_EVICT (EVICT_INV_SHARERS, EVICT_RECALL_OWNER, EVICT_WRITE_BACK) on ALL 4 homes (H0..H3)
//   2. L2 32-line bank eviction (wr_evict) & dirty writeback on ALL 4 homes (H0..H3)
//   3. CORE_FLUSH across all 4 stable L1 states (I, S, E, M) on all 4 tiles
//   4. Full fpga_mem window sweep (in_window=1 & in_window=0, written[idx]=1 readback hits on g_mem[0..3])
//   5. mem_ready=0 backpressure stalls during fills (stalled_rd) and writebacks (stalled_wr) on ALL 4 homes
//   6. Alternating 512-bit complement data patterns (0x0000, 0x5555, 0xAAAA, 0xFFFF) for toggle coverage
//   7. Multi-tile concurrent bursts to exercise intra_tile_mux & router round-robin/contention
//   8. 4-tile simultaneous sharing (dir_sharers == 4'b1111) on ALL 4 homes (cp_sharers_cnt.four)
module tb_mesh_cov_extra;
  import tile_pkg::*;

  logic clk = 1'b0;
  always #5 clk = ~clk;

  logic rst_n;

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

  logic [TILE_COUNT-1:0]                mem_rd, mem_wr, mem_ready, mem_ready_raw;
  logic [TILE_COUNT-1:0][ADDR_W-1:0]    mem_addr;
  logic [TILE_COUNT-1:0][LINE_BITS-1:0] mem_wdata, mem_rdata;

  logic [TILE_COUNT-1:0]                mem_stall_mask;
  assign mem_ready = mem_ready_raw & ~mem_stall_mask;

  logic [TILE_COUNT-1:0][NUM_VCS-1:0]   ovf_l1, ovf_dir, ovf_nic, len_mismatch;
  logic [TILE_COUNT-1:0]                rx_oflow, nic_len_mismatch, nic_vc_mismatch, dir_valid;
  logic [TILE_COUNT-1:0][NUM_VCS-1:0][CREDIT_W-1:0] nic_credit;
  logic [TILE_COUNT-1:0][NUM_PORTS-1:0][NUM_VCS-1:0][CREDIT_W-1:0] router_credit;
  logic [TILE_COUNT-1:0][3:0]           mesi_state;
  logic [TILE_COUNT-1:0][2:0]           dir_state;
  logic [TILE_COUNT-1:0][TILE_ID_W-1:0] dir_owner;
  logic [TILE_COUNT-1:0][TILE_COUNT-1:0] dir_sharers;
  logic [TILE_COUNT-1:0][3:0][NUM_VCS-1:0] mesh_in_credit_ret;

  mesh_top dut (.*);

  for (genvar t = 0; t < TILE_COUNT; t++) begin : g_mem
    fpga_mem #(.MEM_LINES(256)) u_mem (
      .clk(clk), .rst_n(rst_n),
      .mem_rd(mem_rd[t]), .mem_wr(mem_wr[t]),
      .mem_addr(mem_addr[t]), .mem_wdata(mem_wdata[t]),
      .mem_rdata(mem_rdata[t]), .mem_ready(mem_ready_raw[t])
    );
  end

  function automatic logic [ADDR_W-1:0] mk_addr(input int tag, input int home, input int l2s, input int l1s);
    mk_addr = (32'(tag) << 13) | (32'(home) << 11) | (32'(l2s) << 8) | (32'(l1s) << 6);
  endfunction

  task automatic issue_op(
    input  int                   tile,
    input  logic [1:0]           op,
    input  logic [ADDR_W-1:0]    addr,
    input  logic [LINE_BITS-1:0] wdata,
    output logic [LINE_BITS-1:0] rdata,
    output logic                 hit
  );
    int wd;
    @(negedge clk);
    core_req_valid[tile]    = 1'b1;
    core_req_type[tile]     = op;
    core_req_is_write[tile] = (op == CORE_STORE);
    core_req_addr[tile]     = addr;
    core_req_wdata[tile]    = wdata;
    wd = 0;
    do begin
      @(posedge clk);
      wd = wd + 1;
      if (wd > 4000) $fatal(1, "Timeout core_req_ready T%0d op=%0d addr=%08h", tile, op, addr);
    end while (!core_req_ready[tile]);
    @(negedge clk);
    core_req_valid[tile]    = 1'b0;
    wd = 0;
    while (!core_rsp_valid[tile]) begin
      @(negedge clk);
      wd = wd + 1;
      if (wd > 4000) $fatal(1, "Timeout core_rsp_valid T%0d op=%0d addr=%08h", tile, op, addr);
    end
    if (!core_rsp_ack[tile]) $fatal(1, "Missing rsp_ack T%0d op=%0d addr=%08h", tile, op, addr);
    rdata = core_rsp_rdata[tile];
    hit   = core_rsp_hit[tile];
    @(negedge clk);
  endtask

  task automatic check_no_faults(input string tag);
    if (|ovf_l1 || |ovf_dir || |ovf_nic || |rx_oflow || |nic_len_mismatch || |nic_vc_mismatch || |len_mismatch)
      $fatal(1, "[%s] Unexpected fault: ovf=%b/%b/%b rx=%b len=%b nic=%b/%b",
             tag, ovf_l1, ovf_dir, ovf_nic, rx_oflow, len_mismatch, nic_len_mismatch, nic_vc_mismatch);
  endtask

  // Launch simultaneous requests across all 4 tiles and wait for all responses
  task automatic run_concurrent_burst(
    input logic [TILE_COUNT-1:0][1:0]           ops,
    input logic [TILE_COUNT-1:0][ADDR_W-1:0]    addrs,
    input logic [TILE_COUNT-1:0][LINE_BITS-1:0] wdatas
  );
    logic [TILE_COUNT-1:0] req_pend, rsp_pend;
    int wd;
    @(negedge clk);
    req_pend = 4'b1111;
    rsp_pend = 4'b1111;
    for (int t = 0; t < TILE_COUNT; t++) begin
      core_req_valid[t]    = 1'b1;
      core_req_type[t]     = ops[t];
      core_req_is_write[t] = (ops[t] == CORE_STORE);
      core_req_addr[t]     = addrs[t];
      core_req_wdata[t]    = wdatas[t];
    end
    wd = 0;
    while (|req_pend || |rsp_pend) begin
      @(posedge clk);
      for (int t = 0; t < TILE_COUNT; t++) begin
        if (req_pend[t] && core_req_ready[t]) req_pend[t] = 1'b0;
        if (rsp_pend[t] && core_rsp_valid[t]) begin
          if (!core_rsp_ack[t]) $fatal(1, "Concurrent burst missing ack T%0d", t);
          rsp_pend[t] = 1'b0;
        end
      end
      @(negedge clk);
      for (int t = 0; t < TILE_COUNT; t++) begin
        if (!req_pend[t]) core_req_valid[t] = 1'b0;
      end
      wd = wd + 1;
      if (wd > 6000) $fatal(1, "Concurrent burst timeout req=%b rsp=%b", req_pend, rsp_pend);
    end
  endtask

  // Passive per-tile functional-bin verification monitors
  logic [TILE_COUNT-1:0] saw_4share, saw_stalled_rd, saw_stalled_wr;
  always_ff @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      saw_4share     <= '0;
      saw_stalled_rd <= '0;
      saw_stalled_wr <= '0;
    end else begin
      for (int t = 0; t < TILE_COUNT; t++) begin
        if (dir_valid[t] && ($countones(dir_sharers[t]) == 4))
          saw_4share[t] <= 1'b1;
        if ({mem_rd[t], mem_wr[t], mem_ready[t]} == 3'b100)
          saw_stalled_rd[t] <= 1'b1;
        if ({mem_rd[t], mem_wr[t], mem_ready[t]} == 3'b010)
          saw_stalled_wr[t] <= 1'b1;
      end
    end
  end

  localparam logic [LINE_BITS-1:0] PAT_00 = '0;
  localparam logic [LINE_BITS-1:0] PAT_55 = {8{64'h5555_5555_5555_5555}};
  localparam logic [LINE_BITS-1:0] PAT_AA = {8{64'hAAAA_AAAA_AAAA_AAAA}};
  localparam logic [LINE_BITS-1:0] PAT_FF = {8{64'hFFFF_FFFF_FFFF_FFFF}};

  // Pre-declared static variables for strict IEEE 1800-2012 / QuestaSim 2024.1 compatibility
  logic [LINE_BITS-1:0]                rdata, gold, p0, p1, pm;
  logic                                hit;
  int                                  req_t, chk_t, dst_h, wait_c, hold_c;
  logic [ADDR_W-1:0]                   a0, a1, af, ae, am, ax, ac, ab, ash, ard, awr;
  logic [TILE_COUNT-1:0][1:0]          b_ops;
  logic [TILE_COUNT-1:0][ADDR_W-1:0]   b_addrs;
  logic [TILE_COUNT-1:0][LINE_BITS-1:0] b_wdatas;

  initial begin
    rst_n             = 1'b0;
    core_req_valid    = '0;
    core_req_type     = '0;
    core_req_is_write = '0;
    core_req_addr     = '0;
    core_req_wdata    = '0;
    core_evict_valid  = '0;
    mem_stall_mask    = '0;

    repeat (5) @(posedge clk);
    rst_n = 1'b1;

    // ------------------------------------------------------------------
    // Phase 1: In-window dirty writeback + readback (all 4 homes, tags 0..1)
    // Hits fpga_mem written[idx]=1 & full complementary toggle patterns.
    // ------------------------------------------------------------------
    for (int h = 0; h < TILE_COUNT; h++) begin
      req_t = (h + 1) & 3;
      chk_t = (h + 2) & 3;
      for (int l2s = 0; l2s < 8; l2s++) begin
        a0 = mk_addr(0, h, l2s, l2s[1:0]);
        a1 = mk_addr(1, h, l2s, l2s[1:0]);
        p0 = (l2s[0] ? PAT_55 : PAT_AA) ^ {8{32'(h), 32'(l2s)}};
        p1 = (l2s[0] ? PAT_FF : PAT_00) ^ {8{32'(h + 16), 32'(~l2s)}};
        issue_op(req_t, CORE_STORE, a0, p0, rdata, hit);
        issue_op(req_t, CORE_FLUSH, a0, '0, rdata, hit);
        issue_op(chk_t, CORE_LOAD,  a0, '0, rdata, hit);
        if (rdata !== p0)
          $fatal(1, "[P1] H%0d L2S%0d tag0 mismatch: got=%016h exp=%016h", h, l2s, rdata[63:0], p0[63:0]);
        issue_op(chk_t, CORE_FLUSH, a0, '0, rdata, hit);
        issue_op(req_t, CORE_STORE, a1, p1, rdata, hit);
        issue_op(req_t, CORE_FLUSH, a1, '0, rdata, hit);
        issue_op(chk_t, CORE_LOAD,  a1, '0, rdata, hit);
        if (rdata !== p1)
          $fatal(1, "[P1] H%0d L2S%0d tag1 mismatch: got=%016h exp=%016h", h, l2s, rdata[63:0], p1[63:0]);
      end
    end
    check_no_faults("P1");
    $display("[PASS] Phase 1: All 4 homes x 8 L2 sets x tags 0..1 dirty WB/flush/readback verified.");

    // ------------------------------------------------------------------
    // Phase 2: CORE_FLUSH across all 4 stable L1 states (I, S, E, M)
    // ------------------------------------------------------------------
    for (int t = 0; t < TILE_COUNT; t++) begin
      af   = mk_addr(0, t, 3, t);
      gold = {8{64'h1234_5678_9ABC_DEF0}} ^ {8{32'(t), 32'(~t)}};
      issue_op(t, CORE_FLUSH, af, '0, rdata, hit);
      issue_op(t, CORE_LOAD,  af, '0, rdata, hit);
      issue_op(t, CORE_FLUSH, af, '0, rdata, hit);
      issue_op((t + 1) & 3, CORE_LOAD, af, '0, rdata, hit);
      issue_op(t,           CORE_LOAD, af, '0, rdata, hit);
      issue_op(t, CORE_FLUSH, af, '0, rdata, hit);
      issue_op(t, CORE_STORE, af, gold, rdata, hit);
      issue_op(t, CORE_FLUSH, af, '0,   rdata, hit);
      issue_op((t + 2) & 3, CORE_LOAD, af, '0, rdata, hit);
      if (rdata !== gold)
        $fatal(1, "[P2] T%0d flush-from-M mismatch: got=%016h exp=%016h", t, rdata[63:0], gold[63:0]);
    end
    check_no_faults("P2");
    $display("[PASS] Phase 2: CORE_FLUSH across I/S/E/M verified on all 4 tiles.");

    // ------------------------------------------------------------------
    // Phase 3: DIR_EVICT (INV_SHARERS, RECALL_OWNER, WRITE_BACK) & L2 wr_evict
    //          on ALL 4 Home tiles (H0..H3) using colliding tags in L2 Set 0.
    //          Note: tags >= 2 sit at addr >= 16384 (exercises in_window==0).
    // ------------------------------------------------------------------
    for (int h = 0; h < TILE_COUNT; h++) begin
      for (int tg = 0; tg < 6; tg++) begin
        ae = mk_addr(tg, h, 0, tg[1:0]);
        issue_op((h + 0) & 3, CORE_LOAD, ae, '0, rdata, hit);
        issue_op((h + 1) & 3, CORE_LOAD, ae, '0, rdata, hit);
        issue_op((h + 2) & 3, CORE_LOAD, ae, '0, rdata, hit);
      end
      for (int tg = 8; tg < 16; tg++) begin
        am = mk_addr(tg, h, 0, tg[1:0]);
        pm = {8{32'(h * 16 + tg), 32'hCAFE_0000 | 32'(tg)}};
        issue_op((h + (tg & 3)) & 3, CORE_STORE, am, pm, rdata, hit);
      end
      for (int tg = 16; tg < 24; tg++) begin
        ax = mk_addr(tg, h, 0, tg[1:0]);
        issue_op((h + (tg & 3)) & 3, CORE_LOAD, ax, '0, rdata, hit);
      end
      ac   = mk_addr(0, h, 0, 0);
      gold = {8{64'h0F0F_F0F0_5A5A_A5A5}} ^ {8{64'(h)}};
      issue_op(h, CORE_STORE, ac, gold, rdata, hit);
      issue_op((h + 3) & 3, CORE_LOAD, ac, '0, rdata, hit);
      if (rdata !== gold)
        $fatal(1, "[P3] H%0d post-evict coherence mismatch: got=%016h exp=%016h", h, rdata[63:0], gold[63:0]);
    end
    check_no_faults("P3");
    $display("[PASS] Phase 3: DIR_EVICT (INV_SHARERS / RECALL_OWNER / WRITE_BACK) & L2 wr_evict exercised on H0..H3.");

    // ------------------------------------------------------------------
    // Phase 4: Backing memory backpressure (stalled_rd & stalled_wr) on ALL 4 homes
    // Deterministically holds mem_stall_mask[h]=1 UNTIL mem_rd[h]/mem_wr[h] is
    // sampled HIGH while mem_ready[h]==0 (closes cp_mem_rd_wr_rdy.stalled_rd/wr).
    // ------------------------------------------------------------------
    for (int h = 0; h < TILE_COUNT; h++) begin
      // 4a. stalled_rd: cold read miss to an uncached line while mem_ready[h]=0
      ard = mk_addr(2, h, 6, 1);
      mem_stall_mask[h] = 1'b1;
      fork
        begin
          wait_c = 0;
          while (!mem_rd[h] && wait_c < 400) begin
            @(posedge clk);
            wait_c = wait_c + 1;
          end
          repeat (4) @(posedge clk);
          mem_stall_mask[h] = 1'b0;
        end
        begin
          issue_op((h + 1) & 3, CORE_LOAD, ard, '0, rdata, hit);
        end
      join
      if (!saw_stalled_rd[h])
        $fatal(1, "[P4a] H%0d did not observe stalled_rd (mem_rd=1, mem_wr=0, mem_ready=0)", h);

      // 4b. stalled_wr: populate 5 colliding dirty lines in L2 set 7 so dirty
      // victim writeback asserts mem_wr[h]=1 while mem_stall_mask[h]=1.
      for (int tg = 0; tg < 4; tg++) begin
        awr  = mk_addr(tg, h, 7, tg[1:0]);
        gold = {8{64'hA5A5_5A5A_3C3C_C3C3}} ^ {8{32'(h * 16 + tg), 32'hDEAD_BEEF}};
        issue_op((h + 1) & 3, CORE_STORE, awr, gold, rdata, hit);
        issue_op((h + 1) & 3, CORE_FLUSH, awr, '0,   rdata, hit);
      end
      // 4b. stalled_wr: dirty L2 read-hit on tag 3 (most recently flushed MRU
      // line in L2 set 7) pushes directly to wb_* via rem_resp_hit &&
      // rem_resp_dirty WITHOUT entering S_MEM_RD, so mem_wr[h]=1 overlaps mem_ready[h]=0.
      ab   = mk_addr(3, h, 7, 3);
      gold = {8{64'hA5A5_5A5A_3C3C_C3C3}} ^ {8{32'(h * 16 + 3), 32'hDEAD_BEEF}};
      mem_stall_mask[h] = 1'b1;
      fork
        begin
          hold_c = 0;
          while (!mem_wr[h] && hold_c < 400) begin
            @(posedge clk);
            hold_c = hold_c + 1;
          end
          repeat (4) @(posedge clk);
          mem_stall_mask[h] = 1'b0;
        end
        begin
          issue_op((h + 2) & 3, CORE_LOAD, ab, '0, rdata, hit);
        end
      join
      if (rdata !== gold)
        $fatal(1, "[P4b] H%0d mem_ready=0 WB mismatch: got=%016h exp=%016h", h, rdata[63:0], gold[63:0]);
      if (!saw_stalled_wr[h])
        $fatal(1, "[P4b] H%0d did not observe stalled_wr (mem_rd=0, mem_wr=1, mem_ready=0)", h);
    end
    check_no_faults("P4");
    $display("[PASS] Phase 4: stalled_rd and stalled_wr verified on ALL 4 homes (saw_rd=%b saw_wr=%b).", saw_stalled_rd, saw_stalled_wr);

    // ------------------------------------------------------------------
    // Phase 5: 4-tile simultaneous sharing (dir_sharers == 4'b1111) on ALL 4 homes
    // Closes cp_sharers_cnt.four on T0, T1, T2, and T3.
    // ------------------------------------------------------------------
    for (int h = 0; h < TILE_COUNT; h++) begin
      ash = mk_addr(0, h, 5, 0);
      issue_op(0, CORE_LOAD, ash, '0, rdata, hit);
      issue_op(1, CORE_LOAD, ash, '0, rdata, hit);
      issue_op(2, CORE_LOAD, ash, '0, rdata, hit);
      issue_op(3, CORE_LOAD, ash, '0, rdata, hit);
      if (!saw_4share[h])
        $fatal(1, "[P5] H%0d did not observe 4 sharers (dir_sharers==4'b1111 while dir_valid=1)", h);
      // Also exercise 4-sharer invalidation upgrade (SM->M)
      issue_op(h, CORE_STORE, ash, PAT_55 ^ {8{64'(h)}}, rdata, hit);
    end
    check_no_faults("P5");
    $display("[PASS] Phase 5: 4-tile sharing (cp_sharers_cnt.four) verified on ALL 4 homes (saw=%b).", saw_4share);

    // ------------------------------------------------------------------
    // Phase 6: Multi-tile concurrent bursts (same home & cross-mesh XY routes)
    // Exercises intra_tile_mux RR, router port arbitration & credit flow.
    // ------------------------------------------------------------------
    for (int round = 0; round < 8; round++) begin
      for (int t = 0; t < TILE_COUNT; t++) begin
        dst_h       = (round + t) & 3;
        b_ops[t]    = round[0] ? ((t[0]) ? CORE_STORE : CORE_LOAD) : CORE_STORE;
        b_addrs[t]  = mk_addr(0, dst_h, round & 7, t & 3);
        b_wdatas[t] = (t[0] ? PAT_55 : PAT_AA) ^ {8{32'(round), 32'(t * 17)}};
      end
      run_concurrent_burst(b_ops, b_addrs, b_wdatas);
    end
    check_no_faults("P6");
    $display("[PASS] Phase 6: Concurrent 4-tile cross-mesh bursts verified.");

    // ------------------------------------------------------------------
    // Phase 7: Full 4-tile L1/L2 flush + final toggle sweep on data buses
    // ------------------------------------------------------------------
    for (int h = 0; h < TILE_COUNT; h++) begin
      for (int l2s = 0; l2s < 8; l2s++) begin
        af = mk_addr(0, h, l2s, l2s[1:0]);
        issue_op((h + 1) & 3, CORE_STORE, af, PAT_FF, rdata, hit);
        issue_op((h + 1) & 3, CORE_STORE, af, PAT_00, rdata, hit);
        issue_op((h + 1) & 3, CORE_FLUSH, af, '0,     rdata, hit);
      end
    end
    check_no_faults("P7");

    $display("TB_MESH_COV_EXTRA PASSED: DIR_EVICT(H0..H3), L2 wr_evict, FLUSH(I/S/E/M), stalled_rd=%b, stalled_wr=%b, 4share=%b.",
             saw_stalled_rd, saw_stalled_wr, saw_4share);
    $finish;
  end
endmodule
