`timescale 1ns/1ps
// tb_independent.sv - independent 2x2 coherence testbench.
// Written from scratch (own stimulus, own golden scoreboard, own monitors).
// Plusargs: +SEED=<n>  +OPS=<n>  +MODE=<bitmask>  +MEM_STRESS
//   MODE bit0: directed basic   bit1: false sharing   bit2: all tiles one line
//   MODE bit3: random traffic   bit4: reset in traffic bit5: memory-busy stress
//   MODE bit6: L2 dirty victim  bit7: concurrent 4-tile stress + backpressure
module tb_independent;
  import tile_pkg::*;

  logic clk = 1'b0;
  always #5 clk = ~clk;
  logic rst_n = 1'b0;

  logic [3:0]                core_req_valid;
  logic [3:0]                core_req_ready;
  logic [3:0][1:0]           core_req_type;
  logic [3:0]                core_req_is_write;
  logic [3:0][31:0]          core_req_addr;
  logic [3:0][511:0]         core_req_wdata;
  logic [3:0]                core_evict_valid;
  logic [3:0]                core_rsp_valid;
  logic [3:0][511:0]         core_rsp_rdata;
  logic [3:0]                core_rsp_hit;
  logic [3:0]                core_rsp_ack;

  logic [3:0]                mem_rd, mem_wr;
  logic [3:0]                mem_ready;
  logic [3:0][31:0]          mem_addr;
  logic [3:0][511:0]         mem_wdata, mem_rdata;

  logic [3:0][3:0]           ovf_l1, ovf_dir, ovf_nic, len_mismatch;
  logic [3:0]                rx_oflow, nic_len_mismatch, nic_vc_mismatch;
  logic [3:0][3:0][3:0]      nic_credit;
  logic [3:0][4:0][3:0][3:0] router_credit;
  logic [3:0][3:0]           mesi_state;
  logic [3:0][2:0]           dir_state;
  logic [3:0][1:0]           dir_owner;
  logic [3:0][3:0]           dir_sharers;
  logic [3:0]                dir_valid;
  logic [3:0][3:0][3:0]      mesh_in_credit_ret;

  mesh_top dut (.*);

  // Backing memories.  mem_ready is driven by the testbench so the memory can
  // be held busy (write-back queue stress).
  logic mem_stall = 1'b0;
  assign mem_ready = mem_stall ? 4'b0000 : 4'b1111;

  for (genvar t = 0; t < TILE_COUNT; t++) begin : g_mem
    fpga_mem #(.MEM_LINES(512)) u_mem (
      .clk(clk), .rst_n(rst_n),
      .mem_rd(mem_rd[t]), .mem_wr(mem_wr[t]), .mem_addr(mem_addr[t]),
      .mem_wdata(mem_wdata[t]), .mem_rdata(mem_rdata[t]), .mem_ready()
    );
  end

  // ---------------- golden scoreboard ----------------
  // One entry per 64B line, only addresses below 32 KB are used.
  logic [511:0] gold [0:511];
  int n_reads = 0, n_writes = 0, n_flushes = 0;

  function automatic int line_idx(input logic [31:0] a);
    line_idx = int'(a[14:6]);
  endfunction

  task automatic check_health(input string where);
    if (|ovf_l1 || |ovf_dir || |ovf_nic || |len_mismatch || |rx_oflow ||
        |nic_len_mismatch || |nic_vc_mismatch)
      $fatal(1, "[%s] protocol health fault: ovf_l1=%b ovf_dir=%b ovf_nic=%b len_mm=%b rx_ovf=%b nic_len=%b nic_vc=%b",
             where, ovf_l1, ovf_dir, ovf_nic, len_mismatch, rx_oflow, nic_len_mismatch, nic_vc_mismatch);
  endtask

  // deterministic 32-bit LFSR
  logic [31:0] rng = 32'hC0FF_EE01;
  function automatic logic [31:0] rnd();
    rnd = rng;
    rng = {rng[30:0], rng[31] ^ rng[21] ^ rng[1] ^ rng[0]};
  endfunction

  int MAX_WAIT = 20000;
  bit stall_en = 1'b0;

`define DUMP_T(T) \
        $display("  T%0d mesi=%0d dir_state=%0d owner=%0d sharers=%04b valid=%0d bp=%0d brv=%b bru=%b rtry=%b adp_rsp=%b adp_st=%0d txo=%b", \
                 T, mesi_state[T], dir_state[T], dir_owner[T], dir_sharers[T], dir_valid[T], \
                 dut.g_tile[T].u_cpu_tile.u_dir.bank_pending, dut.g_tile[T].u_cpu_tile.u_dir.bank_rsp_valid, \
                 dut.g_tile[T].u_cpu_tile.u_dir.bank_rsp_used, dut.g_tile[T].u_cpu_tile.u_dir.retry_cycle, \
                 dut.g_tile[T].u_cpu_tile.u_adp.rsp_valid, dut.g_tile[T].u_cpu_tile.u_adp.state, \
                 dut.g_tile[T].u_cpu_tile.u_dir.tx_oflow_o);

  // ---------------- core transaction ----------------
  // Drives a true AXI-style Ready/Valid Core<->L1 transaction: holds valid and
  // payload stable until sampled with core_req_ready at posedge clk, deasserts
  // core_req_valid on the following negedge, and waits for core_rsp_valid.
  task automatic op(input int t, input logic [1:0] typ, input bit isw,
                    input logic [31:0] a, input logic [511:0] wd,
                    output logic [511:0] rd, output bit hit);
    int g;
    int stall;
    stall = stall_en ? int'(rnd()) % 4 : 0;
    repeat (stall) @(negedge clk);
    @(negedge clk);
    core_req_valid[t]    = 1'b1;
    core_req_type[t]     = typ;
    core_req_is_write[t] = isw;
    core_req_addr[t]     = a;
    core_req_wdata[t]    = wd;
    g = 0;
    do begin
      @(posedge clk);
      g = g + 1;
      if (g > MAX_WAIT) begin
        `DUMP_T(0)
        `DUMP_T(1)
        `DUMP_T(2)
        `DUMP_T(3)
        $fatal(1, "timeout ready t=%0d addr=%08h type=%0d is_write=%b", t, a, typ, isw);
      end
    end while (!core_req_ready[t]);
    @(negedge clk);
    core_req_valid[t] = 1'b0;
    g = 0;
    while (!core_rsp_valid[t]) begin
      @(negedge clk);
      g = g + 1;
      if (g > MAX_WAIT) begin
        `DUMP_T(0)
        `DUMP_T(1)
        `DUMP_T(2)
        `DUMP_T(3)
        $fatal(1, "timeout rsp t=%0d addr=%08h type=%0d is_write=%b", t, a, typ, isw);
      end
    end
    rd  = core_rsp_rdata[t];
    hit = core_rsp_hit[t];
    if (!core_rsp_ack[t]) $fatal(1, "missing ack t=%0d addr=%08h", t, a);
    @(negedge clk);
  endtask

  task automatic wr(input int t, input logic [31:0] a, input logic [63:0] w64);
    logic [511:0] rd; bit hit; int i;
    i = line_idx(a);
    op(t, 2'd1, 1'b1, a, {8{w64}}, rd, hit);
    gold[i] = {8{w64}};
    n_writes++;
    check_health($sformatf("wr t%0d %08h", t, a));
  endtask

  task automatic rd_expect(input int t, input logic [31:0] a);
    logic [511:0] rd; bit hit; int i;
    i = line_idx(a);
    op(t, 2'd0, 1'b0, a, '0, rd, hit);
    if (rd !== gold[i])
      $fatal(1, "READ MISMATCH t=%0d addr=%08h got=%016h exp=%016h (hit=%b)",
             t, a, rd[63:0], gold[i][63:0], hit);
    n_reads++;
    check_health($sformatf("rd t%0d %08h", t, a));
  endtask

  task automatic flush(input int t, input logic [31:0] a);
    logic [511:0] rd; bit hit;
    op(t, 2'd2, 1'b0, a, '0, rd, hit);
    n_flushes++;
    check_health($sformatf("flush t%0d %08h", t, a));
  endtask

  // =====================================================================
  // Monitors
  // =====================================================================
  // Single-writer: scan every L1 way of every tile. A line may have at most
  // one exclusive (E/M) holder, and no exclusive holder may coexist with a
  // shared copy.
  int excl_owner [logic [31:0]];
  int shared_cnt [logic [31:0]];

`define SW_SCAN(T) \
  for (int s = 0; s < L1_SETS; s++) begin \
    for (int w = 0; w < L1_WAYS; w++) begin \
      if (dut.g_tile[T].u_cpu_tile.u_l1.way_valid[s][w]) begin \
        st = dut.g_tile[T].u_cpu_tile.u_l1.way_state[s][w]; \
        ln = {dut.g_tile[T].u_cpu_tile.u_l1.way_tag[s][w], s[L1_SET_W-1:0], {OFFSET_W{1'b0}}}; \
        if (st == L1_E || st == L1_M) begin \
          if ((excl_owner.exists(ln) != 0) && excl_owner[ln] != T) \
            $fatal(1, "SINGLE-WRITER violated: line %08h owned by T%0d and T%0d", ln, excl_owner[ln], T); \
          if ((shared_cnt.exists(ln) != 0) && shared_cnt[ln] > 0) \
            $fatal(1, "SINGLE-WRITER violated: line %08h exclusive in T%0d with %0d shared copies", ln, T, shared_cnt[ln]); \
          excl_owner[ln] = T; \
        end else if (st == L1_S) begin \
          if (excl_owner.exists(ln) != 0) \
            $fatal(1, "SINGLE-WRITER violated: line %08h shared in T%0d while exclusive in T%0d", ln, T, excl_owner[ln]); \
          shared_cnt[ln] = (shared_cnt.exists(ln) != 0) ? shared_cnt[ln] + 1 : 1; \
        end \
      end \
    end \
  end

  l1_state_t st;
  logic [31:0] ln;
  int bp_max = 0;

  always @(posedge clk) begin
    if (rst_n) begin
      excl_owner.delete();
      shared_cnt.delete();
      `SW_SCAN(0)
      `SW_SCAN(1)
      `SW_SCAN(2)
      `SW_SCAN(3)
      // No dropped messages: directory TX overflow, L2 adapter overflow
`define CHK_OVF(T) \
      if (dut.g_tile[T].u_cpu_tile.u_dir.tx_oflow_o) \
        $fatal(1, "MESSAGE DROPPED: dir TX overflow at tile %0d", T); \
      if (dut.g_tile[T].u_cpu_tile.u_adp.ovf) \
        $fatal(1, "MESSAGE DROPPED: L2 adapter overflow at tile %0d", T); \
      if (int'(dut.g_tile[T].u_cpu_tile.u_dir.bank_pending) > bp_max) \
        bp_max = int'(dut.g_tile[T].u_cpu_tile.u_dir.bank_pending); \
      if (dut.g_tile[T].u_cpu_tile.u_dir.bank_pending >= 4'd15) \
        $fatal(1, "BANK SCOREBOARD overflow at tile %0d", T);
      `CHK_OVF(0)
      `CHK_OVF(1)
      `CHK_OVF(2)
      `CHK_OVF(3)
    end
  end

  // Protocol check: Core<->L1 ready/valid stability & no premature response while stalled
  logic [3:0]        prev_stall_q;
  logic [3:0][1:0]   prev_type_q;
  logic [3:0]        prev_we_q;
  logic [3:0][31:0]  prev_addr_q;
  always @(posedge clk or negedge rst_n) begin
    if (!rst_n) begin
      prev_stall_q <= '0;
      prev_type_q  <= '0;
      prev_we_q    <= '0;
      prev_addr_q  <= '0;
    end else begin
      for (int t = 0; t < 4; t++) begin
        if (prev_stall_q[t]) begin
          if (!core_req_valid[t])
            $fatal(1, "PROTOCOL VIOLATION: core_req_valid[%0d] dropped before core_req_ready", t);
          if (core_req_type[t] != prev_type_q[t] || core_req_is_write[t] != prev_we_q[t] ||
              core_req_addr[t] != prev_addr_q[t])
            $fatal(1, "PROTOCOL VIOLATION: core_req[%0d] changed while stalled", t);
        end
        prev_stall_q[t] <= core_req_valid[t] && !core_req_ready[t];
        prev_type_q[t]  <= core_req_type[t];
        prev_we_q[t]    <= core_req_is_write[t];
        prev_addr_q[t]  <= core_req_addr[t];
      end
    end
  end

  // memory-busy background stress
  bit mem_stress = 1'b0;
  bit mem_hold   = 1'b0;
  always @(posedge clk) begin
    if (mem_hold) begin
      mem_stall <= 1'b1;
    end else if (mem_stress) begin
      mem_stall <= 1'b1;
      repeat (30) @(posedge clk);
      mem_stall <= 1'b0;
      repeat (120) @(posedge clk);
    end
  end

  // =====================================================================
  // Stimulus
  // =====================================================================
  int seed_arg = 1, ops_arg = 600, mode_arg = 32'hFF;

  initial begin
    core_req_valid   = '0; core_req_type = '0; core_req_is_write = '0;
    core_req_addr    = '0; core_req_wdata = '0; core_evict_valid = '0;
    for (int i = 0; i < 512; i++) gold[i] = '0;
    void'($value$plusargs("SEED=%d", seed_arg));
    void'($value$plusargs("OPS=%d", ops_arg));
    void'($value$plusargs("MODE=%d", mode_arg));
    rng = 32'(seed_arg) * 32'h9E37_79B9 + 32'hC0FF_EE01;
    if ($test$plusargs("MEM_STRESS")) mem_stress = 1'b1;

    repeat (5) @(posedge clk);
    rst_n = 1'b1;
    repeat (3) @(posedge clk);

    // bit0 - directed basics
    if (mode_arg[0]) begin
      // all four home tiles: write on one tile, read on the others
      for (int h = 0; h < 4; h++) begin
        wr((h + 1) % 4, 32'(h << 11) + 32'h0040, 64'hA000_0000_0000_0000 | 64'(h));
        rd_expect((h + 2) % 4, 32'(h << 11) + 32'h0040);
        rd_expect((h + 3) % 4, 32'(h << 11) + 32'h0040);
      end
      // dirty owner -> forward to readers -> invalidation on writer
      wr(0, 32'h0000_0080, 64'h1111_2222_3333_4444);
      rd_expect(1, 32'h0000_0080);
      rd_expect(2, 32'h0000_0080);
      rd_expect(3, 32'h0000_0080);
      wr(3, 32'h0000_0080, 64'h5555_6666_7777_8888);
      rd_expect(0, 32'h0000_0080);
      rd_expect(1, 32'h0000_0080);
      rd_expect(2, 32'h0000_0080);
      // L1 set-conflict evictions
      for (int k = 0; k < 8; k++)
        wr(0, 32'((k * 8) << 8), 64'hE000_0000_0000_0000 | 64'(k));
      for (int k = 0; k < 8; k++)
        rd_expect(1, 32'((k * 8) << 8));
      // L2 victim evictions (40 lines in home 0, bank has 32)
      for (int k = 0; k < 40; k++)
        wr(k % 4, 32'(k << 6), 64'hD000_0000_0000_0000 | 64'(k));
      for (int k = 0; k < 40; k++)
        rd_expect((k + 2) % 4, 32'(k << 6));
      // flush
      wr(2, 32'h0000_0C00, 64'hF00D_F00D_F00D_F00D);
      flush(2, 32'h0000_0C00);
      rd_expect(3, 32'h0000_0C00);
    end

    // bit1 - false sharing: different lines, same L1 set / same L2 set
    if (mode_arg[1]) begin
      // 0x40 and 0x840: same L1 set (1) and same L2 set (0), different home
      wr(0, 32'h0000_0040, 64'hF5F5_0000_0000_0001);
      wr(1, 32'h0000_0840, 64'hF5F5_0000_0000_0002);
      for (int i = 0; i < 6; i++) begin
        wr(0, 32'h0000_0040, 64'hF5F5_0000_0000_0001 | 64'(i));
        wr(1, 32'h0000_0840, 64'hF5F5_0000_0000_0002 | 64'(i));
      end
      rd_expect(2, 32'h0000_0040);
      rd_expect(3, 32'h0000_0840);
      // 0x40 and 0x440: same L1 set, same home, different L2 set
      wr(2, 32'h0000_0440, 64'hF5F5_0000_0000_0003);
      for (int i = 0; i < 4; i++) begin
        wr(0, 32'h0000_0040, 64'hF5F5_0000_0000_0001 | 64'(i));
        wr(2, 32'h0000_0440, 64'hF5F5_0000_0000_0003 | 64'(i));
      end
      rd_expect(1, 32'h0000_0040);
      rd_expect(3, 32'h0000_0440);
    end

    // bit2 - all tiles hammer one address
    if (mode_arg[2]) begin
      for (int i = 0; i < 8; i++)
        wr(i % 4, 32'h0000_0100, 64'hC0DE_0000_0000_0000 | 64'(i));
      for (int t = 0; t < 4; t++)
        rd_expect(t, 32'h0000_0100);
    end

    // bit3 - random mixed traffic
    if (mode_arg[3]) begin
      stall_en = 1'b1;
      for (int i = 0; i < ops_arg; i++) begin
        int t; int l; logic [31:0] a; logic [31:0] r;
        r = rnd();
        t = int'(r[1:0]);
        l = int'(r[8:2]) % 128;
        a = 32'(l << 6);
        if (r[15:14] == 2'b11)      flush(t, a);
        else if (r[15])            wr(t, a, {r[31:0], 32'(i)});
        else                       rd_expect(t, a);
      end
      stall_en = 1'b0;
    end

    // bit5 - memory busy stress (write-back queue)
    // All 128 lines are homed at tile 0 and collide in its 32-line L2 bank,
    // while the memory is held busy, so dirty victims fill the write-back queue.
    if (mode_arg[5]) begin
      mem_stress = 1'b1;
      for (int k = 0; k < 128; k++)
        wr(k % 4, 32'((k / 32) * 32'h2000) + 32'((k % 32) << 6), 64'hB00B_0000_0000_0000 | 64'(k));
      for (int k = 0; k < 128; k++)
        rd_expect((k + 1) % 4, 32'((k / 32) * 32'h2000) + 32'((k % 32) << 6));
      // Hold memory busy continuously and flush dirty lines that force L2
      // victim write-backs: the write-back queue must backpressure, not drop.
      mem_hold = 1'b1;
      repeat (5) @(posedge clk);
      for (int k = 0; k < 8; k++)
        flush(k % 4, 32'((k / 32) * 32'h2000) + 32'((k % 32) << 6));
      // Four tiles miss into the same bank at once: four victim write-backs
      // with no drain while memory is held.
      stall_en = 1'b0;
      begin
        logic [3:0]        req_pend, rsp_pend;
        logic [3:0][31:0]  c_addr;
        logic [3:0][63:0]  c_w64;
        int                cy;
        c_addr[0] = 32'h0000_0000; c_w64[0] = 64'h7700_0000_0000_0000;
        c_addr[1] = 32'h0000_0040; c_w64[1] = 64'h7700_0000_0000_0001;
        c_addr[2] = 32'h0000_0080; c_w64[2] = 64'h7700_0000_0000_0002;
        c_addr[3] = 32'h0000_00C0; c_w64[3] = 64'h7700_0000_0000_0003;
        req_pend = 4'b1111;
        rsp_pend = 4'b1111;
        cy       = 0;
        @(negedge clk);
        for (int t = 0; t < 4; t++) begin
          core_req_valid[t]    = 1'b1;
          core_req_type[t]     = 2'd1;
          core_req_is_write[t] = 1'b1;
          core_req_addr[t]     = c_addr[t];
          core_req_wdata[t]    = {8{c_w64[t]}};
        end
        while (req_pend != 4'b0000 || rsp_pend != 4'b0000) begin
          @(posedge clk);
          cy = cy + 1;
          if (cy == 100) mem_hold = 1'b0;
          for (int t = 0; t < 4; t++) begin
            if (req_pend[t] && core_req_ready[t]) req_pend[t] = 1'b0;
          end
          @(negedge clk);
          for (int t = 0; t < 4; t++) begin
            if (!req_pend[t]) core_req_valid[t] = 1'b0;
            if (rsp_pend[t] && core_rsp_valid[t]) begin
              if (!core_rsp_ack[t]) $fatal(1, "missing ack t=%0d addr=%08h", t, c_addr[t]);
              rsp_pend[t] = 1'b0;
              gold[line_idx(c_addr[t])] = {8{c_w64[t]}};
              n_writes++;
            end
          end
          if (cy > MAX_WAIT) $fatal(1, "timeout MODE5 concurrent 4-tile stall req=%b rsp=%b", req_pend, rsp_pend);
        end
        mem_hold = 1'b0;
        check_health("mode5_conc");
      end
      repeat (300) @(posedge clk);
      for (int k = 0; k < 8; k++)
        rd_expect((k + 3) % 4, 32'((k / 32) * 32'h2000) + 32'((k % 32) << 6));
      mem_stress = 1'b0;
      repeat (200) @(posedge clk);
    end

    // bit6 - dirty L2 victim write-back: 40 lines homed at tile 0 written
    // only by tile 0 (the 32-line bank evicts 8), then read by tile 1, which
    // never touched them: the evicted lines can only come from the tap.
    if (mode_arg[6]) begin
      for (int k = 0; k < 40; k++)
        wr(0, 32'((200 + k) << 6), 64'hACED_0000_0000_0000 | 64'(k));
      for (int k = 0; k < 8; k++)
        rd_expect(1, 32'((200 + k) << 6));
    end

    // bit7 - concurrent 4-tile stress with backpressure + interleaved flushes:
    // Four tiles run simultaneous per-tile transactions hitting shared home
    // directories (tile 0 and all homes), L1 set conflicts, and L2 evictions
    // at once, plus back-to-back flush requests under contention.
    if (mode_arg[7]) begin : b_conc
      int    per_tile_ops;
      bit    line_busy [0:511];
      for (int i = 0; i < 512; i++) line_busy[i] = 1'b0;
      per_tile_ops = (ops_arg < 160) ? 40 : (ops_arg / 4);
      stall_en = 1'b1;
      fork
        for (int th = 0; th < 4; th++) begin : b_worker
          automatic int t = th;
          automatic logic [31:0] prng = 32'(seed_arg) * 32'h9E37_79B9 + 32'((t + 1) * 32'h0101_0003);
          for (int step = 0; step < per_tile_ops; step++) begin
            int idx;
            logic [31:0] a;
            logic [511:0] rdat;
            bit rhit;
            prng = {prng[30:0], prng[31] ^ prng[21] ^ prng[1] ^ prng[0]};
            // Pick a line in [0..63] (all homes + L1/L2 conflicts) not held by another thread
            idx = int'(prng[5:0]);
            while (line_busy[idx]) begin
              @(negedge clk);
              idx = (idx + 1) & 63;
            end
            line_busy[idx] = 1'b1;
            a = 32'(idx << 6);
            if (prng[15:14] == 2'b11) begin
              op(t, 2'd2, 1'b0, a, '0, rdat, rhit);
              n_flushes++;
            end else if (prng[15]) begin
              op(t, 2'd1, 1'b1, a, {8{prng, 32'((t << 16) | step)}}, rdat, rhit);
              gold[idx] = {8{prng, 32'((t << 16) | step)}};
              n_writes++;
            end else begin
              op(t, 2'd0, 1'b0, a, '0, rdat, rhit);
              if (rdat !== gold[idx])
                $fatal(1, "CONCURRENT READ MISMATCH t=%0d addr=%08h got=%016h exp=%016h",
                       t, a, rdat[63:0], gold[idx][63:0]);
              n_reads++;
            end
            line_busy[idx] = 1'b0;
          end
        end
      join
      stall_en = 1'b0;
      check_health("concurrent");
    end

    // bit4 - reset in traffic, run last (reset discards dirty state)
    if (mode_arg[4]) begin
      @(negedge clk);
      while (!core_req_ready[0]) @(negedge clk);
      core_req_valid[0] = 1'b1; core_req_type[0] = 2'd1; core_req_is_write[0] = 1'b1;
      core_req_addr[0] = 32'h0000_2000; core_req_wdata[0] = {8{64'hDEAD_0000_0000_0000}};
      repeat (2) @(negedge clk);
      rst_n = 1'b0;
      core_req_valid[0] = 1'b0;
      repeat (4) @(negedge clk);
      rst_n = 1'b1;
      repeat (8) @(negedge clk);
      // after reset the system must still function
      for (int i = 0; i < 512; i++) gold[i] = '0;
      wr(0, 32'h0000_2100, 64'h600D_0000_0000_0001);
      rd_expect(1, 32'h0000_2100);
      rd_expect(2, 32'h0000_2100);
    end

    // final sweep (skipped after the reset phase only if reset discarded data)
    if (!mode_arg[4]) begin
      for (int l = 0; l < 128; l++)
        rd_expect(int'(l) % 4, 32'(l << 6));
    end

    check_health("final");
    $display("INDEPENDENT_TB PASSED: reads=%0d writes=%0d flushes=%0d seed=%0d bank_pending_max=%0d",
             n_reads, n_writes, n_flushes, seed_arg, bp_max);
    $finish;
  end
endmodule
