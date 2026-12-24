`timescale 1ns/1ps
// tb_l1_victim.sv - unit testbench for l1_mesi_ctrl.
// Fills one L1 set with four M lines, then starts a fifth miss whose PLRU
// victim is dirty (deferred eviction).  An INV for that victim must make the
// L1 re-issue the deferred miss instead of waiting forever for a PUTACK.
module tb_l1_victim;
  import tile_pkg::*;

  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n = 0;

  logic                  core_req_valid, core_req_ready;
  core_req_e             core_req_type;
  logic                  core_req_is_write;
  logic [ADDR_W-1:0]     core_req_addr;
  logic [LINE_BITS-1:0]  core_req_wdata;
  logic                  core_evict_valid;
  logic                  core_rsp_valid;
  logic [LINE_BITS-1:0]  core_rsp_rdata;
  logic                  core_rsp_hit, core_rsp_ack;
  logic                  bank_req_valid, bank_req_is_write;
  logic [ADDR_W-1:0]     bank_req_addr;
  logic [LINE_BITS-1:0]  bank_req_wdata;
  logic [LINE_BITS/8-1:0] bank_req_wstrb;
  bank_src_e             bank_req_source;
  logic                  noc_req_valid, noc_req_ready;
  logic [FLIT_W-1:0]     noc_req_flit;
  logic                  noc_rsp_valid, noc_rsp_ready;
  logic [FLIT_W-1:0]     noc_rsp_flit;
  logic                  rx_oflow_o, abort_o;

  l1_mesi_ctrl dut (
    .clk(clk), .rst_n(rst_n), .tile_id(2'd0),
    .core_req_valid(core_req_valid), .core_req_ready(core_req_ready),
    .core_req_type(core_req_type), .core_req_is_write(core_req_is_write),
    .core_req_addr(core_req_addr), .core_req_wdata(core_req_wdata),
    .core_evict_valid(core_evict_valid),
    .core_rsp_valid(core_rsp_valid), .core_rsp_rdata(core_rsp_rdata),
    .core_rsp_hit(core_rsp_hit), .core_rsp_ack(core_rsp_ack),
    .bank_req_valid(), .bank_req_is_write(), .bank_req_addr(), .bank_req_wdata(),
    .bank_req_wstrb(), .bank_req_source(),
    .bank_rsp_valid(1'b0), .bank_rsp_rdata('0), .bank_rsp_rstrb('0), .bank_rsp_rlast(1'b0),
    .noc_req_valid(noc_req_valid), .noc_req_flit(noc_req_flit), .noc_req_ready(noc_req_ready),
    .noc_rsp_valid(noc_rsp_valid), .noc_rsp_flit(noc_rsp_flit), .noc_rsp_ready(noc_rsp_ready),
    .mesi_state(), .line_addr(), .line_data(), .vic_valid_o(), .vic_state_o(),
    .vic_addr_o(), .rx_oflow_o(rx_oflow_o), .tx_oflow_o(), .dispatch_o(), .rx_msg_o(), .abort_o(abort_o)
  );

  assign noc_req_ready = 1'b1;

  // Passive responder instance (CORE_EN = 0) for g_passive coverage
  logic              p_noc_req_valid, p_noc_req_ready;
  logic [FLIT_W-1:0] p_noc_req_flit;
  logic              p_noc_rsp_valid, p_noc_rsp_ready;
  logic [FLIT_W-1:0] p_noc_rsp_flit;
  l1_mesi_ctrl #(.CORE_EN(1'b0)) u_passive (
    .clk(clk), .rst_n(rst_n), .tile_id(2'd1),
    .core_req_valid(1'b0), .core_req_ready(), .core_req_type(CORE_LOAD),
    .core_req_is_write(1'b0), .core_req_addr('0), .core_req_wdata('0),
    .core_evict_valid(1'b0),
    .core_rsp_valid(), .core_rsp_rdata(), .core_rsp_hit(), .core_rsp_ack(),
    .bank_req_valid(), .bank_req_is_write(), .bank_req_addr(), .bank_req_wdata(),
    .bank_req_wstrb(), .bank_req_source(),
    .bank_rsp_valid(1'b0), .bank_rsp_rdata('0), .bank_rsp_rstrb('0), .bank_rsp_rlast(1'b0),
    .noc_req_valid(p_noc_req_valid), .noc_req_flit(p_noc_req_flit), .noc_req_ready(p_noc_req_ready),
    .noc_rsp_valid(p_noc_rsp_valid), .noc_rsp_flit(p_noc_rsp_flit), .noc_rsp_ready(p_noc_rsp_ready),
    .mesi_state(), .line_addr(), .line_data(), .vic_valid_o(), .vic_state_o(),
    .vic_addr_o(), .rx_oflow_o(), .tx_oflow_o(), .dispatch_o(), .rx_msg_o(), .abort_o()
  );

  // ---------------- message capture on the L1 request port ----------------
  typedef struct { msg_type_t m; logic [31:0] addr; } sent_t;
  sent_t sentq [$];
  logic  saw_abort = 1'b0;
  always @(posedge clk) begin
    if (!rst_n) saw_abort <= 1'b0;
    else if (abort_o) saw_abort <= 1'b1;
    if (noc_req_valid && noc_req_flit[HDR_HEAD]) begin
      sent_t item;
      item.m    = decode_msg(noc_req_flit[HDR_MSG_HI:HDR_MSG_LO]);
      item.addr = noc_req_flit[HDR_ADDR_HI:HDR_ADDR_LO];
      sentq.push_back(item);
    end
  end

  // ---------------- inject a DATA packet into the L1 response port ----------------
  task automatic inject_data(input logic [31:0] a, input logic excl);
    @(negedge clk);
    noc_rsp_valid = 1'b1;
    noc_rsp_flit  = '0;
    noc_rsp_flit[HDR_DEST_HI:HDR_DEST_LO] = 8'd0;
    noc_rsp_flit[HDR_MSG_HI:HDR_MSG_LO]   = MSG_DATA;
    noc_rsp_flit[HDR_VC_HI:HDR_VC_LO]     = VC_RESP;
    noc_rsp_flit[HDR_HEAD]               = 1'b1;
    noc_rsp_flit[HDR_WE]                 = 1'b0;
    noc_rsp_flit[HDR_EXCL]               = excl;
    noc_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]  = 6'd9;
    noc_rsp_flit[HDR_ADDR_HI:HDR_ADDR_LO] = a;
    while (!noc_rsp_ready) @(negedge clk);
    @(negedge clk);
    for (int i = 0; i < 8; i++) begin
      noc_rsp_flit = 64'h1111_0000_0000_0000 | 64'(i);
      while (!noc_rsp_ready) @(negedge clk);
      @(negedge clk);
    end
    noc_rsp_valid = 1'b0;
    noc_rsp_flit  = '0;
  endtask

  // ---------------- inject a control packet (INV / PUTACK / ...) ----------------
  task automatic inject_ctrl(input msg_type_t m, input logic [31:0] a);
    @(negedge clk);
    noc_rsp_valid = 1'b1;
    noc_rsp_flit  = '0;
    noc_rsp_flit[HDR_DEST_HI:HDR_DEST_LO] = 8'd0;
    noc_rsp_flit[HDR_MSG_HI:HDR_MSG_LO]   = m;
    noc_rsp_flit[HDR_VC_HI:HDR_VC_LO]     = msg_to_vc(m);
    noc_rsp_flit[HDR_HEAD]               = 1'b1;
    noc_rsp_flit[HDR_TAIL]               = 1'b1;
    noc_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]  = 6'd1;
    noc_rsp_flit[HDR_ADDR_HI:HDR_ADDR_LO] = a;
    while (!noc_rsp_ready) @(negedge clk);
    @(negedge clk);
    noc_rsp_valid = 1'b0;
    noc_rsp_flit  = '0;
  endtask

  // ---------------- one core store, completed from the L1 side ----------------
  task automatic store_fill(input logic [31:0] a);
    int g;
    // issue the store
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_STORE;
    core_req_is_write = 1'b1;
    core_req_addr     = a;
    core_req_wdata    = {8{64'hCAFE_0000_0000_0000}};
    @(negedge clk);
    core_req_valid = 1'b0;
    // wait for GETM on the NoC request port
    g = 0;
    while (sentq.size() == 0 && g < 200) begin @(negedge clk); g++; end
    if (sentq.size() == 0 || sentq[0].m != MSG_GETM) $fatal(1, "no GETM for %08h", a);
    sentq.pop_front();
    // deliver DATA (exclusive) and consume the UNBLOCK that follows
    inject_data(a, 1'b1);
    g = 0;
    while ((sentq.size() == 0 || sentq[0].m != MSG_UNBLOCK) && g < 200) begin @(negedge clk); g++; end
    if (sentq.size() > 0 && sentq[0].m == MSG_UNBLOCK) sentq.pop_front();
    repeat (2) @(negedge clk);
  endtask

  int fails = 0;
  task automatic check(input string name, input bit ok);
    if (!ok) begin fails++; $display("[FAIL] %s", name); end
    else $display("[PASS] %s", name);
  endtask

  initial begin
    core_req_valid = 0; core_req_type = CORE_LOAD; core_req_is_write = 0;
    core_req_addr = '0; core_req_wdata = '0; core_evict_valid = 0;
    noc_rsp_valid = 0; noc_rsp_flit = '0;
    p_noc_req_ready = 1'b1; p_noc_rsp_valid = 1'b0; p_noc_rsp_flit = '0;
    repeat (3) @(posedge clk);
    rst_n = 1;

    // four M lines in L1 set 0
    store_fill(32'h0000_0000);
    store_fill(32'h0000_0100);
    store_fill(32'h0000_0200);
    store_fill(32'h0000_0300);

    // fifth miss: the PLRU victim (way 0, addr 0) is dirty -> deferred
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_LOAD;
    core_req_is_write = 1'b0;
    core_req_addr     = 32'h0000_0400;
    @(negedge clk);
    core_req_valid = 1'b0;
    begin
      int g;
      g = 0;
      while ((sentq.size() == 0 || sentq[0].m != MSG_PUTM) && g < 200) begin @(negedge clk); g++; end
      check("conflict victim released with PUTM", sentq.size() > 0 && sentq[0].m == MSG_PUTM);
      if (sentq.size() > 0) sentq.pop_front();
    end

    // INV for the victim: the deferred GETS must be re-issued
    inject_ctrl(MSG_INV, 32'h0000_0000);
    begin
      int g;
      bit got;
      got = 0;
      g = 0;
      while (!got && g < 300) begin
        @(negedge clk); g++;
        foreach (sentq[i]) if (sentq[i].m == MSG_GETS && sentq[i].addr == 32'h0000_0400) got = 1;
      end
      check("deferred miss re-issued after INV on the victim", got);
    end

    // Deliver DATA to finish the fifth miss cleanly
    inject_data(32'h0000_0400, 1'b0);
    repeat (8) @(negedge clk);

    // T2: RX backpressure (noc_rsp_ready) must drop low when rx_pending is stalled
    // and never set rx_oflow_o if a new packet is presented while stalled.
    force dut.tx_cnt  = 3'd4;
    force dut.tx_busy = 1'b0;
    inject_ctrl(MSG_INV, 32'h0000_0100); // sends PUTM+INVACK -> stalls on tx_cnt==4
    @(negedge clk);
    check("noc_rsp_ready deasserts while rx_pending awaits dispatch", noc_rsp_ready == 1'b0);

    // T3: CORE_FLUSH presented while rx_pending == 1 (core_req_ready == 0) must NOT
    // execute prematurely or starve rx_pending; must complete only after ready returns.
    core_req_valid    = 1'b1;
    core_req_type     = CORE_FLUSH;
    core_req_is_write = 1'b0;
    core_req_addr     = 32'h0000_0400;
    repeat (3) begin
      @(posedge clk);
      if (core_rsp_valid) begin fails++; $display("[FAIL] CORE_FLUSH responded while core_req_ready==0"); end
    end
    check("CORE_FLUSH stalled cleanly while core_req_ready==0", (core_req_ready == 1'b0) && (dut.rx_pending == 1'b1));
    release dut.tx_cnt;
    release dut.tx_busy;
    begin
      int g;
      g = 0;
      while (!core_rsp_valid && g < 200) begin @(negedge clk); g++; end
      check("rx_pending dispatched and CORE_FLUSH completed cleanly with no rx_oflow",
            core_rsp_valid && !rx_oflow_o);
      @(negedge clk);
      core_req_valid = 1'b0;
    end

    // T4: Core hit/miss must not execute when tx_free < 2 (core_req_ready == 0)
    force dut.tx_cnt  = 3'd3; // tx_free == 1 -> core_req_ready == 0
    force dut.tx_busy = 1'b0;
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_LOAD;
    core_req_is_write = 1'b0;
    core_req_addr     = 32'h0000_0200; // hit in L1_M!
    repeat (3) @(posedge clk);
    check("Core hit held off when tx_free==1 (core_req_ready==0)",
          (core_req_ready == 1'b0) && (core_rsp_valid == 1'b0));
    release dut.tx_cnt;
    release dut.tx_busy;
    begin
      int g;
      g = 0;
      while (!core_rsp_valid && g < 200) begin @(negedge clk); g++; end
      check("Core hit completed once core_req_ready restored", core_rsp_valid && core_rsp_hit);
      @(negedge clk);
      core_req_valid = 1'b0;
    end

    // T5: Targeted CORE_FLUSH must flush only the requested dirty address (0x0200)
    // and leave absent address (0x0500) returning immediately without PUTM.
    sentq.delete();
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_FLUSH;
    core_req_is_write = 1'b0;
    core_req_addr     = 32'h0000_0200; // dirty line in set 0
    @(negedge clk);
    core_req_valid = 1'b0;
    begin
      int g; bit got_putm;
      g = 0; got_putm = 0;
      while (!got_putm && g < 200) begin
        @(negedge clk); g++;
        foreach (sentq[i]) if (sentq[i].m == MSG_PUTM && sentq[i].addr == 32'h0000_0200) got_putm = 1;
      end
      check("T5a targeted CORE_FLUSH issues PUTM for requested dirty addr", got_putm);
    end
    inject_ctrl(MSG_PUTACK, 32'h0000_0200);
    begin
      int g;
      g = 0;
      while (!core_rsp_valid && g < 200) begin @(negedge clk); g++; end
      check("T5b targeted CORE_FLUSH completes after PUTACK", core_rsp_valid);
    end

    // Flush of absent line 0x0500 must NOT emit PUTM
    sentq.delete();
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_FLUSH;
    core_req_is_write = 1'b0;
    core_req_addr     = 32'h0000_0500;
    @(negedge clk);
    core_req_valid = 1'b0;
    begin
      int g; bit any_putm;
      g = 0; any_putm = 0;
      while (!core_rsp_valid && g < 100) begin @(negedge clk); g++; end
      foreach (sentq[i]) if (sentq[i].m == MSG_PUTM) any_putm = 1;
      check("T5c CORE_FLUSH on absent line completes without PUTM", core_rsp_valid && !any_putm);
    end

    // T6: L1_SM_D + MSG_INV(addr_q) must cleanly demote to L1_IM_D + INVACK without abort
    // Fill set 1 (addr 0x0040) as Shared first
    sentq.delete();
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_LOAD;
    core_req_is_write = 1'b0;
    core_req_addr     = 32'h0000_0040;
    @(negedge clk);
    core_req_valid = 1'b0;
    begin
      int g;
      g = 0;
      while ((sentq.size() == 0 || sentq[0].m != MSG_GETS) && g < 200) begin @(negedge clk); g++; end
      if (sentq.size() > 0) sentq.pop_front();
    end
    inject_data(32'h0000_0040, 1'b0);
    begin
      int g;
      g = 0;
      while (!core_rsp_valid && g < 200) begin @(negedge clk); g++; end
    end
    repeat (2) @(negedge clk);

    // Now store to 0x0040 -> enters L1_SM_D and emits GETM
    sentq.delete();
    saw_abort = 1'b0;
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_STORE;
    core_req_is_write = 1'b1;
    core_req_addr     = 32'h0000_0040;
    core_req_wdata    = {8{64'hABCD_1234_5678_9ABC}};
    @(negedge clk);
    core_req_valid = 1'b0;
    begin
      int g;
      g = 0;
      while ((sentq.size() == 0 || sentq[0].m != MSG_GETM) && g < 200) begin @(negedge clk); g++; end
      if (sentq.size() > 0) sentq.pop_front();
    end
    // Concurrent INV hits 0x0040 while in L1_SM_D
    inject_ctrl(MSG_INV, 32'h0000_0040);
    begin
      int g; bit got_invack;
      g = 0; got_invack = 0;
      while (!got_invack && g < 200) begin
        @(negedge clk); g++;
        foreach (sentq[i]) if (sentq[i].m == MSG_INVACK && sentq[i].addr == 32'h0000_0040) got_invack = 1;
      end
      check("T6a L1_SM_D + MSG_INV sends INVACK without abort", got_invack && !saw_abort);
    end
    inject_data(32'h0000_0040, 1'b1);
    begin
      int g;
      g = 0;
      while (!core_rsp_valid && g < 200) begin @(negedge clk); g++; end
      check("T6b L1_SM_D->L1_IM_D store finishes cleanly upon DATA(excl=1)", core_rsp_valid && core_rsp_ack);
    end
    repeat (2) @(negedge clk);

    // T7: MSG_DATA(rx_excl == 0) in L1_IM_D must preserve wdata_q, UNBLOCK, re-issue GETM,
    // and only ack core after DATA(rx_excl == 1) arrives.
    sentq.delete();
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_STORE;
    core_req_is_write = 1'b1;
    core_req_addr     = 32'h0000_0140;
    core_req_wdata    = {8{64'h9876_5432_10FE_DCBA}};
    @(negedge clk);
    core_req_valid = 1'b0;
    begin
      int g;
      g = 0;
      while ((sentq.size() == 0 || sentq[0].m != MSG_GETM) && g < 200) begin @(negedge clk); g++; end
      sentq.delete();
    end
    inject_data(32'h0000_0140, 1'b0); // Shared DATA while store is pending!
    begin
      int g; bit got_unblock, got_retry_getm, early_rsp;
      g = 0; got_unblock = 0; got_retry_getm = 0; early_rsp = 0;
      while (!(got_unblock && got_retry_getm) && g < 200) begin
        @(negedge clk); g++;
        if (core_rsp_valid) early_rsp = 1;
        foreach (sentq[i]) begin
          if (sentq[i].m == MSG_UNBLOCK && sentq[i].addr == 32'h0000_0140) got_unblock = 1;
          if (sentq[i].m == MSG_GETM    && sentq[i].addr == 32'h0000_0140) got_retry_getm = 1;
        end
      end
      check("T7a DATA(excl=0) on store UNBLOCKs, re-issues GETM, and withholds ack",
            got_unblock && got_retry_getm && !early_rsp);
    end
    inject_data(32'h0000_0140, 1'b1);
    begin
      int g;
      g = 0;
      while (!core_rsp_valid && g < 200) begin @(negedge clk); g++; end
      check("T7b pending store acks after DATA(excl=1)", core_rsp_valid && core_rsp_ack);
    end
    repeat (2) @(negedge clk);
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_LOAD;
    core_req_is_write = 1'b0;
    core_req_addr     = 32'h0000_0140;
    @(negedge clk);
    core_req_valid = 1'b0;
    begin
      int g;
      g = 0;
      while (!core_rsp_valid && g < 50) begin @(negedge clk); g++; end
      check("T7c preserved wdata_q readable via L1 hit",
            core_rsp_valid && core_rsp_hit && (core_rsp_rdata === {8{64'h9876_5432_10FE_DCBA}}));
    end

    // ---------------------------------------------------------------
    // T8: Legacy core_evict_valid path on L1_M, L1_E, and L1_S
    // ---------------------------------------------------------------
    // T8a: 0x0000_0140 is currently in L1_M -> pulse core_evict_valid -> PUTM
    sentq.delete();
    @(negedge clk);
    core_evict_valid = 1'b1;
    @(negedge clk);
    core_evict_valid = 1'b0;
    begin
      int g; bit got_putm;
      g = 0; got_putm = 0;
      while (!got_putm && g < 100) begin
        @(negedge clk); g++;
        foreach (sentq[i]) if (sentq[i].m == MSG_PUTM && sentq[i].addr == 32'h0000_0140) got_putm = 1;
      end
      check("T8a core_evict_valid on L1_M emits PUTM", got_putm);
    end
    inject_ctrl(MSG_PUTACK, 32'h0000_0140);
    repeat (6) @(negedge clk);

    // T8b: Fill 0x0000_0240 as L1_E (excl=1 load), pulse core_evict_valid -> PUTS
    sentq.delete();
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_LOAD;
    core_req_is_write = 1'b0;
    core_req_addr     = 32'h0000_0240;
    @(negedge clk);
    core_req_valid = 1'b0;
    begin
      int g;
      g = 0;
      while ((sentq.size() == 0 || sentq[0].m != MSG_GETS) && g < 200) begin @(negedge clk); g++; end
      sentq.delete();
    end
    inject_data(32'h0000_0240, 1'b1);
    begin
      int g;
      g = 0;
      while (!core_rsp_valid && g < 200) begin @(negedge clk); g++; end
    end
    repeat (2) @(negedge clk);
    sentq.delete();
    @(negedge clk);
    core_evict_valid = 1'b1;
    @(negedge clk);
    core_evict_valid = 1'b0;
    begin
      int g; bit got_puts;
      g = 0; got_puts = 0;
      while (!got_puts && g < 100) begin
        @(negedge clk); g++;
        foreach (sentq[i]) if (sentq[i].m == MSG_PUTS && sentq[i].addr == 32'h0000_0240) got_puts = 1;
      end
      check("T8b core_evict_valid on L1_E emits PUTS", got_puts);
    end
    inject_ctrl(MSG_PUTACK, 32'h0000_0240);
    repeat (6) @(negedge clk);

    // T8c: Fill 0x0000_0340 as L1_S (excl=0 load), pulse core_evict_valid -> PUTS & L1_I
    sentq.delete();
    @(negedge clk);
    core_req_valid    = 1'b1;
    core_req_type     = CORE_LOAD;
    core_req_is_write = 1'b0;
    core_req_addr     = 32'h0000_0340;
    @(negedge clk);
    core_req_valid = 1'b0;
    begin
      int g;
      g = 0;
      while ((sentq.size() == 0 || sentq[0].m != MSG_GETS) && g < 200) begin @(negedge clk); g++; end
      sentq.delete();
    end
    inject_data(32'h0000_0340, 1'b0);
    begin
      int g;
      g = 0;
      while (!core_rsp_valid && g < 200) begin @(negedge clk); g++; end
    end
    repeat (2) @(negedge clk);
    sentq.delete();
    @(negedge clk);
    core_evict_valid = 1'b1;
    @(negedge clk);
    core_evict_valid = 1'b0;
    begin
      int g; bit got_puts;
      g = 0; got_puts = 0;
      while (!got_puts && g < 100) begin
        @(negedge clk); g++;
        foreach (sentq[i]) if (sentq[i].m == MSG_PUTS && sentq[i].addr == 32'h0000_0340) got_puts = 1;
      end
      check("T8c core_evict_valid on L1_S emits PUTS", got_puts);
    end
    repeat (4) @(negedge clk);

    // ---------------------------------------------------------------
    // T9: CORE_EN=0 passive responder (INV -> INVACK + 9-flit DATA drain)
    // ---------------------------------------------------------------
    begin
      bit saw_p_ack;
      saw_p_ack = 0;
      // Send 1-flit MSG_INV
      @(negedge clk);
      p_noc_rsp_valid = 1'b1;
      p_noc_rsp_flit  = '0;
      p_noc_rsp_flit[HDR_DEST_HI:HDR_DEST_LO] = 8'd1;
      p_noc_rsp_flit[HDR_MSG_HI:HDR_MSG_LO]   = MSG_INV;
      p_noc_rsp_flit[HDR_VC_HI:HDR_VC_LO]     = VC_INV;
      p_noc_rsp_flit[HDR_HEAD]                = 1'b1;
      p_noc_rsp_flit[HDR_TAIL]                = 1'b1;
      p_noc_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]   = 6'd1;
      p_noc_rsp_flit[HDR_ADDR_HI:HDR_ADDR_LO] = 32'h0000_0440;
      @(posedge clk);
      @(negedge clk);
      p_noc_rsp_valid = 1'b0;
      repeat (6) begin
        @(posedge clk);
        if (p_noc_req_valid && (p_noc_req_flit[HDR_MSG_HI:HDR_MSG_LO] == MSG_INVACK))
          saw_p_ack = 1'b1;
      end
      check("T9a passive L1 (CORE_EN=0) replies INVACK to MSG_INV", saw_p_ack);

      // Send 9-flit MSG_DATA (drained cleanly without hanging)
      @(negedge clk);
      p_noc_rsp_valid = 1'b1;
      p_noc_rsp_flit  = '0;
      p_noc_rsp_flit[HDR_DEST_HI:HDR_DEST_LO] = 8'd1;
      p_noc_rsp_flit[HDR_MSG_HI:HDR_MSG_LO]   = MSG_DATA;
      p_noc_rsp_flit[HDR_VC_HI:HDR_VC_LO]     = VC_RESP;
      p_noc_rsp_flit[HDR_HEAD]                = 1'b1;
      p_noc_rsp_flit[HDR_LEN_HI:HDR_LEN_LO]   = 6'd9;
      p_noc_rsp_flit[HDR_ADDR_HI:HDR_ADDR_LO] = 32'h0000_0480;
      @(posedge clk);
      for (int i = 0; i < 8; i++) begin
        @(negedge clk);
        p_noc_rsp_flit = 64'h5555_0000_0000_0000 + 64'(i);
        @(posedge clk);
      end
      @(negedge clk);
      p_noc_rsp_valid = 1'b0;
      repeat (4) @(posedge clk);
      check("T9b passive L1 drains 9-flit MSG_DATA and stays ready", p_noc_rsp_ready == 1'b1);
    end

    $display("L1_VICTIM %s (%0d failures)", fails == 0 ? "PASSED" : "FAILED", fails);
    if (fails != 0) $fatal(1);
    $finish;
  end
endmodule
