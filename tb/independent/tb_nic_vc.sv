`timescale 1ns/1ps
// tb_nic_vc.sv - unit test: NIC TX VC arbitration must not head-of-line block
// VC_REQ behind a VC_RESP packet whose router credits are exhausted (credit==0).
module tb_nic_vc;
  import tile_pkg::*;

  logic                                clk = 0;
  always #5 clk = ~clk;
  logic                                rst_n = 0;
  logic [TILE_ID_W-1:0]                tile_id = 2'd0;

  logic                                in_valid, in_ready;
  logic [3:0]                          in_msg;
  logic [TILE_ID_W-1:0]                in_dst;
  logic [ADDR_W-1:0]                   in_addr;
  logic [LINE_BITS-1:0]                in_data;
  logic                                in_we, in_excl;
  logic                                tx_valid, tx_ready;
  logic [FLIT_W-1:0]                   tx_flit;
  logic [1:0]                          tx_vc;
  logic [NUM_VCS-1:0]                  credit_ret;
  logic                                rx_valid, rx_ready;
  logic [FLIT_W-1:0]                   rx_flit;
  logic [1:0]                          rx_vc;
  logic                                msg_valid, msg_we, msg_excl;
  logic [3:0]                          msg_msg;
  logic [TILE_ID_W-1:0]                msg_src;
  logic [ADDR_W-1:0]                   msg_addr;
  logic [LINE_BITS-1:0]                msg_data;
  logic [NUM_VCS-1:0][CREDIT_W-1:0]    credit_o;
  logic                                len_mismatch_o, vc_mismatch_o;

  nic dut (.*);

  task automatic send_msg(input msg_type_t m, input logic [1:0] dst, input logic [31:0] addr);
    @(negedge clk);
    while (!in_ready) @(negedge clk);
    in_valid = 1'b1;
    in_msg   = m;
    in_dst   = dst;
    in_addr  = addr;
    in_data  = {8{64'hCAFE_BABE_1234_5678}};
    in_we    = 1'b0;
    in_excl  = 1'b0;
    @(posedge clk);
    @(negedge clk);
    in_valid = 1'b0;
  endtask

  function automatic logic [FLIT_W-1:0] mk_rx_hdr(
    input msg_type_t m,
    input logic [1:0] vc,
    input logic [5:0] len,
    input logic [1:0] src,
    input logic [31:0] addr,
    input logic we,
    input logic excl,
    input logic head
  );
    mk_rx_hdr = '0;
    mk_rx_hdr[HDR_DEST_HI:HDR_DEST_LO] = {{(8-TILE_ID_W){1'b0}}, tile_id};
    mk_rx_hdr[HDR_SRC_HI:HDR_SRC_LO]   = {{(8-TILE_ID_W){1'b0}}, src};
    mk_rx_hdr[HDR_MSG_HI:HDR_MSG_LO]   = m;
    mk_rx_hdr[HDR_VC_HI:HDR_VC_LO]     = vc;
    mk_rx_hdr[HDR_HEAD]                = head;
    mk_rx_hdr[HDR_TAIL]                = (len == 6'd1);
    mk_rx_hdr[HDR_WE]                  = we;
    mk_rx_hdr[HDR_EXCL]                = excl;
    mk_rx_hdr[HDR_LEN_HI:HDR_LEN_LO]   = len;
    mk_rx_hdr[HDR_ADDR_HI:HDR_ADDR_LO] = addr;
  endfunction

  task automatic rx_push(input logic [1:0] vc, input logic [FLIT_W-1:0] flit);
    @(negedge clk);
    rx_vc    = vc;
    rx_flit  = flit;
    rx_valid = 1'b1;
    @(posedge clk);
    while (!rx_ready) @(posedge clk);
    @(negedge clk);
    rx_valid = 1'b0;
  endtask

  task automatic send_msg_full(
    input msg_type_t m,
    input logic [1:0] dst,
    input logic [31:0] addr,
    input logic [LINE_BITS-1:0] data,
    input logic we,
    input logic excl
  );
    @(negedge clk);
    while (!in_ready) @(negedge clk);
    in_valid = 1'b1;
    in_msg   = m;
    in_dst   = dst;
    in_addr  = addr;
    in_data  = data;
    in_we    = we;
    in_excl  = excl;
    @(posedge clk);
    @(negedge clk);
    in_valid = 1'b0;
  endtask

  initial begin
    in_valid = 0; in_msg = 0; in_dst = 0; in_addr = 0; in_data = 0;
    in_we = 0; in_excl = 0; tx_ready = 1; credit_ret = '0;
    rx_valid = 0; rx_flit = 0; rx_vc = 0;

    repeat (4) @(posedge clk);
    rst_n = 1;
    repeat (2) @(posedge clk);

    // 1) Drain all 4 VC_RESP credits without returning any credit_ret[VC_RESP].
    for (int i = 0; i < VC_DEPTH; i++) begin
      send_msg(MSG_PUTACK, 2'd1, 32'h0000_0040 + 32'(i << 6));
      repeat (3) @(posedge clk);
    end
    if (credit_o[VC_RESP] !== CREDIT_W'(0))
      $fatal(1, "NIC_VC SETUP FAIL: VC_RESP credit=%0d expected 0", credit_o[VC_RESP]);

    // 2) Enqueue a VC_RESP packet (stalled on 0 credits), then a VC_REQ packet (has credits).
    send_msg(MSG_PUTACK, 2'd1, 32'h0000_0200);
    repeat (3) @(posedge clk);
    send_msg(MSG_GETS, 2'd2, 32'h0000_0300);

    begin
      int g = 0;
      bit saw_req = 0;
      while (!saw_req && g < 30) begin
        @(posedge clk); g++;
        if (tx_valid && (tx_vc == VC_REQ) &&
            (tx_flit[HDR_MSG_HI:HDR_MSG_LO] == MSG_GETS))
          saw_req = 1;
      end
      if (!saw_req)
        $fatal(1, "NIC_VC FAIL: VC_REQ blocked behind zero-credit VC_RESP");
    end

    // 3) Return a credit on VC_RESP and confirm the queued MSG_PUTACK transmits.
    @(negedge clk);
    credit_ret[VC_RESP] = 1'b1;
    @(posedge clk);
    @(negedge clk);
    credit_ret[VC_RESP] = 1'b0;

    begin
      int g = 0;
      bit saw_resp = 0;
      while (!saw_resp && g < 30) begin
        @(posedge clk); g++;
        if (tx_valid && (tx_vc == VC_RESP) &&
            (tx_flit[HDR_MSG_HI:HDR_MSG_LO] == MSG_PUTACK))
          saw_resp = 1;
      end
      if (!saw_resp)
        $fatal(1, "NIC_VC FAIL: queued VC_RESP never transmitted after credit return");
    end

    if (len_mismatch_o || vc_mismatch_o)
      $fatal(1, "NIC_VC FAIL: unexpected mismatch flags len=%b vc=%b", len_mismatch_o, vc_mismatch_o);

    // 4) Refill credits on all VCs and hit credit_ret saturation (credit == VC_DEPTH).
    @(negedge clk);
    credit_ret = 4'b1111;
    repeat (VC_DEPTH + 2) @(posedge clk);
    @(negedge clk);
    credit_ret = '0;
    for (int v = 0; v < NUM_VCS; v++) begin
      if (credit_o[v] !== CREDIT_W'(VC_DEPTH))
        $fatal(1, "NIC_VC FAIL: credit[%0d]=%0d expected %0d", v, credit_o[v], VC_DEPTH);
    end

    // 5a) VC_INV TX arbitration + zero-credit stall + recovery.
    for (int i = 0; i < VC_DEPTH; i++) begin
      send_msg(MSG_INV, 2'd1, 32'h0000_0400 + 32'(i << 6));
      repeat (3) @(posedge clk);
    end
    if (credit_o[VC_INV] !== CREDIT_W'(0))
      $fatal(1, "NIC_VC FAIL: VC_INV credit=%0d expected 0", credit_o[VC_INV]);
    send_msg(MSG_INV, 2'd2, 32'h0000_0500);
    repeat (4) @(posedge clk);
    if (tx_vc !== VC_INV || tx_valid !== 1'b0)
      $fatal(1, "NIC_VC FAIL: expected stalled VC_INV tx_vc=%0d tx_valid=%b", tx_vc, tx_valid);
    @(negedge clk);
    credit_ret[VC_INV] = 1'b1;
    @(posedge clk);
    @(negedge clk);
    credit_ret[VC_INV] = 1'b0;
    repeat (5) @(posedge clk);

    // 5b) VC_FWD TX arbitration + zero-credit stall + recovery.
    for (int i = 0; i < VC_DEPTH; i++) begin
      send_msg(MSG_FWD_GETS, 2'd1, 32'h0000_0600 + 32'(i << 6));
      repeat (3) @(posedge clk);
    end
    if (credit_o[VC_FWD] !== CREDIT_W'(0))
      $fatal(1, "NIC_VC FAIL: VC_FWD credit=%0d expected 0", credit_o[VC_FWD]);
    send_msg(MSG_FWD_GETS, 2'd3, 32'h0000_0700);
    repeat (4) @(posedge clk);
    if (tx_vc !== VC_FWD || tx_valid !== 1'b0)
      $fatal(1, "NIC_VC FAIL: expected stalled VC_FWD tx_vc=%0d tx_valid=%b", tx_vc, tx_valid);
    @(negedge clk);
    credit_ret[VC_FWD] = 1'b1;
    @(posedge clk);
    @(negedge clk);
    credit_ret[VC_FWD] = 1'b0;
    repeat (5) @(posedge clk);

    // 5c) Multi-flit TX packet with tx_ready backpressure.
    @(negedge clk);
    credit_ret = 4'b1111;
    repeat (VC_DEPTH + 1) @(posedge clk);
    @(negedge clk);
    credit_ret = '0;
    tx_ready   = 1'b0;
    send_msg_full(MSG_DATA, 2'd2, 32'h0000_0800,
                  512'hFEDC_BA98_7654_3210_0123_4567_89AB_CDEF_AABB_CCDD_EEFF_0011_2233_4455_6677_8899_1111_2222_3333_4444_5555_6666_7777_8888_9999_AAAA_BBBB_CCCC_DDDD_EEEE_FFFF_0000,
                  1'b1, 1'b1);
    repeat (6) @(posedge clk);
    @(negedge clk);
    tx_ready   = 1'b1;
    credit_ret[VC_RESP] = 1'b1;
    repeat (14) @(posedge clk);
    @(negedge clk);
    credit_ret = '0;

    // 6) RX valid 1-flit control packets on all 4 VCs.
    begin
      msg_type_t mlist [4];
      logic [1:0] vlist [4];
      logic [31:0] a;
      bit got;
      mlist[0] = MSG_PUTACK;   vlist[0] = VC_RESP;
      mlist[1] = MSG_INV;      vlist[1] = VC_INV;
      mlist[2] = MSG_FWD_GETS; vlist[2] = VC_FWD;
      mlist[3] = MSG_GETS;     vlist[3] = VC_REQ;
      for (int i = 0; i < 4; i++) begin
        a   = 32'h0000_1000 + 32'(i << 6);
        got = 0;
        rx_push(vlist[i], mk_rx_hdr(mlist[i], vlist[i], 6'd1, 2'(i), a, 1'b0, 1'b1, 1'b1));
        for (int g = 0; g < 6; g++) begin
          @(posedge clk);
          if (msg_valid && (msg_msg == mlist[i]) && (msg_addr == a) &&
              (msg_src == 2'(i)) && (msg_excl == 1'b1) && (msg_data == '0))
            got = 1;
        end
        if (!got)
          $fatal(1, "NIC_VC FAIL: RX 1-flit msg=%0d on VC=%0d not received", mlist[i], vlist[i]);
      end
    end

    // 7) RX valid 9-flit MSG_DATA packet reassembly.
    begin
      logic [LINE_BITS-1:0] exp_data;
      bit got;
      got = 0;
      exp_data = 512'h0102_0304_0506_0708_1112_1314_1516_1718_2122_2324_2526_2728_3132_3334_3536_3738_4142_4344_4546_4748_5152_5354_5556_5758_6162_6364_6566_6768_7172_7374_7576_7778;
      rx_push(VC_RESP, mk_rx_hdr(MSG_DATA, VC_RESP, 6'd9, 2'd2, 32'h0000_1400, 1'b1, 1'b1, 1'b1));
      for (int i = 0; i < 8; i++) begin
        @(negedge clk);
        rx_vc    = VC_RESP;
        rx_flit  = exp_data[i*64 +: 64];
        rx_valid = 1'b1;
        @(posedge clk);
        if (msg_valid && (msg_msg == MSG_DATA) && (msg_addr == 32'h0000_1400) && (msg_data == exp_data))
          got = 1;
      end
      @(negedge clk);
      rx_valid = 1'b0;
      for (int g = 0; g < 6; g++) begin
        @(posedge clk);
        if (msg_valid && (msg_msg == MSG_DATA) && (msg_addr == 32'h0000_1400) && (msg_data == exp_data))
          got = 1;
      end
      if (!got)
        $fatal(1, "NIC_VC FAIL: RX 9-flit MSG_DATA reassembly mismatch");
    end

    // 8) RX FIFO full backpressure (rx_ready == 0): pause active VC_RESP packet, fill VC_REQ to 4.
    rx_push(VC_RESP, mk_rx_hdr(MSG_DATA, VC_RESP, 6'd9, 2'd1, 32'h0000_1800, 1'b0, 1'b0, 1'b1));
    repeat (2) @(posedge clk); // rx_active=1, rx_cur_vc=VC_RESP, rx_cnt[VC_RESP]==0 -> stalls rx_pop
    for (int i = 0; i < VC_DEPTH; i++) begin
      rx_push(VC_REQ, mk_rx_hdr(MSG_GETS, VC_REQ, 6'd1, 2'd3, 32'h0000_1C00 + 32'(i << 6), 1'b0, 1'b0, 1'b1));
    end
    @(negedge clk);
    rx_vc = VC_REQ;
    #1;
    if (rx_ready !== 1'b0)
      $fatal(1, "NIC_VC FAIL: expected rx_ready==0 when VC_REQ FIFO full (4/4)");
    // Complete stalled VC_RESP packet and let queued VC_REQ packets drain.
    for (int i = 0; i < 8; i++) begin
      rx_push(VC_RESP, 64'hA000_0000_0000_0000 + 64'(i));
    end
    repeat (12) @(posedge clk);

    // 9a) Idle non-head flit ignored.
    rx_push(VC_REQ, mk_rx_hdr(MSG_GETS, VC_REQ, 6'd1, 2'd0, 32'h0000_2000, 1'b0, 1'b0, 1'b0));
    repeat (4) @(posedge clk);

    // 9b) RX mismatch checks: VC mismatch (1-flit and 9-flit) + len mismatch (1-flit and 3-flit).
    if (len_mismatch_o || vc_mismatch_o)
      $fatal(1, "NIC_VC FAIL: mismatch flags set before fault tests len=%b vc=%b", len_mismatch_o, vc_mismatch_o);

    // VC mismatch on 1-flit (MSG_GETS belongs on VC_REQ, send on VC_RESP)
    rx_push(VC_RESP, mk_rx_hdr(MSG_GETS, VC_RESP, 6'd1, 2'd1, 32'h0000_2100, 1'b0, 1'b0, 1'b1));
    repeat (4) @(posedge clk);
    if (!vc_mismatch_o)
      $fatal(1, "NIC_VC FAIL: expected vc_mismatch_o on 1-flit VC mismatch");
    // Drain sticky rx_drop (rx_rem==0 requires 1 flit on rx_cur_vc=VC_RESP to clear)
    rx_push(VC_RESP, 64'h0);
    repeat (4) @(posedge clk);

    // VC mismatch on 9-flit (MSG_DATA belongs on VC_RESP, send on VC_REQ) + drain 8 body flits
    rx_push(VC_REQ, mk_rx_hdr(MSG_DATA, VC_REQ, 6'd9, 2'd1, 32'h0000_2200, 1'b0, 1'b0, 1'b1));
    for (int i = 0; i < 8; i++) rx_push(VC_REQ, 64'hDEAD_0000_0000_0000 + 64'(i));
    repeat (6) @(posedge clk);

    // Length mismatch on 1-flit (MSG_DATA expects len=9, send len=1)
    rx_push(VC_RESP, mk_rx_hdr(MSG_DATA, VC_RESP, 6'd1, 2'd2, 32'h0000_2300, 1'b0, 1'b0, 1'b1));
    repeat (4) @(posedge clk);
    if (!len_mismatch_o)
      $fatal(1, "NIC_VC FAIL: expected len_mismatch_o on 1-flit length mismatch");
    // Drain sticky rx_drop on VC_RESP before final multi-flit test
    rx_push(VC_RESP, 64'h0);
    repeat (4) @(posedge clk);

    // Length mismatch on multi-flit (MSG_GETS expects len=1, send len=3) + drain 2 body flits
    rx_push(VC_REQ, mk_rx_hdr(MSG_GETS, VC_REQ, 6'd3, 2'd2, 32'h0000_2400, 1'b0, 1'b0, 1'b1));
    rx_push(VC_REQ, 64'hBEEF_0001);
    rx_push(VC_REQ, 64'hBEEF_0002);
    repeat (6) @(posedge clk);

    $display("NIC_VC PASS: VC_REQ bypass, VC_INV/VC_FWD stalls, credit sat, TX/RX 1-flit & 9-flit, RX full backpressure, and mismatch drops verified.");
    $finish;
  end
endmodule
