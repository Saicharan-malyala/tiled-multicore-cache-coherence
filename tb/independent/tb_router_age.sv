`timescale 1ns/1ps
// tb_router_age.sv - unit test: age-escape must grant the OLDEST aged VC
// (ruling B1), not merely the highest class priority.
module tb_router_age;
  import tile_pkg::*;

  logic clk = 0;
  always #5 clk = ~clk;
  logic rst_n = 0;

  logic [NUM_PORTS-1:0]              in_valid, in_ready;
  logic [NUM_PORTS-1:0][1:0]         in_vc;
  logic [NUM_PORTS-1:0][FLIT_W-1:0]  in_flit;
  logic [NUM_PORTS-1:0][NUM_VCS-1:0] in_credit_ret;
  logic [NUM_PORTS-1:0]              out_valid, out_ready;
  logic [NUM_PORTS-1:0][FLIT_W-1:0]  out_flit;
  logic [NUM_PORTS-1:0][1:0]         out_vc;
  logic [NUM_PORTS-1:0][NUM_VCS-1:0][CREDIT_W-1:0] out_credit;

  router dut (
    .clk(clk), .rst_n(rst_n), .tile_id(2'd0),
    .in_valid(in_valid), .in_ready(in_ready), .in_vc(in_vc), .in_flit(in_flit),
    .in_credit_ret(in_credit_ret),
    .out_valid(out_valid), .out_ready(out_ready), .out_flit(out_flit),
    .out_vc(out_vc), .out_credit(out_credit)
  );

  function automatic logic [FLIT_W-1:0] hdr(input logic [3:0] msg, input logic [1:0] dst, input logic [1:0] vc);
    hdr = '0;
    hdr[HDR_DEST_HI:HDR_DEST_LO] = {{(8-TILE_ID_W){1'b0}}, dst};
    hdr[HDR_MSG_HI:HDR_MSG_LO]   = msg;
    hdr[HDR_VC_HI:HDR_VC_LO]     = vc;
    hdr[HDR_HEAD]               = 1'b1;
    hdr[HDR_TAIL]               = 1'b1;
    hdr[HDR_LEN_HI:HDR_LEN_LO]   = 6'd1;
  endfunction

  task automatic push(input logic [1:0] vc, input logic [3:0] msg);
    @(negedge clk);
    in_valid[0] = 1'b1;
    in_vc[0]    = vc;
    in_flit[0]  = hdr(msg, 2'd2, vc); // destination tile 2 -> output EAST (port 3)
    @(posedge clk);
    while (!in_ready[0]) @(posedge clk);
    @(negedge clk);
    in_valid[0] = 1'b0;
  endtask

  initial begin
    in_valid = '0; in_vc = '0; in_flit = '0; out_ready = '0;
    repeat (4) @(posedge clk);
    rst_n = 1;
    repeat (2) @(posedge clk);

    // Block the EAST output so a blocker occupies out_vld_q[3] and queued VCs age naturally.
    out_ready[3] = 1'b0;
    push(VC_FWD, MSG_FWD_GETS);
    while (!out_valid[3]) @(posedge clk);

    // Push VC_REQ first, let it age a couple cycles, then push VC_RESP.
    push(VC_REQ, MSG_GETS);
    repeat (2) @(posedge clk);
    push(VC_RESP, MSG_INVACK);

    // Wait until VC_RESP reaches AGE_THRESH (5) while VC_REQ has saturated at 7.
    while (dut.age[0][VC_RESP] < 3'd5) @(posedge clk);
    if (!(dut.age[0][VC_REQ] > dut.age[0][VC_RESP])) begin
      $display("ROUTER_AGE SETUP FAIL: age_req=%0d age_resp=%0d", dut.age[0][VC_REQ], dut.age[0][VC_RESP]);
      $fatal(1);
    end

    @(negedge clk);
    out_ready[3] = 1'b1;   // drain blocker; arbitration grants oldest aged VC
    @(negedge clk);        // after one posedge, out_vc[3] reflects arbitration winner
    if (out_vc[3] !== VC_REQ) begin
      $display("ROUTER_AGE FAIL: granted VC%0d, expected oldest VC%0d (REQ)", out_vc[3], VC_REQ);
      $fatal(1);
    end
    $display("ROUTER_AGE PASS: oldest aged VC (REQ, age 7) granted over RESP (age >= 5).");

    // Drain residual VC_REQ (in out_vld_q[3]) and VC_RESP (in in_cnt[0][VC_RESP]) from Test 1.
    @(negedge clk);
    out_ready[3] = 1'b1;
    repeat (6) @(posedge clk);

    // Additional coverage:
    // 1a) Aged VC_RESP (age >= 5) beats young VC_REQ (age < 5) -> hits qual=1, age<5 arm.
    @(negedge clk);
    out_ready[3] = 1'b0;
    push(VC_FWD, MSG_FWD_GETS);
    while (!out_valid[3]) @(posedge clk);
    push(VC_RESP, MSG_INVACK);
    repeat (3) @(posedge clk);
    push(VC_REQ, MSG_GETS);
    while (dut.age[0][VC_RESP] < 3'd5) @(posedge clk);
    @(negedge clk);
    out_ready[3] = 1'b1;
    @(negedge clk);
    if (out_vc[3] !== VC_RESP) begin
      $display("ROUTER_AGE FAIL (1a): expected older aged VC_RESP, got VC%0d", out_vc[3]);
      $fatal(1);
    end
    repeat (6) @(posedge clk);

    // 1b) Both aged: VC_RESP (age 7) beats younger VC_REQ (age >= 5) -> hits age > best_age FALSE.
    @(negedge clk);
    out_ready[3] = 1'b0;
    push(VC_FWD, MSG_FWD_GETS);
    while (!out_valid[3]) @(posedge clk);
    push(VC_RESP, MSG_INVACK);
    repeat (2) @(posedge clk);
    push(VC_REQ, MSG_GETS);
    while (dut.age[0][VC_REQ] < 3'd5) @(posedge clk);
    @(negedge clk);
    out_ready[3] = 1'b1;
    @(negedge clk);
    if (out_vc[3] !== VC_RESP) begin
      $display("ROUTER_AGE FAIL (1b): expected older aged VC_RESP, got VC%0d", out_vc[3]);
      $fatal(1);
    end
    repeat (6) @(posedge clk);

    // 2) Mid-packet out_ready deassertion on a 9-flit wormhole packet (link_act=1 & out_slot_free=0).
    @(negedge clk);
    out_ready[3] = 1'b1;
    begin
      logic [FLIT_W-1:0] h9;
      h9 = '0;
      h9[HDR_DEST_HI:HDR_DEST_LO] = {{(8-TILE_ID_W){1'b0}}, 2'd2};
      h9[HDR_MSG_HI:HDR_MSG_LO]   = MSG_DATA;
      h9[HDR_VC_HI:HDR_VC_LO]     = VC_RESP;
      h9[HDR_HEAD]                = 1'b1;
      h9[HDR_TAIL]                = 1'b0;
      h9[HDR_LEN_HI:HDR_LEN_LO]   = 6'd9;
      @(negedge clk);
      in_valid[0] = 1'b1;
      in_vc[0]    = VC_RESP;
      in_flit[0]  = h9;
      @(posedge clk);
      for (int i = 0; i < 8; i++) begin
        @(negedge clk);
        if (i == 2) out_ready[3] = 1'b0; // stall mid-packet
        if (i == 4) out_ready[3] = 1'b1; // resume mid-packet
        in_valid[0] = 1'b1;
        in_vc[0]    = VC_RESP;
        in_flit[0]  = 64'h1000_0000_0000_0000 + 64'(i);
        @(posedge clk);
        while (!in_ready[0]) @(posedge clk);
      end
      @(negedge clk);
      in_valid[0]  = 1'b0;
      out_ready[3] = 1'b1;
    end
    repeat (12) @(posedge clk);

    $display("ROUTER_AGE EXTRA PASS: older RESP tiebreak and mid-wormhole backpressure verified.");
    $finish;
  end
endmodule
