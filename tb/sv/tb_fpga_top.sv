`timescale 1ns/1ps
// tb_fpga_top.sv — ZedBoard Hardware Top Testbench
// Exercises BOTH sides of verification ("two sides of a coin"):
//   Phase 1 (PASS): Active-HIGH BTNC reset_btn=1 -> release reset_btn=0 -> self-test LED1 PASS, LED2 ERR=0, LED3 CFG=1
//   Phase 2 (NEGATIVE #1 — Reset Polarity Trap): Holding reset_btn=1 (simulating wrong active-LOW polarity) stalls LED1=0
//   Phase 3 (NEGATIVE #2 — Data/Protocol Fault Trap): Fault injection triggers LED2 ERR=1 and blocks LED1 PASS=0
// Supports optional plusargs: +INJECT_FAIL=1 (abort on fail for external CI scripts), +SEED=<n>
module tb_fpga_top;
  logic       clk_100mhz = 1'b0;
  logic       reset_btn  = 1'b1; // Active-HIGH BTNC pressed at t=0
  logic [3:0] led;

  always #5 clk_100mhz = ~clk_100mhz;

  fpga_top dut (
    .clk_100mhz (clk_100mhz),
    .reset_btn  (reset_btn),
    .led        (led)
  );

  integer fd_fpga = 0;
  int     inject_fail = 0;
  int     seed = 101;
  bit     pass_seen = 1'b0;

  initial begin
    void'($value$plusargs("INJECT_FAIL=%d", inject_fail));
    void'($value$plusargs("SEED=%d", seed));

    fd_fpga = $fopen("matrix_fpga_top.txt", "w");
    if (fd_fpga != 0)
      $fwrite(fd_fpga, "TIME_NS | PHASE | BTNC | LED3_CFG LED2_ERR LED1_PASS LED0_HB\n");

    // ------------------------------------------------------------------
    // Phase 1: Legal Active-HIGH BTNC Reset & Autonomous Self-Test (PASS)
    // ------------------------------------------------------------------
    repeat (6) @(posedge clk_100mhz);
    if (led[1] !== 1'b0) $fatal(1, "PASS LED asserted while BTNC reset_btn=1!");
    reset_btn = 1'b0; // Release BTNC (idle LOW on ZedBoard)

    for (int cyc = 0; cyc < 350; cyc++) begin
      @(posedge clk_100mhz);
      if (fd_fpga != 0) begin
        $fwrite(fd_fpga, "%7t | PASS  |   %b  |    %b        %b         %b         %b\n",
                $time, reset_btn, led[3], led[2], led[1], led[0]);
      end
      if (led[1] === 1'b1) begin
        if (led[2] !== 1'b0 || led[3] !== 1'b1)
          $fatal(1, "Unexpected LED error state: led=%04b", led);
        pass_seen = 1'b1;
        break;
      end
    end

    if (!pass_seen)
      $fatal(1, "Timeout waiting for ZedBoard self-test LED1 PASS (led=%04b)", led);
    $display("[PASS] Phase 1 (seed=%0d): ZedBoard BTNC reset released & CORE[0] self-test passed (led=%04b).", seed, led);

    // ------------------------------------------------------------------
    // Phase 2: Coin Flip #1 — Inverted/Stuck Reset Polarity Negative Case
    // ------------------------------------------------------------------
    reset_btn = 1'b1;
    repeat (25) begin
      @(posedge clk_100mhz);
      if (fd_fpga != 0) begin
        $fwrite(fd_fpga, "%7t | RST1  |   %b  |    %b        %b         %b         %b\n",
                $time, reset_btn, led[3], led[2], led[1], led[0]);
      end
    end
    if (led[1] !== 1'b0)
      $fatal(1, "Negative Check #1 failed: PASS LED remained high under active-HIGH reset_btn=1");
    $display("[FAULT-CAUGHT] Phase 2: Stuck reset_btn=1 keeps LED1 PASS=0 (confirms active-HIGH BTNC polarity).");

    // ------------------------------------------------------------------
    // Phase 3: Coin Flip #2 — Data Corruption & Framing Fault Injection
    // ------------------------------------------------------------------
    reset_btn = 1'b0;
    pass_seen = 1'b0;
    for (int cyc = 0; cyc < 350; cyc++) begin
      @(posedge clk_100mhz);
      if (led[1] === 1'b1) begin
        pass_seen = 1'b1;
        break;
      end
    end
    if (!pass_seen) $fatal(1, "Re-boot before Phase 3 failed");

    // Inject self-test data check mismatch + mesh protocol fault (on actual FFs so all simulators propagate)
    force dut.g_core[0].u_core.chk_data = 1'b0;
    force dut.u_mesh.g_tile[0].u_cpu_tile.u_mux.len_mismatch_q = 4'b0001;
    @(posedge clk_100mhz);
    #1;
    if (fd_fpga != 0) begin
      $fwrite(fd_fpga, "%7t | FAULT |   %b  |    %b        %b         %b         %b\n",
              $time, reset_btn, led[3], led[2], led[1], led[0]);
    end
    if (led[2] !== 1'b1 || led[1] !== 1'b0)
      $fatal(1, "Negative Check #2 failed: Fault LED did not trigger cleanly (led=%04b)", led);
    if (inject_fail != 0)
      $fatal(1, "INJECT_FAIL=1 intentional abort after observing LED2 ERR=1 (led=%04b)", led);
    $display("[FAULT-CAUGHT] Phase 3: Injected fault asserted LED2 ERR=1 and dropped LED1 PASS=0 (led=%04b).", led);

    release dut.g_core[0].u_core.chk_data;
    release dut.u_mesh.g_tile[0].u_cpu_tile.u_mux.len_mismatch_q;
    @(posedge clk_100mhz);

    if (fd_fpga != 0) begin
      $fclose(fd_fpga);
      fd_fpga = 0;
    end
    $display("TB_FPGA_TOP PASSED: Both PASS self-test and FAIL fault-trap LEDs verified.");
    $finish;
  end
endmodule
