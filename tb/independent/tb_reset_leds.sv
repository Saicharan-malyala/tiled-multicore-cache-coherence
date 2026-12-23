`timescale 1ns/1ps
// tb_reset_leds.sv - press BTNC several times and check the LED result.
// LED1 = self-test PASS, LED2 = ERR, LED3 = legal 2x2 build.
module tb_reset_leds;
  logic       clk_100mhz = 0;
  logic       reset_btn  = 1;   // pressed at t=0 (active HIGH)
  logic [3:0] led;
  int         fails = 0;

  always #5 clk_100mhz = ~clk_100mhz;

  fpga_top dut (.clk_100mhz(clk_100mhz), .reset_btn(reset_btn), .led(led));

  task automatic press_and_wait(input int n);
    int cyc;
    // press reset
    reset_btn = 1'b1;
    repeat (6) @(posedge clk_100mhz);
    if (led[1] !== 1'b0) begin fails++; $display("[FAIL] press %0d: PASS LED high while reset held", n); end
    // release and wait for the self-test
    reset_btn = 1'b0;
    cyc = 0;
    while (led[1] !== 1'b1 && cyc < 2000) begin @(posedge clk_100mhz); cyc++; end
    if (led[1] !== 1'b1) begin fails++; $display("[FAIL] press %0d: no PASS LED after reset (led=%04b)", n, led); end
    else if (led[2] !== 1'b0 || led[3] !== 1'b1) begin fails++; $display("[FAIL] press %0d: wrong LED state led=%04b", n, led); end
    else $display("[PASS] press %0d: led=%04b (PASS=1 ERR=0 CFG=1) after %0d cycles", n, led, cyc);
  endtask

  initial begin
    press_and_wait(1);
    press_and_wait(2);
    press_and_wait(3);
    press_and_wait(4);
    $display("RESET_LEDS %s (%0d failures)", fails == 0 ? "PASSED" : "FAILED", fails);
    if (fails != 0) $fatal(1);
    $finish;
  end
endmodule
