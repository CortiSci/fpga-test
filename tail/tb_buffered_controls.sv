`timescale 1ns/1ps
module tb_buffered_controls;
    reg clk=0, rst_n=0, wr=0;
    reg [4:0] controls=0;
    wire [4:0] active;
    wire ro, led, test_en, shdn, mclk;
    integer passes=0;
    always #24.437927664 clk=~clk;
    tail_local_controls dut
      (clk,rst_n,wr,controls,active,ro,led,test_en,shdn,mclk);
    task check(input bit ok, input string name);
      if (!ok) $fatal(1,"FAIL: %s",name);
      passes=passes+1;
    endtask
    task tick; @(posedge clk); #1; endtask
    initial begin
      #1; tick; check(active==0 && shdn && !ro && !led && !test_en && !mclk,"reset state");
      @(negedge clk); rst_n=1; wr=1; controls=5'b01000;
      tick; check(!shdn && !test_en && !mclk,"amplifier independent");
      @(negedge clk); controls=5'b10100;
      tick; check(shdn && test_en && mclk && !ro,"test and clock independent");
      @(negedge clk); controls=5'b00011;
      tick; check(ro && led && shdn && !mclk,"ASIC reset release and LED independent");
      @(negedge clk); wr=0; controls=31;
      repeat(30) tick;
      check(active==5'b00011,"controls change only on a write");
      @(negedge clk); wr=1;
      tick; check(active==31,"all controls on");
      @(negedge clk); wr=0; rst_n=0;
      #1; check(active==0 && shdn,"reset clears the controls");
      $display("RESULTS: %0d passed, 0 failed",passes);
      $display("STATUS: PASS"); $finish;
    end
    initial begin #2000000000; $fatal(1,"timeout"); end
endmodule
