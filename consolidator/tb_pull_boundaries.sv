`timescale 1ns/1ps
module tb_pull_boundaries;
reg clk=0;always #10 clk=~clk;
reg reset=0,run=0,hold=0,resync=0,finish=0,miso=1;
wire mosi,ss,valid,raw,parity,gap,known,flush;
wire [15:0] data;
spi_ch_pull dut(.sclk(clk),.rst_n(reset),.miso_in(miso),.run(run),.cfg_hold(hold),
 .resync_req(resync),.frame_done(finish),.fifo_count(5'd0),.mosi_out(mosi),.ss_n_out(ss),
 .word_data(data),.word_valid(valid),.raw_word_done(raw),.par_err_flag(parity),
 .source_gap(gap),.phase_known(known),.anchor_flush(flush));
integer checks=0;
task check(input bit ok,input string why);
 if(!ok)$fatal(1,"%s",why);else checks++;
endtask
task step;@(negedge clk);endtask
initial begin
 for(integer phase=0;phase<6;phase++) begin
  reset=0;run=0;finish=0;resync=0;repeat(3)step();reset=1;run=1;
  if(phase==4)begin finish=1;step();finish=0;end
  else if(phase!=5)begin wait(dut.state==phase);step();end
  check(dut.state==phase,"phase reached using clock and pins");
  finish=1;step();finish=0;
  check(dut.state==4 && !known && !valid,"frame boundary cancels partial word and anchor");
  repeat(16)step();check(dut.state==1,"release command completes in sixteen clocks");
  finish=1;step();finish=0;resync=1;step();resync=0;
  check(dut.state==5 && flush && !known,"resync interrupts release and flushes");
  step();check(dut.state==0,"resync issues a fresh reset command");
 end
 $display("RESULTS: %0d passed, 0 failed",checks);$display("STATUS: PASS");$finish;
end
initial begin #100000;$fatal(1,"timeout");end
endmodule
