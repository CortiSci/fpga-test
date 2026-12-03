`timescale 1ns/1ps
module tb_cfg_ctrl_boundaries;
reg clk=0; always #10 clk=~clk;
reg reset=0,go=0,rw=0,master_busy=0,acq_busy=0,done=0;
reg [2:0] count=0; reg [1:0] channel=0;
wire busy,start,load,write_mode; wire [2:0] n; wire [1:0] selected;
wire [47:0] tx,rx;
spi_cfg_ctrl dut(.clk(clk),.rst_n(reset),.cfg_go(go),.cfg_ch(channel),.cfg_rw(rw),
 .cfg_n_bytes(count),.cfg_addr(8'haa),.cfg_wdata(8'h00),.cfg_wdata_ext(32'h12345678),
 .cfg_busy(busy),.cfg_rdata_all(rx),.active_ch(selected),.spi_tx_data(tx),.spi_load(load),
 .spi_n_bytes(n),.spi_write_mode(write_mode),.spi_start(start),
 .spi_rx_data(48'h55abcdef1234),.spi_done(done),.spi_busy_in(master_busy),.acq_busy(acq_busy));
integer checks=0,starts=0;
always @(posedge clk) if(start) starts++;
task check(input bit ok,input string why);
 if(!ok)$fatal(1,"%s",why); else checks++;
endtask
task step; @(negedge clk); endtask
initial begin
 repeat(3) step();reset=1;
 for(integer hold_kind=0;hold_kind<3;hold_kind++) begin
  for(integer length=0;length<=7;length++) begin
   master_busy=hold_kind!=0;acq_busy=hold_kind!=1;
   channel=hold_kind;count=length;rw=hold_kind==1;
   if(length!=2 && length!=3 && length!=5) begin
    go=1;#1;check(!load,"invalid count cannot load master");step();go=0;
    repeat(4) begin step();check(!busy && !start,"invalid count cannot start or become busy");end
   end else begin
   go=1;#1;check(load,"payload loads only on admission");step();go=0;
   check(busy && selected==hold_kind,"request accepted with stable channel");
   check(n==length,"accepted count preserved");
   repeat(4) begin step();check(!start && busy,"wait for both resources");end
   // A second GO while pending cannot overwrite metadata or start a transaction.
   go=1;channel=3;count=7;rw=!rw;step();go=0;
   check(!load && n==length && selected==hold_kind,"pending GO ignored");
   if(hold_kind==2) begin master_busy=0;repeat(3)begin step();check(!start,"read waits for streaming leg");end end
   master_busy=0;acq_busy=0;step();check(start,"start when both resources free");
   step();check(!start && busy,"single-cycle start, pending until completion");
   done=1;step();done=0;check(!busy && rx==48'h55abcdef1234,"completion and readback");
   end
  end
 end
 check(starts==9,"one start per accepted transaction");
 count=2;go=1;master_busy=1;step();go=0;reset=0;step();
 check(!busy && !start && !load,"reset aborts pending request");
 $display("RESULTS: %0d passed, 0 failed",checks);$display("STATUS: PASS");$finish;
end
initial begin #100000;$fatal(1,"timeout");end
endmodule
