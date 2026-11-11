`timescale 1ns/1ps
module tb_spi_snapshot;
reg clk=0;always #10 clk=~clk;
reg rst_n=0,go=0,acq_busy=1;
reg [47:0] payload=48'h0a1234567800;
wire [47:0] tx,rx;
wire [2:0] n;
wire busy,start,load,done,master_busy,wr,sclk,mosi,ss;
spi_cfg_ctrl control(.clk(clk),.rst_n(rst_n),.cfg_go(go),.cfg_ch(2'b0),.cfg_rw(1'b1),
 .cfg_n_bytes(3'd5),.cfg_addr(payload[47:40]),.cfg_wdata(payload[39:32]),.cfg_wdata_ext(payload[31:0]),
 .cfg_busy(busy),.spi_tx_data(tx),.spi_load(load),.spi_n_bytes(n),.spi_write_mode(wr),
 .spi_start(start),.spi_rx_data(rx),.spi_done(done),.spi_busy_in(master_busy),.acq_busy(acq_busy));
spi_master #(.LOCAL_COMMANDS(1),.PRELOAD_TX(1)) master(.clk(clk),.rst_n(rst_n),.tx_data(tx),.n_bytes(n),
 .start(start),.load_tx(load),.write_mode(wr),.concurrent_write(1'b0),.rx_data(rx),.done(done),.busy(master_busy),
 .spi_clk_pre(6'd1),.spi_sclk_direct(sclk),.spi_mosi(mosi),.spi_miso(1'b0),.spi_ss_n(ss));
reg [39:0] received=0;integer bits=0,passes=0;
always @(posedge sclk) if(!ss) begin received={received[38:0],mosi};bits++;end
task check(input bit condition,input string msg);
 begin if(!condition)$fatal(1,"FAIL: %s",msg);passes++;end
endtask
task run(input [47:0] value);
 begin
  payload=value;acq_busy=1;bits=0;received=0;
  @(negedge clk);go=1;@(negedge clk);go=0;
  check(busy,"controller pending");
  // Host may prepare the next register payload during a pending transfer.
  payload=48'hffffffffffff;repeat(8)@(negedge clk);
  go=1;@(negedge clk);go=0;repeat(8)@(negedge clk);
  check(bits==0,"wait for pin ownership");
  acq_busy=0;wait(!busy);@(negedge clk);
  check(bits==40,"exact five-byte transaction");
  check(received==value[47:8],"original snapshot, including first MOSI bit");
 end
endtask
initial begin
 repeat(4)@(negedge clk);rst_n=1;
 run(48'h0a1234567800);run(48'hfedcba987600);
 $display("RESULTS: %0d passed, 0 failed",passes);$display("STATUS: PASS");$finish;
end
initial begin #100000;$fatal(1,"timeout");end
endmodule
