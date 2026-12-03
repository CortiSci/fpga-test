`timescale 1ns/1ps
module tb_spi_snapshot;
reg clk=0;always #10 clk=~clk;
reg rst_n=0,go=0,acq_busy=1,concurrent=0;
reg [2:0] requested_bytes=5;
reg [5:0] divider=1;
reg [47:0] payload=48'h0a1234567800;
wire [47:0] tx,rx;
wire [2:0] n;
wire busy,start,load,done,master_busy,wr,sclk,mosi,ss;
spi_cfg_ctrl control(.clk(clk),.rst_n(rst_n),.cfg_go(go),.cfg_ch(2'b0),.cfg_rw(1'b1),
 .cfg_n_bytes(requested_bytes),.cfg_addr(payload[47:40]),.cfg_wdata(payload[39:32]),.cfg_wdata_ext(payload[31:0]),
 .cfg_busy(busy),.spi_tx_data(tx),.spi_load(load),.spi_n_bytes(n),.spi_write_mode(wr),
 .spi_start(start),.spi_rx_data(rx),.spi_done(done),.spi_busy_in(master_busy),.acq_busy(acq_busy));
spi_master #(.LOCAL_COMMANDS(1),.PRELOAD_TX(1)) master(.clk(clk),.rst_n(rst_n),.tx_data(tx),.n_bytes(n),
 .start(start),.load_tx(load),.write_mode(wr),.concurrent_write(concurrent),.rx_data(rx),.done(done),.busy(master_busy),
 .spi_clk_pre(divider),.spi_sclk_direct(sclk),.spi_mosi(mosi),.spi_miso(1'b0),.spi_ss_n(ss));
reg [63:0] received=0;integer bits=0,passes=0;
always @(posedge sclk) if(!ss && !concurrent) begin received={received[62:0],mosi};bits++;end
// Continuous telemetry clock launches one command bit per core cycle.
always @(negedge clk) if(!ss && concurrent) begin received={received[62:0],mosi};bits++;end
task check(input bit condition,input string msg);
 begin if(!condition)$fatal(1,"FAIL: bytes=%0d divider=%0d concurrent=%0d: %s",requested_bytes,divider,concurrent,msg);passes++;end
endtask
task run(input [47:0] value);
 integer expected_bits;
 reg [63:0] expected;
 begin
  @(negedge clk); #1;
  payload=value;acq_busy=1;bits=0;received=0;
  expected_bits=int'(requested_bytes)*8;
  // Accepted payloads retain their snapshot; invalid counts never clock pins.
  expected={value[47:8],24'b0}>>(64-expected_bits);
  @(negedge clk);go=1;@(negedge clk);go=0;
  if(requested_bytes!=2 && requested_bytes!=3 && requested_bytes!=5) begin
   repeat(8)@(negedge clk);
   check(!busy && !load && !start && ss && bits==0,"invalid length leaves pins idle");
  end else begin
  check(busy,"controller pending");
  // Host may prepare the next register payload during a pending transfer.
  payload=~value;repeat(8)@(negedge clk);
  go=1;@(negedge clk);go=0;repeat(8)@(negedge clk);
  check(bits==0,"wait for pin ownership");
  acq_busy=0;wait(!busy);@(negedge clk);#1;
  check(bits==expected_bits,"exact transaction length");
  check(received===expected,"original snapshot, all bits in order, zero extension");
  end
 end
endtask
reg [47:0] random_state=48'hc35ad4195e27;
initial begin
 repeat(4)@(negedge clk);rst_n=1;
 run(48'h0a1234567800);run(48'hfedcba987600);
 for(integer mode=0;mode<2;mode++) begin
  concurrent=mode!=0;
  for(integer div=0;div<4;div++) begin
   case(div) 0:divider=0;1:divider=1;2:divider=31;3:divider=63;endcase
   for(integer length=0;length<8;length++) begin
    requested_bytes=3'(length);
    random_state={random_state[46:0],random_state[47]^random_state[27]^random_state[26]^random_state[0]};
    run(random_state);run(48'h0);run(48'hffffffffffff);
   end
  end
 end
 $display("RESULTS: %0d passed, 0 failed",passes);$display("STATUS: PASS");$finish;
end
initial begin #20000000;$fatal(1,"timeout");end
endmodule
