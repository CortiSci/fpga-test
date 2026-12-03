`timescale 1ns/1ps
module tb_device_identity;
reg clk=0; always #10 clk=~clk;
reg rst_n=0;
integer tick_count=0;
wire tick=tick_count==499;
always @(posedge clk) tick_count <= tick ? 0 : tick_count+1;
reg [15:0] addr=0, wdata=0;
reg we=0;
wire [15:0] rdata;
wire flash_busy, flash_valid, flash_error,soft_reset;
wire [15:0] flash_word_data;
wire [7:0] memory_addr,host_addr;
wire memory_write;
wire [15:0] memory_data,memory_read,host_read;
wire build_selected=addr==7 || addr==8 || addr==9;
build_id #(.HASH(32'h89abcdef),.DIRTY(1)) store(.clk(clk),.we(memory_write),.addr_a(memory_addr),.addr_b(build_selected && !flash_busy ? {6'b100000,addr[1:0]} : host_addr),
    .wdata(memory_data),.rdata_b(host_read));
esn_efb dut(
    .memory_read(host_read),.host_read(host_read),.memory_addr(memory_addr),
    .host_addr(host_addr),.memory_write(memory_write),.memory_data(memory_data),
    .clk(clk),.tick_2k5(tick),.rst_n(rst_n && !soft_reset),
    .flash_word_data(flash_word_data),.flash_busy(flash_busy),
    .flash_valid(flash_valid),.flash_error(flash_error),.flash_word_addr(addr[6:0]));
reg_map_v2 regs(
    .build_word(host_read),.clk(clk),.rst_n(rst_n),.addr(addr),.wdata(wdata),.we(we),.rdata(rdata),
    .flash_word_data(flash_word_data),.flash_busy(flash_busy),
    .flash_valid(flash_valid),.flash_error(flash_error),.sw_reset(soft_reset),
    .cdc_ovfl_live(1'b0),.fault_frame_sent(1'b0),.fault_flags_sent(5'b0));
integer passed=0;
integer i;
task check(input bit condition,input string message);
 begin if(!condition) $fatal(1,"FAIL: %s",message); passed=passed+1; end
endtask
task restart;
 begin @(negedge clk); rst_n=0; repeat(3) @(negedge clk); rst_n=1; end
endtask
task read_check(input [15:0] a,input [15:0] expected);
 begin addr=a; repeat(2) @(negedge clk); #1; check(rdata===expected,$sformatf("register %h expected %h got %h",a,expected,rdata));end
endtask
task write_reg(input [15:0] a,input [15:0] value);
 begin @(negedge clk);addr=a;wdata=value;we=1;@(negedge clk);we=0;repeat(2) @(negedge clk);end
endtask
task finished;
 integer cycles;
 begin cycles=0;while(flash_busy && cycles<80000) begin @(negedge clk);cycles++;end
 check(!flash_busy,"bounded configuration read");end
endtask
// Signature bytes 0..63, digest bytes 64..95, then the TraceID from the model.
task whole_identity(input bit blank);
 begin
  read_check(16'h0062,1);
  for(i=0;i<32;i++) read_check(16'h0200+16'(i),blank ? 16'hffff : 16'(i*2*256+i*2+1));
  for(i=0;i<16;i++) read_check(16'h0220+16'(i),blank ? 16'hffff : 16'((64+i*2)*256+65+i*2));
  read_check(16'h0230,16'hdead);read_check(16'h0231,16'hbeef);
  read_check(16'h0232,16'hcafe);read_check(16'h0233,16'hf00d);
  for(i=52;i<128;i++) read_check(16'h0200+16'(i),0);
 end
endtask
// Cleanup needs the interface to answer; lost arbitration only bounds it.
task nothing_published(input bit released);
 begin
  read_check(16'h0062,4);
  for(i=0;i<128;i++) read_check(16'h0200+16'(i),0);
  if(released) check(!dut.efb_inst.enabled && !dut.efb_inst.selected,"failed read releases the configuration interface");
 end
endtask
integer fault, phase, cleanup_before;
initial begin
 for(i=0;i<96;i++) dut.efb_inst.ufm[i]=8'(i);
 // The read starts by itself after reset. Nothing is visible until it ends.
 restart();read_check(16'h0062,2);read_check(16'h0200,0);read_check(16'h0230,0);
 // Transient TX, RX and ACK stalls are tolerated within each deadline.
 dut.efb_inst.tx_block=1;repeat(30) @(negedge clk);dut.efb_inst.tx_block=0;
 dut.efb_inst.rx_block=1;repeat(40) @(negedge clk);dut.efb_inst.rx_block=0;
 dut.efb_inst.ack_block=1;repeat(20) @(negedge clk);
 addr=7;repeat(10) @(negedge clk);
 check(flash_busy,"build-address selection does not interrupt EFB operation");dut.efb_inst.ack_block=0;
 finished();whole_identity(0);
 read_check(7,16'h89ab);read_check(8,16'hcdef);read_check(9,1);
 write_reg(7,0);write_reg(8,0);write_reg(9,0);
 read_check(7,16'h89ab);read_check(8,16'hcdef);read_check(9,1);
 check(dut.efb_inst.protocol_errors==0,"documented framing, operands, UFM address, page count and dummy page");
 check(!dut.efb_inst.enabled && !dut.efb_inst.selected,"configuration interface released");
 check(dut.efb_inst.disabled_count==2 && dut.efb_inst.bypass_count==2,"disable plus bypass after each of the two reads");
 // The window is read-only, and the retired request registers do nothing.
 cleanup_before=dut.efb_inst.disabled_count;
 for(i=0;i<52;i++) write_reg(16'h0200+16'(i),16'hface);
 write_reg(16'h0061,200);write_reg(16'h0061,201);write_reg(16'h0063,1);write_reg(16'h0064,1);
 check(!flash_busy && dut.efb_inst.disabled_count==cleanup_before,"no host write starts a read");
 read_check(16'h0061,0);read_check(16'h0063,0);read_check(16'h0064,0);
 read_check(16'h0065,0);read_check(16'h0066,0);
 read_check(16'h0022,0);read_check(16'h0080,0); // retired aliases
 whole_identity(0);
 // A receive stall in the middle of the UFM data is also tolerated.
 write_reg(16'h0000,1);wait(dut.ufm_phase && dut.rx_kind==1 && dut.rx_op);dut.efb_inst.rx_block=1;
 repeat(30) @(negedge clk);dut.efb_inst.rx_block=0;
 finished();whole_identity(0);
 // A permanent fault in either read ends the attempt with one error and no
 // data, after bounded cleanup. A soft reset is the retry.
 for(phase=0;phase<2;phase++) for(fault=0;fault<3;fault++) begin
   restart();
   if(phase) wait(dut.ufm_phase && dut.rx_kind==1 && dut.rx_index==50);
   case(fault) 0:dut.efb_inst.rx_block=1; 1:dut.efb_inst.ack_block=1; 2:dut.efb_inst.arbitration_lost=1; endcase
   finished();
   check(!dut.wb_stb_r,"cleanup is bounded without an acknowledgement");
   dut.efb_inst.rx_block=0;dut.efb_inst.ack_block=0;dut.efb_inst.arbitration_lost=0;
   nothing_published(fault==0);
   repeat(5000) @(negedge clk);
   check(!flash_busy,"a failed read is not repeated by itself");
   write_reg(16'h0000,1);read_check(16'h0062,2);read_check(16'h0200,0);
   finished();whole_identity(0);
 end
 // Reset or soft reset during a read discards it and starts again.
 restart();wait(dut.ufm_phase && dut.rx_kind==1 && dut.rx_index==50);
 restart();read_check(16'h0062,2);read_check(16'h0200,0);finished();whole_identity(0);
 write_reg(16'h0000,1);wait(dut.ufm_phase && dut.rx_kind==1 && dut.rx_index==50);
 write_reg(16'h0000,1);read_check(16'h0062,2);read_check(16'h0230,0);finished();whole_identity(0);
 // Blank flash must stay blank, not be replaced by a fabricated valid signature.
 for(i=0;i<96;i++) dut.efb_inst.ufm[i]=8'hff;
 restart();finished();whole_identity(1);
 read_check(7,16'h89ab);read_check(8,16'hcdef);read_check(9,1);
 $display("RESULTS: %0d passed, 0 failed",passed);$display("STATUS: PASS");$finish;
end
initial begin #400000000;$fatal(1,"test timeout");end
endmodule
