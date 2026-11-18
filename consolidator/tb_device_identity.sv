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
wire flash_request, flash_busy, flash_valid, flash_error,soft_reset;
wire [15:0] flash_requested_block, flash_word_data, flash_block_index, flash_byte_count;
esn_efb dut(
    .clk(clk),.tick_2k5(tick),.rst_n(rst_n && !soft_reset),
    .flash_request(flash_request),.flash_requested_block(flash_requested_block),
    .flash_word_data(flash_word_data),.flash_block_index(flash_block_index),
    .flash_byte_count(flash_byte_count),.flash_busy(flash_busy),
    .flash_valid(flash_valid),.flash_error(flash_error),.flash_word_addr(addr[6:0]));
reg_map_v2 regs(
    .clk(clk),.rst_n(rst_n),.addr(addr),.wdata(wdata),.we(we),.rdata(rdata),
    .flash_request(flash_request),.flash_requested_block(flash_requested_block),
    .flash_word_data(flash_word_data),.flash_block_index(flash_block_index),
    .flash_byte_count(flash_byte_count),.flash_busy(flash_busy),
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
 begin cycles=0;while(flash_busy && cycles<20000) begin @(negedge clk);cycles++;end
 check(!flash_busy,"bounded configuration read");end
endtask
integer block_num, word_num, byte_num, cleanup_before;
reg [15:0] expected_word;
initial begin
 for(i=0;i<64;i++) dut.efb_inst.ufm[i]=8'(i);
 restart();read_check(16'h0062,0);read_check(16'h0200,0);
 // No boot cache: all objects use the same request/status/data interface.
 write_reg(16'h0061,201);read_check(16'h0062,2);read_check(16'h0200,0);
 dut.efb_inst.tx_block=1;repeat(30) @(negedge clk);dut.efb_inst.tx_block=0;
 dut.efb_inst.rx_block=1;repeat(40) @(negedge clk);dut.efb_inst.rx_block=0;
 dut.efb_inst.ack_block=1;repeat(20) @(negedge clk);dut.efb_inst.ack_block=0;
 finished();read_check(16'h0062,1);read_check(16'h0064,8);
 read_check(16'h0200,16'hdead);read_check(16'h0201,16'hbeef);
 read_check(16'h0202,16'hcafe);read_check(16'h0203,16'hf00d);read_check(16'h0204,0);
 write_reg(16'h0061,200);finished();read_check(16'h0062,1);read_check(16'h0064,64);
 for(i=0;i<32;i++) begin
   read_check(16'h0200+16'(i),16'(i*2*256+i*2+1));
   @(negedge clk);we=1;wdata=16'hface;@(negedge clk);we=0;
   read_check(16'h0200+16'(i),16'(i*2*256+i*2+1));
 end
 read_check(16'h0220,0);read_check(16'h027f,0);
 read_check(16'h0022,0);read_check(16'h0080,0); // retired aliases
 check(dut.efb_inst.protocol_errors==0,"documented framing, operands and dummy page");
 check(!dut.efb_inst.enabled && !dut.efb_inst.selected,"configuration interface released");
 check(dut.efb_inst.disabled_count==2 && dut.efb_inst.bypass_count==2,"disable plus bypass for each object");
 // Read every byte of the actual configuration region in ascending blocks.
 read_check(16'h0065,16'hc7e0);read_check(16'h0066,0);
 for(block_num=0;block_num<200;block_num++) begin
   cleanup_before=dut.efb_inst.flush_count;
   write_reg(16'h0061,16'(block_num));read_check(16'h0062,2);read_check(16'h0200,0);
   finished();read_check(16'h0062,1);read_check(16'h0063,16'(block_num));
   read_check(16'h0064,block_num==199 ? 224 : 256);
   for(word_num=0;word_num<(block_num==199 ? 112 : 128);word_num++) begin
     byte_num=block_num*256+word_num*2;
     expected_word={8'(byte_num ^ (byte_num>>8)),8'((byte_num+1) ^ ((byte_num+1)>>8))};
     read_check(16'h0200+16'(word_num),expected_word);
   end
   check(dut.efb_inst.flush_count==cleanup_before+2,"reset EFB FIFOs before and after block read");
   check(!dut.efb_inst.selected && !dut.efb_inst.enabled,"read releases flash interface");
 end
 read_check(16'h0270,0);read_check(16'h027f,0);
 check(dut.efb_inst.protocol_errors==0,"configuration command operands, dummy page and boundaries");
 write_reg(16'h0200,16'hffff);read_check(16'h0200,16'hc7c6);
 write_reg(16'h0065,0);read_check(16'h0065,16'hc7e0);
 write_reg(16'h0061,202);read_check(16'h0062,4);read_check(16'h0200,0);
 write_reg(16'h0061,16'hffff);read_check(16'h0062,4);
 // Transient TX/RX/ACK backpressure, then retry after a permanent RX timeout.
 write_reg(16'h0061,0);dut.efb_inst.tx_block=1;
 repeat(30) @(negedge clk);dut.efb_inst.tx_block=0;
 dut.efb_inst.ack_block=1;repeat(30) @(negedge clk);dut.efb_inst.ack_block=0;
 wait(dut.flash_busy && dut.rx_kind==1 && dut.rx_op);dut.efb_inst.rx_block=1;
 repeat(30) @(negedge clk);dut.efb_inst.rx_block=0;
 finished();read_check(16'h0062,1);read_check(16'h0200,16'h0001);
 cleanup_before=dut.efb_inst.disabled_count;
 write_reg(16'h0061,1);dut.efb_inst.rx_block=1;finished();
 read_check(16'h0062,4);read_check(16'h0064,0);read_check(16'h0200,0);
 check(dut.efb_inst.disabled_count==cleanup_before+1 && !dut.efb_inst.enabled,"timeout disables configuration access");
 dut.efb_inst.rx_block=0;write_reg(16'h0061,1);finished();read_check(16'h0062,1);
 // Changing object invalidates the previous object until completion.
 write_reg(16'h0061,201);read_check(16'h0200,0);finished();read_check(16'h0200,16'hdead);
 write_reg(16'h0061,2);read_check(16'h0200,0);finished();read_check(16'h0200,16'h0203);
 // Overlapping requests must not expose data from either block.
 write_reg(16'h0061,2);wait(dut.flash_busy && dut.rx_kind==1 && dut.rx_index==50);write_reg(16'h0061,3);finished();read_check(16'h0062,4);
 check(!dut.efb_inst.selected && !dut.efb_inst.enabled,"overlap cleanup");
 write_reg(16'h0061,3);finished();read_check(16'h0062,1);read_check(16'h0200,16'h0302);
 dut.efb_inst.ack_block=1;write_reg(16'h0061,0);finished();read_check(16'h0062,4);
 dut.efb_inst.ack_block=0;write_reg(16'h0061,0);finished();read_check(16'h0062,1);
 // Reset during read clears all published state; there is no automatic read.
 write_reg(16'h0061,2);wait(dut.flash_busy && dut.rx_kind==1 && dut.rx_index==50);restart();read_check(16'h0062,0);read_check(16'h0200,0);
 write_reg(16'h0061,199);finished();read_check(16'h0062,1);
 // The host soft-reset command also invalidates an in-flight image block.
 write_reg(16'h0061,2);wait(dut.flash_busy && dut.rx_kind==1 && dut.rx_index==50);
 write_reg(16'h0000,1);read_check(16'h0062,0);read_check(16'h0200,0);
 write_reg(16'h0061,0);finished();read_check(16'h0062,1);
 // Blank flash must stay blank, not be replaced by a fabricated valid signature.
 for(i=0;i<64;i++) dut.efb_inst.ufm[i]=8'hff;
 restart();write_reg(16'h0061,200);finished();read_check(16'h0200,16'hffff);read_check(16'h021f,16'hffff);
 // Each object has bounded failure/cleanup and can recover with a new request.
 for(i=199;i<=201;i++) begin
   dut.efb_inst.rx_block=1;write_reg(16'h0061,16'(i));finished();
   read_check(16'h0062,4);read_check(16'h0200,0);read_check(16'h0064,0);
   check(!dut.efb_inst.enabled,"best effort cleanup after RX timeout");
   dut.efb_inst.rx_block=0;write_reg(16'h0061,16'(i));finished();read_check(16'h0062,1);
 end
 dut.efb_inst.ack_block=1;write_reg(16'h0061,200);finished();read_check(16'h0062,4);
 check(!dut.wb_stb_r,"no-ACK cleanup bounded");
 dut.efb_inst.ack_block=0;dut.efb_inst.arbitration_lost=1;write_reg(16'h0061,200);finished();read_check(16'h0062,4);
 dut.efb_inst.arbitration_lost=0;write_reg(16'h0061,200);finished();read_check(16'h0062,1);
 $display("RESULTS: %0d passed, 0 failed",passed);$display("STATUS: PASS");$finish;
end
initial begin #100000000;$fatal(1,"test timeout");end
endmodule
