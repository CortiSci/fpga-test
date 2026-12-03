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
    .flash_request(flash_request),.flash_requested_block(flash_requested_block),
    .flash_word_data(flash_word_data),.flash_block_index(flash_block_index),
    .flash_byte_count(flash_byte_count),.flash_busy(flash_busy),
    .flash_valid(flash_valid),.flash_error(flash_error),.flash_word_addr(addr[6:0]));
reg_map_v2 regs(
    .build_word(host_read),.clk(clk),.rst_n(rst_n),.addr(addr),.wdata(wdata),.we(we),.rdata(rdata),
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
integer block_num, cleanup_before;
initial begin
 for(i=0;i<96;i++) dut.efb_inst.ufm[i]=8'(i);
 restart();read_check(16'h0062,0);read_check(16'h0200,0);
 read_check(7,16'h89ab);read_check(8,16'hcdef);read_check(9,1);
 write_reg(7,0);write_reg(8,0);write_reg(9,0);
 read_check(7,16'h89ab);read_check(8,16'hcdef);read_check(9,1);
 // No boot cache: all objects use the same request/status/data interface.
 write_reg(16'h0061,201);read_check(16'h0062,2);read_check(16'h0200,0);
 dut.efb_inst.tx_block=1;repeat(30) @(negedge clk);dut.efb_inst.tx_block=0;
 dut.efb_inst.rx_block=1;repeat(40) @(negedge clk);dut.efb_inst.rx_block=0;
 dut.efb_inst.ack_block=1;repeat(20) @(negedge clk);
 addr=7;repeat(10) @(negedge clk);
 check(flash_busy,"build-address selection does not interrupt EFB operation");dut.efb_inst.ack_block=0;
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
 // Stored digest occupies UFM bytes 64..95, distinct from the signature.
 write_reg(16'h0061,202);finished();read_check(16'h0062,1);
 read_check(16'h0063,202);read_check(16'h0064,32);
 for(i=0;i<16;i++) read_check(16'h0200+16'(i),16'((64+i*2)*256+65+i*2));
 read_check(16'h0210,0);read_check(16'h027f,0);
 check(dut.efb_inst.protocol_errors==0,"UFM address, page count and dummy page");
 write_reg(16'h0200,16'hffff);read_check(16'h0200,16'h4041);
 read_check(16'h0065,0);read_check(16'h0066,0);
 // Only the three preparation objects are readable.
 for(block_num=0;block_num<200;block_num++) begin
   write_reg(16'h0061,16'(block_num));read_check(16'h0062,4);read_check(16'h0200,0);
 end
 write_reg(16'h0061,203);read_check(16'h0062,4);
 write_reg(16'h0061,256);read_check(16'h0062,4);
 write_reg(16'h0061,16'hffff);read_check(16'h0062,4);
 // Transient TX/RX/ACK backpressure, then retry after a permanent RX timeout.
 write_reg(16'h0061,200);dut.efb_inst.tx_block=1;
 repeat(30) @(negedge clk);dut.efb_inst.tx_block=0;
 dut.efb_inst.ack_block=1;repeat(30) @(negedge clk);dut.efb_inst.ack_block=0;
 wait(dut.flash_busy && dut.rx_kind==1 && dut.rx_op);dut.efb_inst.rx_block=1;
 repeat(30) @(negedge clk);dut.efb_inst.rx_block=0;
 finished();read_check(16'h0062,1);read_check(16'h0200,16'h0001);
 cleanup_before=dut.efb_inst.disabled_count;
 write_reg(16'h0061,202);dut.efb_inst.rx_block=1;finished();
 read_check(16'h0062,4);read_check(16'h0064,0);read_check(16'h0200,0);
 check(dut.efb_inst.disabled_count==cleanup_before+1 && !dut.efb_inst.enabled,"timeout disables configuration access");
 dut.efb_inst.rx_block=0;write_reg(16'h0061,202);finished();read_check(16'h0062,1);
 // Changing object invalidates the previous object until completion.
 write_reg(16'h0061,201);read_check(16'h0200,0);finished();read_check(16'h0200,16'hdead);
 write_reg(16'h0061,200);read_check(16'h0200,0);finished();read_check(16'h0200,16'h0001);
 // Overlapping requests must not expose data from either block.
 write_reg(16'h0061,200);wait(dut.flash_busy && dut.rx_kind==1 && dut.rx_index==50);write_reg(16'h0061,202);finished();read_check(16'h0062,4);
 check(!dut.efb_inst.selected && !dut.efb_inst.enabled,"overlap cleanup");
 write_reg(16'h0061,202);finished();read_check(16'h0062,1);read_check(16'h0200,16'h4041);
 dut.efb_inst.ack_block=1;write_reg(16'h0061,200);finished();read_check(16'h0062,4);
 dut.efb_inst.ack_block=0;write_reg(16'h0061,200);finished();read_check(16'h0062,1);
 // Reset during read clears all published state; there is no automatic read.
 write_reg(16'h0061,200);wait(dut.flash_busy && dut.rx_kind==1 && dut.rx_index==50);restart();read_check(16'h0062,0);read_check(16'h0200,0);
 write_reg(16'h0061,202);finished();read_check(16'h0062,1);
 // The host soft-reset command also invalidates an in-flight object.
 write_reg(16'h0061,200);wait(dut.flash_busy && dut.rx_kind==1 && dut.rx_index==50);
 write_reg(16'h0000,1);read_check(16'h0062,0);read_check(16'h0200,0);
 write_reg(16'h0061,200);finished();read_check(16'h0062,1);
 // Blank flash must stay blank, not be replaced by a fabricated valid signature.
 for(i=0;i<96;i++) dut.efb_inst.ufm[i]=8'hff;
 restart();write_reg(16'h0061,200);finished();read_check(16'h0200,16'hffff);read_check(16'h021f,16'hffff);
 // Each object has bounded failure/cleanup and can recover with a new request.
 for(i=200;i<=202;i++) begin
   dut.efb_inst.rx_block=1;write_reg(16'h0061,16'(i));finished();
   read_check(16'h0062,4);read_check(16'h0200,0);read_check(16'h0064,0);
   check(!dut.efb_inst.enabled,"best effort cleanup after RX timeout");
   dut.efb_inst.rx_block=0;write_reg(16'h0061,16'(i));finished();read_check(16'h0062,1);
 end
 dut.efb_inst.ack_block=1;write_reg(16'h0061,200);finished();read_check(16'h0062,4);
 check(!dut.wb_stb_r,"no-ACK cleanup bounded");
 dut.efb_inst.ack_block=0;dut.efb_inst.arbitration_lost=1;write_reg(16'h0061,200);finished();read_check(16'h0062,4);
 dut.efb_inst.arbitration_lost=0;write_reg(16'h0061,200);finished();read_check(16'h0062,1);
 read_check(7,16'h89ab);read_check(8,16'hcdef);read_check(9,1);
 $display("RESULTS: %0d passed, 0 failed",passed);$display("STATUS: PASS");$finish;
end
initial begin #100000000;$fatal(1,"test timeout");end
endmodule
