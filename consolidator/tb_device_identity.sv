`timescale 1ns/1ps
module tb_device_identity;
reg clk=0; always #10 clk=~clk;
reg rst_n=0;
integer tick_count=0;
wire tick=tick_count==499;
always @(posedge clk) tick_count <= tick ? 0 : tick_count+1;
reg [15:0] addr=0, wdata=0;
reg we=0;
wire [4:0] index=addr[6] ? {1'b0,addr[3:0]} : {3'b100,~addr[2],addr[0]};
wire [15:0] word_data, rdata;
wire ready,error;
esn_efb dut(.clk(clk),.tick_2k5(tick),.rst_n(rst_n),.word_addr(index),.word_data(word_data),.ready(ready),.error(error));
reg_map_v2 regs(.clk(clk),.rst_n(rst_n),.addr(addr),.wdata(wdata),.we(we),.rdata(rdata),
    .identity_word(word_data),.identity_status({error,ready}),
    .cdc_ovfl_live(1'b0),.fault_frame_sent(1'b0),.fault_flags_sent(5'b0));
integer passed=0;
integer i;
task check(input bit condition,input string message);
 begin if(!condition) $fatal(1,"FAIL: %s",message); passed=passed+1; end
endtask
task restart;
 begin @(negedge clk); rst_n=0; repeat(3) @(negedge clk); rst_n=1; end
endtask
task finished;
 integer cycles;
 begin cycles=0; while(!ready && !error && cycles<140000) begin @(negedge clk);cycles++;end
 check(ready || error,"bounded completion"); end
endtask
task read_check(input [15:0] a,input [15:0] expected);
 begin addr=a; repeat(2) @(negedge clk); #1; check(rdata===expected,$sformatf("register %h expected %h got %h",a,expected,rdata));end
endtask
initial begin
 for(i=0;i<32;i++) dut.efb_inst.ufm[i]=8'(i);
 restart(); read_check(16'h0040,0);
 // Transient FIFO and WB stalls must preserve ordering, with no duplicate bytes.
 dut.efb_inst.tx_block=1; repeat(30) @(negedge clk);dut.efb_inst.tx_block=0;
 dut.efb_inst.rx_block=1;repeat(40) @(negedge clk);dut.efb_inst.rx_block=0;
 dut.efb_inst.ack_block=1;repeat(20) @(negedge clk);dut.efb_inst.ack_block=0;
 finished(); check(ready && !error,"identity available");
 read_check(16'h0020,16'hcafe);read_check(16'h0021,16'hf00d);
 read_check(16'h0024,16'hdead);read_check(16'h0025,16'hbeef);
 read_check(16'h0022,1);read_check(16'h0023,16'h0120);
 for(i=0;i<16;i++) begin
   read_check(16'h0040+16'(i),16'(i*2*256+i*2+1));
   @(negedge clk);we=1;wdata=16'hface;@(negedge clk);we=0;
   read_check(16'h0040+16'(i),16'(i*2*256+i*2+1));
 end
 check(dut.efb_inst.protocol_errors==0,"documented framing, operands and dummy page");
 check(!dut.efb_inst.enabled && !dut.efb_inst.selected,"configuration interface released");
 check(dut.efb_inst.disabled_count==1 && dut.efb_inst.bypass_count==1,"disable plus bypass");
 // Blank flash must stay blank, not be replaced by a fabricated valid token.
 for(i=0;i<32;i++) dut.efb_inst.ufm[i]=8'hff;
 restart();finished();read_check(16'h0040,16'hffff);read_check(16'h004f,16'hffff);
 // Persistently blocked flash access reports failure and hides cached data.
 dut.efb_inst.rx_block=1;restart();finished();
 check(error && !ready,"RX timeout");read_check(16'h0040,0);read_check(16'h0020,0);
 repeat(1000) @(negedge clk);
 check(!dut.efb_inst.enabled,"best effort cleanup after timeout");
 dut.efb_inst.rx_block=0;dut.efb_inst.ack_block=1;restart();finished();
 check(error && !ready,"WB no-ACK timeout");
 repeat(66000) @(negedge clk);check(!dut.wb_stb_r,"no-ACK cleanup bounded");
 dut.efb_inst.ack_block=0;dut.efb_inst.arbitration_lost=1;restart();finished();
 check(error && !ready,"configuration arbitration timeout");
 dut.efb_inst.arbitration_lost=0;restart();finished();
 check(ready && !error,"reset recovers flash reader");
 $display("RESULTS: %0d passed, 0 failed",passed);$display("STATUS: PASS");$finish;
end
initial begin #20000000;$fatal(1,"test timeout");end
endmodule
