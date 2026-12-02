`timescale 1ns/1ps
module tb_device_identity;
reg clk=0; always #10 clk=~clk;
reg rst_n=0;
integer tick_count=0;
wire tick=tick_count==19999; // production 400 us tick at 50 MHz
always @(posedge clk) tick_count <= tick ? 0 : tick_count+1;
reg [15:0] addr=0,wdata=0;
reg we=0;
wire [15:0] rdata,identity_word_data;
wire [5:0] identity_status;
wire soft_reset;
esn_efb dut(.clk(clk),.rst_n(rst_n && !soft_reset),.tick_2k5(tick),
 .identity_word_addr(addr[5:0]),.identity_word_data(identity_word_data),.identity_status(identity_status));
reg_map_v2 regs(.clk(clk),.rst_n(rst_n),.addr(addr),.wdata(wdata),.we(we),.rdata(rdata),
 .identity_word_data(identity_word_data),.identity_status(identity_status),.sw_reset(soft_reset),
 .cdc_ovfl_live(1'b0),.fault_frame_sent(1'b0),.fault_flags_sent(5'b0));
integer passed=0,i,obj,reads_before;
reg [15:0] expected;
task check(input bit condition,input string message);
 begin if(!condition) $fatal(1,"FAIL: %s",message);passed++;end
endtask
task restart;
 begin @(negedge clk);rst_n=0;repeat(3) @(negedge clk);rst_n=1;end
endtask
task read_check(input [15:0] a,input [15:0] value);
 begin addr=a;repeat(2) @(negedge clk);#1;check(rdata===value,$sformatf("%h expected %h got %h",a,value,rdata));end
endtask
task write_reg(input [15:0] a,input [15:0] value);
 begin @(negedge clk);addr=a;wdata=value;we=1;@(negedge clk);we=0;repeat(2) @(negedge clk);end
endtask
task finished;
 integer cycles;
 begin cycles=0;while(identity_status==0 && cycles<1500000) begin @(negedge clk);cycles++;end
 check(identity_status!=0,"startup terminates within 30 ms without any host request");end
endtask
task objects(input [2:0] failed);
 begin
  read_check(16'h62,{10'b0,failed[2],!failed[2],failed[1],!failed[1],failed[0],!failed[0]});
  for(integer j=0;j<128;j++) begin
   expected=0;
   if(j<4 && !failed[0]) case(j) 0:expected=16'hdead;1:expected=16'hbeef;2:expected=16'hcafe;3:expected=16'hf00d;endcase
   if(j>=16 && j<32 && !failed[1]) expected=16'((64+2*(j-16))*256+65+2*(j-16));
   if(j>=32 && j<64 && !failed[2]) expected=16'(2*(j-32)*256+2*(j-32)+1);
   read_check(16'h200+16'(j),expected);
   write_reg(16'h200+16'(j),16'haaaa);read_check(16'h200+16'(j),expected);
  end
 end
endtask
initial begin
 for(i=0;i<96;i++) dut.efb_inst.ufm[i]=8'(i);
 dut.efb_inst.flash_busy_reads=25;
 restart();read_check(16'h62,0);read_check(16'h200,0);
 wait(dut.efb_inst.ready_reads==1);
 check(dut.efb_inst.serial_reads==0 && dut.efb_inst.digest_reads==0,"no object access before flash ready");
 finished();objects(0);
 check(dut.efb_inst.ready_reads==26,"busy flash polled until ready");
 check(dut.efb_inst.serial_reads==1 && dut.efb_inst.digest_reads==1 && dut.efb_inst.signature_reads==1,"each object read once");
 check(dut.efb_inst.protocol_errors==0,"documented EFB commands, page pointers, lengths and dummy bytes");
 check(!dut.efb_inst.enabled && !dut.efb_inst.selected,"EFB released after load");
 reads_before=dut.efb_inst.flush_count;
 for(i=0;i<96;i++) dut.efb_inst.ufm[i]=0;
 for(i=16'h61;i<=16'h64;i++) write_reg(16'(i),16'hffff);
 #1000000;objects(0);read_check(16'h61,0);read_check(16'h63,0);read_check(16'h64,0);
 check(dut.efb_inst.flush_count==reads_before,"status/data held; writes cannot trigger read or retry");
 for(i=0;i<96;i++) dut.efb_inst.ufm[i]=8'(i);
 for(obj=0;obj<3;obj++) begin
  dut.efb_inst.object_fail=3'(1<<obj);reads_before=dut.efb_inst.serial_reads;
  restart();finished();objects(3'(1<<obj));
  check(dut.efb_inst.serial_reads==reads_before+1,"failed object not retried");
  dut.efb_inst.object_fail=0;#1000000;objects(3'(1<<obj));
 end
 restart();finished();objects(0);
 // Readiness never completes, and transport acknowledgement never arrives.
 dut.efb_inst.flash_busy_reads=1000000;restart();finished();objects(7);
 dut.efb_inst.flash_busy_reads=0;dut.efb_inst.ack_block=1;
 restart();finished();objects(7);check(!dut.wb_stb_r,"dead EFB cannot trap startup");
 dut.efb_inst.ack_block=0;restart();finished();objects(0);
 // A software reset invalidates and automatically reloads; no request command.
 write_reg(0,1);read_check(16'h62,0);finished();objects(0);
 $display("RESULTS: %0d passed, 0 failed",passed);$display("STATUS: PASS");$finish;
end
initial begin #200000000;$fatal(1,"identity test timeout");end
endmodule
