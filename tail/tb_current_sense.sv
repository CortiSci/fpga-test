`timescale 1ns/1ps
// Public SPI contract plus bounded EFB mailbox; no analog ADC model assumed.
module tb_current_sense;
    reg clk=0,rst=1,sclk=0,ss=1,mosi=0,drdy=1;
    always #24.438 clk=~clk;
    tri1 scl,sda;
    wire response,request,write;
    wire [3:0] address;
    wire [7:0] data,status,result;
    integer passes=0,wb_transactions=0;
    tail_asic_transaction #(.CONTROL_REGISTERS(1),.CURRENT_SENSE(1),.BUILD_HASH(32'h1a2b3c4d),.BUILD_DIRTY(1'b1)) decoder(
        .clk(1'b0),.rst_n(rst),.fault(1'b0),.blocked(1'b0),
        .sclk(sclk),.ss_n(ss),.mosi(mosi),.asic_miso(1'b0),.response(response),
        .current_status(status),.current_result(result),.current_request(request),
        .current_write(write),.current_address(address),.current_data(data));
    tail_current_sense dut(.clk(clk),.rst_n(rst),.sclk(sclk),.request(request),
        .write(write),.address(address),.data(data),.drdy_n(drdy),
        .status(status),.result(result),.scl(scl),.sda(sda));
    always @(posedge clk) if(dut.active && dut.wb_ack) wb_transactions++;
    task check(input bit ok,input string name);
        if(!ok) $fatal(1,"FAIL: %s",name); passes++;
    endtask
    task byte_xfer(input [7:0] value,output [7:0] value_rx);
        for(integer i=7;i>=0;i--) begin
            sclk=0;mosi=value[i];#50;sclk=1;#1;value_rx[i]=response;#49;
        end
        sclk=0;
    endtask
    reg [7:0] ignored,value;
    task xfer(input [7:0] op,sel,payload,output [7:0] reply);
        #50;ss=0;#50;byte_xfer(op,ignored);byte_xfer(sel,ignored);
        byte_xfer(payload,reply);#50;ss=1;#50;
    endtask
    task submit(input [7:0] sel,payload);
        xfer('h30,sel,payload,ignored);
    endtask
    task read(input [7:0] index,output [7:0] reply);
        xfer('h31,index,0,reply);
    endtask
    integer before_count;
    initial begin
        #1;rst=0;#100;rst=1;
        read(0,value);check(value==0,"reset has no valid result");
        xfer(7,0,0,value);check(value==8'h1a,"build identifier byte 0");
        xfer(7,1,0,value);check(value==8'h2b,"build identifier byte 1");
        xfer(7,2,0,value);check(value==8'h3c,"build identifier byte 2");
        xfer(7,3,0,value);check(value==8'h4d,"build identifier byte 3");
        xfer(7,4,0,value);check(value==8'h01,"uncommitted-changes flag");
        xfer(7,5,0,value);check(value==8'h00,"unused build index reads zero");
        submit('h80,'h80); // I2C control enable
        #1000;check(dut.done && dut.ack==request,"Wishbone finishes without SPI or ASIC clocks");
        read(0,value);check(value==2,"successful completion");
        check(dut.efb.i2c_control==8'h80,"writes EFB primary control at 0x40");
        submit(0,0);#1000;read(1,value);check(value==8'h80,"readback through response byte two");
        submit('h82,14);#1000;submit(2,0);#1000;read(1,value);check(value==14,"prescaler round trip");
        before_count=wb_transactions;
        #50;ss=0;#50;byte_xfer('h30,ignored);byte_xfer('h80,ignored);ss=1;
        #1000;check(wb_transactions==before_count,"truncated request has no side effect");
        submit('h8a,1);read(0,value);check(value[3],"out-of-range register rejected");
        submit('h90,1);read(0,value);check(value[3],"reserved selector bits rejected");
        check(wb_transactions==before_count,"invalid requests never enter EFB");
        dut.efb.ack_block=1;submit('h82,99);read(0,value);check(value[0],"busy visible");
        submit('h80,0);read(0,value);check(value[3] && value[0],"busy overwrite rejected");
        #15000;read(0,value);check(value[3:0]==14,"missing acknowledgement terminates with error");
        read(1,value);check(value==0,"timeout does not return old data as valid");
        check(!dut.active,"timed-out Wishbone cycle released");
        dut.efb.ack_block=0;
        submit(2,0);#1000;read(0,value);check(value==2,"new request recovers and clears rejection");
        read(1,value);check(value==14,"rejected and timed-out writes did not replace the register");
        drdy=0;read(0,value);check(value[4],"active-low DRDY synchronized");
        drdy=1;read(0,value);check(!value[4],"DRDY release synchronized");
        read(9,value);check(value==0,"unsupported result index returns zero");
        // A disconnected ADC NACK is distinct from a completed Wishbone access.
        submit('h84,'h80);#1000;submit('h81,'h90);#10000;
        submit(5,0);#1000;read(1,value);
        check(value[7] && value[5],"I2C NACK delivered to host, not hidden by WB success");
        submit('h81,'h40);#3000;
        dut.efb.ack_block=1;submit('h82,77);#100;rst=0;#100;
        check(!dut.active && !request,"reset cancels a pending request");
        dut.efb.ack_block=0;rst=1;read(0,value);check(value==0,"reset clears stale status");
        submit(2,0);#1000;read(1,value);check(value==14,"reset restores configured prescaler");
        for(integer bitn=0;bitn<8;bitn++) begin
            submit('h82,8'(1<<bitn));#1000;submit(2,0);#1000;read(1,value);
            check(value==8'(1<<bitn),"all EFB readback bits round trip");
        end
        submit(8,0);#1000;read(0,value);check(value==2,"legal high register address accepted");
        $display("RESULTS: %0d passed, 0 failed",passes);$display("STATUS: PASS");$finish;
    end
    initial begin #1000000;$fatal(1,"FAIL: bench timeout");end
endmodule
