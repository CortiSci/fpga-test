`timescale 1ns/1ps
module tb_buffered_control_link;
    reg clk=0,rst=0,sclk=0,ss=0,mosi=0;
    wire miso,ct,pet,clear,fault,ro,led,test_sig,shdn,mclk;
    wire [4:0] controls;
    integer passes=0;
    always #24.437927664 clk=~clk;
    localparam MODE=2, CAPABILITIES=255;
    tail_asic_transaction #(.CONTROL_REGISTERS(1),.CURRENT_SENSE(1)) spi (
        .clk(clk),.rst_n(rst),.fault(fault),.blocked(1'b0),.sclk(sclk),.ss_n(ss),.mosi(mosi),
        .current_status(8'b0),.current_result(8'b0),.asic_miso(1'b0),.response(miso),.controls(controls),.control_toggle(ct),
        .command_toggle(pet),.clear_toggle(clear));
    tail_control_bridge bridge (
        .clk(clk),.rst_n(rst),.spi_controls(controls),.control_toggle(ct),
        .command_toggle(pet),.word_toggle(1'b0),.clear_toggle(clear),
        .ro_rst_n(ro),.led_n(led),.test_enable(test_sig),.amp_shdn(shdn),
        .mclk_enable(mclk),.watchdog_fault(fault)
    );
    task check(input bit ok,input string name);
        if(!ok) $fatal(1,"FAIL: %s",name); passes++;
    endtask
    task byte_xfer(input [7:0] tx, output [7:0] rx);
        for(integer i=7;i>=0;i--) begin
            sclk=0;mosi=tx[i];#10;sclk=1;#1;rx[i]=miso;#9;
        end
        sclk=0;
    endtask
    reg [7:0] response, unused;
    task command(input [7:0] op,input [7:0] value);
        ss=0;#10;byte_xfer(op,unused);byte_xfer(value,unused);
        byte_xfer(0,response);#10;ss=1;
        repeat(5) @(negedge clk);
    endtask
    initial begin
        rst=1;#1;rst=0;#1;ss=1;#10; repeat(3) @(negedge clk);rst=1;
        command(7,0);check(response==CAPABILITIES,"discover buffered capture, independent controls and watchdog");
        command(1,8'h1f);check(ro && mclk && test_sig && !shdn && led,"atomic control write");
        command(1,8'h15);check(ro && mclk && test_sig && shdn && !led,"test enabled without amplifier");
        command(1,8'h19);check(ro && mclk && !test_sig && !shdn,"amplifier enabled without test");
        repeat(1843220) @(negedge clk);
        check(fault && !ro && !mclk && !test_sig && shdn,"SPI clock loss reaches safe state");
        command(8,0);check(response==1,"sticky watchdog status readable");
        command(1,8'h1f);check(fault && !ro,"control write cannot bypass fault");
        command(9,8'h00);check(fault,"invalid clear key rejected");
        command(9,8'ha5);check(!fault && !ro && !mclk && shdn,"clear does not restart outputs");
        command(1,8'h19);check(ro && mclk && !shdn,"separate explicit write recovers");
        $display("RESULTS: %0d passed, 0 failed",passes);
        $display("STATUS: PASS");$finish;
    end
    initial begin #100000000; $fatal(1,"timeout");end
endmodule
