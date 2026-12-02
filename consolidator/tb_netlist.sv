`timescale 1ns/1ps
// Public pins only: the same stimulus is valid for synthesized logic.
module tb_netlist;
    reg mclk=0, usbclk=0, reset_n=0;
    always #24.4140625 mclk=~mclk;
    always #7.5 usbclk=~usbclk;
    wire [15:0] data;
    wire [1:0] be;
    wire rxf,txe,rd,wr,oe,usbreset,led;
    GSR gsr(.GSR(reset_n));
    PUR pur(.PUR(reset_n));
    consolidator_top dut(
        .MCLK_20_48M_FPGA(mclk), .USB_FIFO_CLK(usbclk), .DEVRST_N(reset_n),
        .PROGRAMN(1'b1), .FAULTN(1'b1), .DaisyChain_input0(1'b0),
        .USB_FIFO_D(data), .USB_FIFO_BE(be), .USB_FIFO_RXF_N(rxf),
        .USB_FIFO_TXE_N(txe), .USB_FIFO_RD_N(rd), .USB_FIFO_WR_N(wr),
        .USB_FIFO_OE_N(oe), .USB_RESET_N(usbreset), .LEDn_0(led),
        .SPI_MISO_LEG5(1'b0),.SPI_MISO_LEG6(1'b0),
        .SPI_MISO_LEG7(1'b0),.SPI_MISO_LEG8(1'b0));
    ft600q_tlm #(.TELEM_FRAME_LEN(4105)) host(
        .clk_66m(usbclk),.rst_n(usbreset),.usb_fifo_d(data),.usb_fifo_be(be),
        .rxf_n(rxf),.txe_n(txe),.rd_n(rd),.wr_n(wr),.oe_n(oe));
    integer passes=0;
    reg [15:0] magic,flags,address,value;
    task command(input [15:0] f,input [15:0] a,input [15:0] d);
        host.send_command_frame(16'hAA55,f,a,d);
        host.wait_response_frame_typed(magic,flags,address,value);
        if (magic!==16'h55AA || flags!==f || address!==a)
            $fatal(1,"Response framing/order: %h %h %h",magic,flags,address);
        passes=passes+1;
    endtask
    task read_expected(input [15:0] a,input [15:0] expected);
        command(16'h0000,a,0);
        if (value!==expected) $fatal(1,"Register %h expected %h got %h",a,expected,value);
        passes=passes+1;
    endtask
    integer i;
    initial begin
        #500 reset_n=1;
        #200000;
        read_expected(16'h0006,16'h0002);
        for(i=0;i<16;i=i+1) begin
            command(16'h0001,16'h0004,16'h0001<<i);
            read_expected(16'h0004,16'h0001<<i);
            command(16'h0001,16'h0003,i[0]);
            if(led!==!i[0]) $fatal(1,"LED polarity/readout");
        end
        host.set_txe_backpressure(1);
        host.send_command_frame(16'hAA55,16'h0000,16'h0004,0);
        #5000;
        host.set_txe_backpressure(0);
        host.wait_response_frame_typed(magic,flags,address,value);
        if(magic!==16'h55AA || address!==16'h0004 || value!==16'h8000)
            $fatal(1,"Pending response lost during USB backpressure");
        reset_n=0; #500; reset_n=1; #200000;
        read_expected(16'h0004,16'hcefa);
        read_expected(16'h0003,1);
        $display("STATUS: PASS (%0d assertions)",passes+1);
        $finish;
    end
    initial begin #2000000; $fatal(1,"Netlist timeout"); end
endmodule
