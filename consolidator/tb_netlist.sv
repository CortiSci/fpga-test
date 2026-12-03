`timescale 1ns/1ps
// Public pins only: the same stimulus is valid for synthesized logic.
module tb_netlist;
    reg mclk=0, usbclk=0, reset_n=0;
    always #24.4140625 mclk=~mclk;
    always #7.5 usbclk=~usbclk;
    wire [15:0] data;
    wire [1:0] be;
    wire rxf,txe,rd,wr,oe,usbreset,led;
    wire [3:0] tail_miso,tail_mosi,tail_sclk,tail_ss;
    GSR gsr(.GSR(reset_n));
    PUR pur(.PUR(reset_n));
    consolidator_top dut(
        .MCLK_20_48M_FPGA(mclk), .USB_FIFO_CLK(usbclk), .DEVRST_N(reset_n),
        .PROGRAMN(1'b1), .FAULTN(1'b1), .DaisyChain_input0(1'b0),
        .USB_FIFO_D(data), .USB_FIFO_BE(be), .USB_FIFO_RXF_N(rxf),
        .USB_FIFO_TXE_N(txe), .USB_FIFO_RD_N(rd), .USB_FIFO_WR_N(wr),
        .USB_FIFO_OE_N(oe), .USB_RESET_N(usbreset), .LEDn_0(led),
        .SPI_MISO_LEG5(tail_miso[0]),.SPI_MISO_LEG6(tail_miso[1]),
        .SPI_MISO_LEG7(tail_miso[2]),.SPI_MISO_LEG8(tail_miso[3]),
        .SPI_MOSI_LEG5(tail_mosi[0]),.SPI_MOSI_LEG6(tail_mosi[1]),
        .SPI_MOSI_LEG7(tail_mosi[2]),.SPI_MOSI_LEG8(tail_mosi[3]),
        .SPI_SCLK_LEG5(tail_sclk[0]),.SPI_SCLK_LEG6(tail_sclk[1]),
        .SPI_SCLK_LEG7(tail_sclk[2]),.SPI_SCLK_LEG8(tail_sclk[3]),
        .SPI_SS_LEG5(tail_ss[0]),.SPI_SS_LEG6(tail_ss[1]),
        .SPI_SS_LEG7(tail_ss[2]),.SPI_SS_LEG8(tail_ss[3]));
    for(genvar ch=0;ch<4;ch++) begin: tails
        netlist_tail_source #(.INDEX(ch)) source(reset_n,mclk,tail_sclk[ch],tail_ss[ch],tail_mosi[ch],tail_miso[ch]);
    end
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
    task tail_write(input integer ch,input [15:0] payload);
        command(1,16'h30,payload);command(1,16'h31,16'h4c|ch);
        #40000;
        command(0,16'h31,0);
        if(value[3]) $fatal(1,"Tail configuration did not finish");
        passes++;
    endtask
    function automatic [31:0] crc_word(input [31:0] seed,input [15:0] w);
        reg [31:0] c;c=seed;
        for(integer b=0;b<16;b++) c=(c>>1)^((c[0]^w[b^8]) ? 32'hedb88320:0);
        return c;
    endfunction
    task telemetry(input bit require_clean);
        reg [15:0] h,previous;reg [31:0] c;
        host.wait_telemetry_frame_v3_typed(h);
        if(h!==1) $fatal(1,"telemetry header");passes++;
        c=crc_word(32'hffffffff,h);
        c=crc_word(c,host.v3_count_lo);c=crc_word(c,host.v3_count_hi);
        for(integer j=0;j<4096;j++) c=crc_word(c,host.v3_data[j]);
        for(integer ch=0;ch<4;ch++) begin
            c=crc_word(c,host.v3_phase[ch]);
            if(require_clean && (host.v3_phase[ch]&16'h53ff)!=0)
                $fatal(1,"netlist LEG%0d unavailable/parity error: %h",ch+5,host.v3_phase[ch]);
            if((host.v3_phase[ch]&16'h53ff)==0) begin
                previous=host.v3_data[ch];
                for(integer j=1;j<1024;j++) begin
                    if(host.v3_data[4*j+ch]!==16'(previous+1))
                        $fatal(1,"netlist LEG%0d sample order at %0d",ch+5,j);
                    previous=host.v3_data[4*j+ch];passes++;
                end
            end
        end
        if({host.v3_crc[0],host.v3_crc[1]}!==~c) $fatal(1,"netlist telemetry CRC");passes++;
    endtask
    integer i;
    reg [31:0] expected_build;
    integer expected_dirty;
    initial begin
        if(!$value$plusargs("build_id=%h",expected_build) || !$value$plusargs("build_dirty=%d",expected_dirty))
            $fatal(1,"Expected build identifier must be supplied");
        #500 reset_n=1;
        #200000;
        read_expected(16'h0006,16'h0002);
        read_expected(7,expected_build[31:16]);read_expected(8,expected_build[15:0]);read_expected(9,16'(expected_dirty));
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
        read_expected(7,expected_build[31:16]);read_expected(8,expected_build[15:0]);read_expected(9,16'(expected_dirty));
        read_expected(16'h0003,1);
        command(1,2,15);command(1,16'h60,1);
        for(integer ch=0;ch<4;ch++) begin tail_write(ch,16'h0111);tail_write(ch,16'h0201);end
        command(1,16'h60,0);command(1,16'h140,15);
        telemetry(0);telemetry(1);telemetry(1);
        command(1,16'h140,0);
        command(1,16'h140,15);
        telemetry(0);telemetry(1);
        command(1,16'h140,0);
        $display("STATUS: PASS (%0d assertions)",passes+1);
        $finish;
    end
    initial begin #10000000; $fatal(1,"Netlist timeout"); end
endmodule

// RTL source fixture at the physical SPI pins. Consolidator is synthesized;
// tails are not. ASIC words are an independently generated monotonic counter.
module netlist_tail_source #(parameter INDEX=0)(input rst_n,mclk,sclk,ss,mosi,output miso);
    reg ro_clk=0;always #195.3125 ro_clk=~ro_clk;
    reg [15:0] sample=INDEX*4096;
    reg [9:0] position=0;
    always @(negedge ro_clk) if(!rst_n) begin sample<=INDEX*4096;position<=0;end
        else begin sample<=sample+1'b1;position<=position+1'b1;end
    wire [1:0] telemetry_mode;
    wire release_frame,reset_epoch,response,stream_pre;
    wire [4:0] controls;
    tail_asic_transaction #(.CONTROL_REGISTERS(1),.CURRENT_SENSE(1)) commands(
        .clk(mclk),.rst_n(rst_n),.fault(1'b0),.blocked(1'b0),.sclk(sclk),.ss_n(ss),.mosi(mosi),.asic_miso(1'b0),
        .response(response),.controls(controls),.telemetry(telemetry_mode),
        .release_frame(release_frame),.reset_epoch(reset_epoch),.current_status(8'b0),.current_result(8'b0));
    asic_pull_tx stream(.ro1_clk(ro_clk),.rst_n(rst_n),.ro1_sd(sample),.ro1_frame(position==0),
        .sclk(sclk),.telem_en(telemetry_mode==1 && controls[0] && controls[4]),.imp_en(1'b0),.lane_sel(1'b0),
        .mosi(mosi),.ss_n(ss),.stream_miso_pre(stream_pre),.release_frame(release_frame),.reset_epoch(reset_epoch));
    reg stream_ff=0;
    always @(posedge sclk or negedge rst_n) if(!rst_n)stream_ff<=0;else stream_ff<=stream_pre;
    assign miso=ss ? stream_ff:response;
endmodule
