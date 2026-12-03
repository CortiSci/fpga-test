`timescale 1ns/1ps
// FT600 byte-validity reproducer: invalid lanes deliberately contain poison.
// Expected bytes are queued by the host stimulus, independently of the mover.
module tb_usb_rx_bytes;
    reg clk=0, core=0, rst=0;
    always #7.5 clk=~clk;
    always #10 core=~core;
    reg [15:0] host_word=0;
    reg [1:0] host_be=0;
    reg rxf=1, consumer_stall=0;
    wire [15:0] bus_data;
    wire rd,wr,oe;
    wire [1:0] bus_be=oe ? 2'bzz : host_be;
    assign bus_data=oe ? 16'hzzzz : host_word;
    wire [15:0] data, rx;
    wire valid,full,almost_full,empty,ready;
    wire launch_clk;
    assign #2.5 launch_clk=clk;
`ifdef REGIONAL_USB_ENABLE
    ft600_245_fifo_fsm #(.PHASED_OUTPUT(1),.REGIONAL_ENABLE(1)) mover(
`else
    ft600_245_fifo_fsm mover(
`endif
        .usb_fifo_clk(clk),.usb_launch_clk(launch_clk),.devrst_n(rst),
        .usb_fifo_d(bus_data),
`ifdef USB_RX_BYTE_ENABLE
        .usb_fifo_be(bus_be),
`endif
        .usb_fifo_rxf_n(rxf),.usb_fifo_txe_n(1'b1),
        .usb_fifo_rd_n(rd),.usb_fifo_wr_n(wr),.usb_fifo_oe_n(oe),
        .cmd_out_data(data),.cmd_out_valid(valid),.cmd_out_ready(!almost_full && !full),
        .tx_in_data(16'b0),.tx_in_valid(1'b0),.tx_in_ready(),
        .tx_in_queued_words(10'b0),.telemetry_active(1'b0),.tx_source_idle(1'b1),
        .dbg_state(),.byte_enable_n());
    cdc_fifo #(.WIDTH(16),.DEPTH_LOG2(5)) fifo(.wr_clk(clk),.wr_rst_n(rst),
        .wr_data(data),.wr_en(valid),.wr_full(full),.wr_almost_full(almost_full),
        .wr_half_full(),.rd_clk(core),.rd_rst_n(rst),.rd_data(rx),
        .rd_en(!empty && ready && !consumer_stall),.rd_empty(empty),.rd_level());
    wire [15:0] address,value;
    wire write;
    reg [15:0] scratch=0;
    integer writes=0,checks=0, queued=0, consumed=0, stalls=0;
    reg [7:0] expected[0:4095];
    cmd_decoder decoder(.clk(core),.rst_n(rst),.rx_data(rx),
        .rx_valid(!empty && !consumer_stall),.rx_ready(ready),
        .tx_data(),.tx_valid(),.tx_ready(1'b1),.reg_addr(address),
        .reg_wdata(value),.reg_we(write),.reg_ready(1'b1),.reg_rdata(scratch),
        .fault_src(5'b0),.parity_events(4'b0),.fault_frame_sent(),
        .fault_flags_sent(),.framer_busy(1'b0),.ctrl_early());
    always @(posedge core) if(rst && write) begin
        if(address!==16'h0004) $fatal(1,"unexpected register write %04h",address);
        scratch<=value; writes<=writes+1;
    end
    always @(posedge clk) if(rst && almost_full) stalls=stalls+1;
    always @(posedge clk) if(rst && valid) begin
        if(full) $fatal(1,"RX FIFO overflow");
        if(consumed+1>=queued) $fatal(1,"invalid byte emitted as command data");
        if(data!=={expected[consumed+1],expected[consumed]})
            $fatal(1,"byte corruption at offset %0d: got %04h expected %02h%02h",consumed,data,expected[consumed+1],expected[consumed]);
        consumed=consumed+2;
    end
    task beat(input [15:0] word_in,input [1:0] enables);
        begin
            @(negedge clk);
            host_word=word_in; host_be=enables; rxf=0;
            if(enables[0]) begin expected[queued]=word_in[7:0]; queued=queued+1; end
            if(enables[1]) begin expected[queued]=word_in[15:8]; queued=queued+1; end
            @(posedge clk);
            while(rd || oe) @(posedge clk);
            @(negedge clk); rxf=1;
        end
    endtask
    reg [7:0] command_bytes[0:7];
    task fragment(input integer first,input integer count);
        integer n;
        begin
            n=first;
            while(n<first+count) begin
                if(n+1<first+count) begin
                    beat({command_bytes[n+1],command_bytes[n]},2'b11); n=n+2;
                end else begin
                    beat({8'he7,command_bytes[n]},2'b01); n=n+1;
                end
            end
            repeat(8) @(negedge clk);
        end
    endtask
    task drain;
        integer wait_cycles;
        begin
            wait_cycles=0;
            while((consumed!=queued || !empty || !ready) && wait_cycles<2000) begin
                @(negedge core); wait_cycles=wait_cycles+1;
            end
            repeat(15) @(negedge core);
            if(consumed!=queued || !empty) $fatal(1,"bytes did not recover/drain");
        end
    endtask
    integer split,n,prior;
    initial begin
        command_bytes[0]=8'h55; command_bytes[1]=8'haa;
        command_bytes[2]=1; command_bytes[3]=0;
        command_bytes[4]=4; command_bytes[5]=0;
        command_bytes[6]=8'h78; command_bytes[7]=8'h56;
        repeat(5) @(negedge clk); rst=1;
        for(split=1;split<8;split=split+1) begin
            prior=writes;
            fragment(0,split);
            repeat(20) @(negedge core);
            if(writes!=prior) $fatal(1,"partial command wrote a register");
            fragment(split,8-split); drain();
            if(writes!=prior+1 || scratch!==16'h5678) $fatal(1,"fragmented write failed");
            checks=checks+1;
        end
        // Single-byte lanes and zero-byte beats must never insert padding.
        prior=writes;
        for(n=0;n<8;n=n+1) begin
            beat(16'hffff,2'b00);
            if(n%2) beat({command_bytes[n],8'hc9},2'b10);
            else beat({8'hd3,command_bytes[n]},2'b01);
        end
        drain(); if(writes!=prior+1) $fatal(1,"single-byte lanes failed");
        checks=checks+1;
        // Malformed complete command: no unintended write, next valid recovers.
        prior=writes; command_bytes[0]=0;
        fragment(0,3); fragment(3,5); drain();
        if(writes!=prior) $fatal(1,"bad magic modified register");
        command_bytes[0]=8'h55; fragment(0,5); fragment(5,3); drain();
        if(writes!=prior+1) $fatal(1,"valid command did not recover");
        checks=checks+1;
        // Exercise real FIFO backpressure with odd transfers while the
        // decoder is paused, including the final accepted read after ready falls.
        prior=writes; consumer_stall=1;
        fork
            begin repeat(400) @(negedge core); consumer_stall=0; end
            begin
                for(n=0;n<24;n=n+1) begin fragment(0,3);fragment(3,5); end
            end
        join
        drain();
        if(writes!=prior+24 || stalls==0) $fatal(1,"fragment backpressure failed");
        checks=checks+1;
        // Reset discards an unfinished byte as well as decoder/FIFO state.
        beat(16'he755,2'b01); repeat(5) @(negedge clk);
        rst=0; repeat(5) @(negedge clk); consumed=0;queued=0;rst=1;
        prior=writes;fragment(0,8);drain();
        if(writes!=prior+1) $fatal(1,"reset retained stale byte");
        checks=checks+1;
        $display("RESULTS: %0d passed, 0 failed",checks);
        $display("STATUS: PASS"); $finish;
    end
    initial begin #2000000; $fatal(1,"byte-validity bench timed out"); end
endmodule
