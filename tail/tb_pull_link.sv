`timescale 1ns/1ps
// Pin-level link oracle: arbitrary data, delayed pins, FIFO backpressure,
// source overrun, and an injected parity bit error. No payload DUT overrides.
module tb_pull_link;
    reg clk=0, roclk=0, rst_n=0, run=0, consume=1, inject=0, ss_glitch=0;
    reg cfg_hold=0, expect_recovery_gap=0, grant_hold=0, early_release=0;
    always #10 clk=~clk;
    always #195.3125 roclk=~roclk;
    wire tailclk, mosi, ss, tailmosi, tailss, pre, miso;
    assign #2 tailclk=~clk;
    assign #2 tailmosi=mosi && !grant_hold;
    assign #2 tailss=ss && !ss_glitch;
    reg miso_ff=0;
    assign #2 miso=miso_ff;
    integer srcword=0, srcframe=0;
    reg [15:0] data=0;
    reg frame=0;
    always @(negedge roclk) if (rst_n) begin
        frame=srcword==0;
        data={srcframe[5:0],srcword[9:0]};
        srcword=(srcword+1)%1024;
        if (srcword==0) srcframe++;
    end
    wire [31:0] drops;
    wire toggle, release_frame, reset_epoch;
    tail_asic_transaction #(.CONTROL_REGISTERS(1),.CURRENT_SENSE(1)) commands(
        .clk(tailclk),.rst_n(rst_n),.fault(1'b0),.blocked(1'b1),
        .sclk(tailclk),.ss_n(tailss),.mosi(tailmosi),.asic_miso(1'b0),
        .current_status(8'b0),.current_result(8'b0),.release_frame(release_frame),.reset_epoch(reset_epoch));
    asic_pull_tx tail(roclk,rst_n,data,frame,tailclk,1'b1,1'b0,1'b0,
                      tailmosi,tailss,pre,drops,toggle,release_frame || early_release,reset_epoch);
    reg injected=0;
    always @(posedge tailclk) begin
        miso_ff<=pre;
        if(inject && !injected && tail.state==4 && !tail.header_word) begin
            miso_ff<=!pre; injected<=1;
        end
    end
    reg [4:0] count=0;
    reg done=0;
    wire [15:0] word;
    wire valid,raw,err,gap,anchored,flush,unused_clk,unused_miso;
    spi_ch_pull reader(clk,rst_n,miso,run,cfg_hold,1'b0,done,count,
        unused_clk,mosi,ss,word,valid,raw,err,gap,anchored,flush,unused_miso);
    integer received=0, completed=0, errors=0, gaps=0, passes=0;
    integer bank_id=0, next_count;
    reg gap_seen=0;
    reg check_sequence_boundary=0;
    reg [2:0] sequence_boundaries=0;
    always @(posedge tailclk) if(check_sequence_boundary && tail.state==tail.HEADER &&
                                tail.available && tailmosi && tailss) begin
        reg [31:0] seq_before,expected_before;
        seq_before=tail.sequence_number;expected_before=tail.expected_sequence;
        #1;
        if(tail.word!=={15'h2d6b,seq_before!=expected_before} ||
           tail.expected_sequence!==(seq_before+32'd1))
            $fatal(1,"sequence rollover changed the header/gap contract");
        case(seq_before)
            32'hfffffffe:sequence_boundaries[0]=1;
            32'hffffffff:sequence_boundaries[1]=1;
            0:sequence_boundaries[2]=1;
        endcase
        passes+=2;
    end
    always @(negedge clk) if(rst_n) begin
        done=0;
        if(err) errors++;
        if(gap && !gap_seen) gaps++;
        gap_seen=gap;
        if(flush) begin count=0; received=0; end
        else begin
            next_count=count;
            if(consume && count!=0) next_count--;
            if(valid) begin
                if(received==0) begin
                    bank_id=word[15:10];
                    if(expect_recovery_gap) begin
                        if(!gap) $fatal(1,"configuration reset lost source continuity without a gap flag");
                        expect_recovery_gap=0; passes++;
                    end
                end
                if(word[9:0]!==received[9:0] || word[15:10]!==bank_id[5:0])
                    $fatal(1,"mixed/repeated/rotated bank: pos %0d data %h",received,word);
                received++; next_count++; passes++;
                if(received>1024) $fatal(1,"read beyond bank end");
            end
            if(next_count>4) $fatal(1,"backpressure reserve exhausted: %0d",next_count);
            count=next_count;
            if(received==1024 && count==0) begin
                done=1; received=0; completed++;
            end
        end
    end
    time rate_start;
    initial begin
        #100; rst_n=1; run=1;
        // Public grant/release inputs: available data must not advance without
        // a grant; an early release must not truncate the owned bank.
        wait(reader.state==reader.WAIT_START && tail.state==tail.HEADER);
        repeat(3) @(negedge tailclk); grant_hold=1;
        wait(tail.available);
        repeat(40) @(negedge tailclk);
        if(tail.state!=tail.HEADER || pre) $fatal(1,"ungranted available header advanced");
        passes++; grant_hold=0;
        wait(received==50);
        @(negedge tailclk); early_release=1;
        repeat(3) @(negedge tailclk);
        if(tail.state==tail.HEADER) $fatal(1,"early release reset active bank");
        early_release=0; passes++;
        @(negedge tailclk);
        while(tail.state!=1 || !tailmosi) @(negedge tailclk);
        ss_glitch=1;
        @(negedge tailclk); ss_glitch=0;
        wait(received==100); @(posedge clk); consume=0;
        #2_000_000;
        if(count<2 || drops==0) $fatal(1,"stall did not fill FIFO and overrun source");
        consume=1;
        wait(completed==6);
        if(gaps==0 || errors!=0) $fatal(1,"source loss must flag overflow, not parity");
        wait(received==100); inject=1;
        wait(injected); wait(errors!=0);
        wait(completed==9);
        wait(received==100); @(posedge clk); cfg_hold=1;
        repeat(100) @(posedge clk);
        @(negedge clk); cfg_hold=0; expect_recovery_gap=1;
        wait(completed==10);
        if(expect_recovery_gap) $fatal(1,"configuration recovery was not exercised");
        rate_start=$time;
        wait(completed==20);
        if($time-rate_start < 3_999_000 || $time-rate_start > 4_001_000)
            $fatal(1,"steady-state throughput is not 2500 sweeps/s: ten sweeps took %0t",$time-rate_start);
        // Initialize only arithmetic boundaries; payloads still traverse the
        // real capture banks and serial pins. This is not an endurance test.
        @(posedge roclk);#1;
        tail.capture.sweeps.next_sequence=32'hfffffffe;
        check_sequence_boundary=1;
        wait(sequence_boundaries==7);passes++;
        wait(received==100);@(posedge clk);consume=0;
        @(posedge roclk);#1;
        tail.capture.sweeps.dropped_sweeps=32'hfffffffe;
        #2_000_000;
        if(drops!==32'hffffffff) $fatal(1,"link drop count did not saturate");
        #500000;
        if(drops!==32'hffffffff) $fatal(1,"link drop count wrapped after saturation");
        passes+=2;consume=1;
        begin
            integer before_recovery;
            before_recovery=completed;
            wait(completed>=before_recovery+2);
            @(posedge clk);cfg_hold=1;
            repeat(100) @(posedge clk);
            @(negedge clk);cfg_hold=0;expect_recovery_gap=1;
            before_recovery=completed;
            wait(completed>=before_recovery+2);
            if(drops!=0 || expect_recovery_gap) $fatal(1,"epoch reset failed to clear saturated count and recover");
            passes++;
        end
        $display("RESULTS: %0d passed, 0 failed",passes+4);
        $display("STATUS: PASS"); $finish;
    end
    initial begin #20_000_000; $fatal(1,"pull link timeout reader=%0d tail=%0d available=%0d held=%0d received=%0d completed=%0d",reader.state,tail.state,tail.available,grant_hold,received,completed); end
endmodule
