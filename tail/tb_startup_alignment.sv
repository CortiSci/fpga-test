`timescale 1ns/1ps
// Free-running ASIC source; stop/restart the physical SPI clock without
// resetting the ASIC or tail. Check actual wire payload, not DUT internals.
module tb_startup_alignment;
    reg clk=0, roclk=0, rst_n=0, gate=0, run=0;
    always #10 clk=~clk;
    always #195.3125 roclk=~roclk;
    wire tailclk, mosi, ss, tailmosi, tailss, pre, miso;
    assign #2 tailclk=~clk & gate;
    assign #2 tailmosi=mosi;
    assign #2 tailss=ss;
    reg miso_ff=0;
    assign #2 miso=miso_ff;
    always @(posedge tailclk) miso_ff<=pre;
    integer position=0, sweep=0;
    reg [15:0] data=0;
    reg frame=0;
    always @(negedge roclk) begin
        frame=position<2;
        data={sweep[5:0],position[9:0]};
        position=(position+1)%1024;
        if(position==0) sweep++;
    end
    wire release_frame, reset_epoch, toggle;
    wire [31:0] drops;
    tail_asic_transaction #(.CONTROL_REGISTERS(1),.CURRENT_SENSE(1)) commands(
        .clk(tailclk),.rst_n(rst_n),.fault(1'b0),.blocked(1'b1),
        .sclk(tailclk),.ss_n(tailss),.mosi(tailmosi),.asic_miso(1'b0),
        .release_frame(release_frame),.reset_epoch(reset_epoch),
        .current_status(8'b0),.current_result(8'b0));
    asic_pull_tx tail(roclk,rst_n,data,frame,tailclk,1'b1,1'b0,1'b0,
        tailmosi,tailss,pre,drops,toggle,release_frame,reset_epoch);
    wire [15:0] word;
    wire valid,raw,err,gap,anchored,flush,unused_clk,unused_miso;
    reg done=0;
    spi_ch_pull reader(clk,rst_n,miso,run,1'b0,1'b0,done,5'd0,
        unused_clk,mosi,ss,word,valid,raw,err,gap,anchored,flush,unused_miso);
    integer received=0, completed=0, bank_id=0, passes=0, epoch=0;
    always @(negedge clk) begin
        done=0;
        if(!rst_n || !run || flush) received=0;
        else begin
            if(err) $fatal(1,"epoch %0d: parity/header error",epoch);
            if(valid) begin
                if(received==0) bank_id=word[15:10];
                if(word[9:0]!==received[9:0] || word[15:10]!==bank_id[5:0])
                    $fatal(1,"epoch %0d: position %0d got %h",epoch,received,word);
                passes++; received++;
                if(received==1024) begin done=1; received=0; completed++; end
            end
        end
    end
    integer goal;
    initial begin
        // Original failing streaming-tail startup phase, then restart at
        // word zero, within a wide frame pulse, and throughout a sweep.
        #358361; rst_n=0; #1000; rst_n=1; #170;
        for(epoch=0;epoch<12;epoch++) begin
            @(posedge clk); gate=1; run=1;
            goal=completed+2;
            wait(completed==goal);
            // Interrupt a partly transmitted bank, preserving stale serial
            // state and source banks while SCLK is stopped.
            wait(received==37+epoch);
            @(posedge clk); run=0;
            repeat(4) @(posedge clk);
            gate=0;
            wait(position==(epoch*97)%1024);
            @(negedge roclk); #(epoch*13+1);
        end
        $display("RESULTS: %0d passed, 0 failed",passes);
        $display("STATUS: PASS"); $finish;
    end
    initial begin #30_000_000; $fatal(1,"startup/restart timeout epoch %0d",epoch); end
endmodule
