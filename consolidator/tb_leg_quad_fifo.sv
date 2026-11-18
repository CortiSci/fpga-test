`timescale 1ns/1ps
// Contract checks for four independent bounded receive queues. Flush/reset
// wins over simultaneous arrivals/reads; overflow never changes word order.
module tb_leg_quad_fifo;
    reg clk=0, rst_n=0, sync_rst=0, tick_req=0;
    reg [3:0] valid=0, mask=15, flush=0, local_rst=0;
    reg [63:0] data=0;
    wire [63:0] result;
    wire tick_valid;
    wire [3:0] underflow, fill, full, empty, overflow, lost;
    wire [19:0] counts;
    always #10 clk=~clk;
    leg_quad_fifo dut(clk,rst_n,sync_rst,data[15:0],data[31:16],
        data[47:32],data[63:48],valid,tick_req,result[15:0],result[31:16],
        result[47:32],result[63:48],tick_valid,underflow,fill,full,empty,
        overflow,counts,lost,local_rst,mask,flush);
    reg [15:0] model[0:3][0:3];
    integer wr[0:3], rd[0:3], count[0:3];
    reg [3:0] sticky=0, expected_lost, expected_undf;
    reg [63:0] expected_result;
    reg pop, push, clear;
    integer passes=0, cycle=0, leg, n;
    reg [31:0] random_state=32'h734d15a9;
    function [31:0] next_random(input [31:0] x);
        reg [31:0] y;
        begin y=x^(x<<13); y=y^(y>>17); next_random=y^(y<<5); end
    endfunction
    task check(input bit okay, input string message);
        if (!okay) $fatal(1,"cycle %0d leg %0d: %s",cycle,leg,message);
        else passes++;
    endtask
    always @(posedge clk) if (rst_n) begin
        expected_lost=0;
        for(leg=0;leg<4;leg++) begin
            clear=sync_rst || local_rst[leg] || flush[leg];
            pop=tick_req && mask[leg] && count[leg]!=0 && !clear;
            push=valid[leg] && (count[leg]<4 || pop) && !clear;
            if(tick_req) begin
                expected_result[16*leg+:16]=pop ? model[leg][rd[leg]] : 0;
                expected_undf[leg]=!pop;
            end
            if(push) begin model[leg][wr[leg]]=data[16*leg+:16]; wr[leg]=(wr[leg]+1)%4; end
            if(pop) rd[leg]=(rd[leg]+1)%4;
            count[leg]=count[leg]+int'(push)-int'(pop);
            if(valid[leg] && !push && !clear) begin sticky[leg]=1; expected_lost[leg]=1; end
            if(clear) begin count[leg]=0; wr[leg]=0; rd[leg]=0; end
            if(sync_rst || local_rst[leg]) sticky[leg]=0;
        end
        #1;
        check(tick_valid===(tick_req && !sync_rst),"atomic tick completion");
        if(tick_req) begin
            check(result===expected_result,"ordered data or flagged zero, never stale words");
            check(underflow===expected_undf,"per-leg validity");
        end
        check(overflow===sticky && lost===expected_lost,"sticky/event loss flags");
        for(leg=0;leg<4;leg++) begin
            check(counts[leg*5+:5]===5'(count[leg]),"exact bounded occupancy");
            check(empty[leg]===(count[leg]==0) && full[leg]===(count[leg]==4),"empty/full");
        end
        cycle++;
    end
    initial begin
        for(n=0;n<4;n++) begin wr[n]=0; rd[n]=0; count[n]=0; end
        expected_result=0; expected_undf=15;
        repeat(3) @(negedge clk); rst_n=1;
        // Fill, reject excess arrivals, and exchange heads while full.
        repeat(6) begin @(negedge clk); valid=15; data=data+64'h0001000100010001; end
        repeat(10) begin @(negedge clk); tick_req=1; data=data+64'h0001000100010001; end
        // Flush and local reset on the exact read/write edge.
        @(negedge clk); flush=5; local_rst=10;
        @(negedge clk); flush=0; local_rst=0; valid=0;
        repeat(8) @(negedge clk);
        // Deterministic mixed masks, simultaneous arrivals, wraparound and reset.
        for(n=0;n<2000;n++) begin
            @(negedge clk);
            random_state=next_random(random_state);
            valid=random_state[3:0]; tick_req=random_state[4]; mask=random_state[8:5];
            flush=(n%37==0) ? random_state[12:9] : 0;
            local_rst=(n%113==0) ? random_state[16:13] : 0;
            sync_rst=n%211==0;
            data={16'(n+3000),16'(n+2000),16'(n+1000),16'(n)};
        end
        @(negedge clk); sync_rst=0; local_rst=0; flush=0; valid=0; tick_req=1; mask=15;
        repeat(6) @(negedge clk);
        check(empty==15 && counts==0,"all queues drain without duplication");
        $display("RESULTS: %0d passed, 0 failed",passes);
        $display("STATUS: PASS"); $finish;
    end
    initial begin #100000; $fatal(1,"queue timeout"); end
endmodule
