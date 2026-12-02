`timescale 1ns/1ps
// Production transaction parameters; 20.48 MHz. Injected faults verify the
// safety boundary, not watchdog elapsed time (covered by its deadline bench).
module tb_impedance_sequence;
    reg clk=0,sclk=0,rst=0,ss=1,mosi=0,fault=0,blocked=0;
    always #24.4140625 clk=~clk;
    wire pending,response,aclk,am,capture;
    wire [1:0] cs,mode;
    integer edges=0,writes=0,passes=0,capture_cycles=0;
    reg [23:0] word=0;
    reg allow_partial=0;
    always @(posedge clk) if(capture) capture_cycles++;
    tail_asic_transaction #(.CONTROL_REGISTERS(1),.CURRENT_SENSE(1)) dut(
        .clk(clk),.rst_n(rst),.fault(fault),.blocked(blocked),
        .sclk(sclk),.ss_n(ss),.mosi(mosi),.asic_miso(1'b0),
        .pending(pending),.response(response),.asic_sclk(aclk),.asic_mosi(am),.asic_ss_n(cs),
        .capture_active(capture),.capture_mode(mode),.current_status(8'b0),.current_result(8'b0));
    task check(input bit ok,input string label);
        if(!ok) $fatal(1,"FAIL: %s",label); passes++;
    endtask
    always @(negedge cs[1]) begin edges=0;word=0;end
    always @(posedge aclk) begin word={word[22:0],am};edges++;end
    always @(posedge cs[1]) if(rst && edges) begin
        if(!allow_partial || edges==24) begin
            check(edges==24 && cs[0],"whole pixel command on correct ASIC chip select");
            check(word==24'hc51107 || word==24'hc51101,"only injection or clear written");
            writes++;
        end
        edges=0;
    end
    task byte_xfer(input [7:0] value,output [7:0] answer);
        for(integer b=7;b>=0;b--) begin
            sclk=0;mosi=value[b];#10;sclk=1;#1;answer[b]=response;#9;
        end
        sclk=0;
    endtask
    reg [7:0] ignored,status;
    task command(input [7:0] op,input [7:0] value);
        #20;ss=0;#10;byte_xfer(op,ignored);byte_xfer(value,ignored);ss=1;#20;
    endtask
    task read(input [7:0] index,output [7:0] value);
        #20;ss=0;#10;byte_xfer(11,ignored);byte_xfer(index,ignored);byte_xfer(0,value);ss=1;#20;
    endtask
    task submit(input [7:0] row,input [7:0] parity,input [15:0] dwell);
        #20;ss=0;#10;byte_xfer(12,ignored);byte_xfer(row,ignored);byte_xfer(parity,ignored);
        byte_xfer(dwell[15:8],ignored);byte_xfer(dwell[7:0],ignored);ss=1;#20;
    endtask
    task reset;
        allow_partial=1;rst=0;#100;rst=1;#100;fault=0;
        writes=0;capture_cycles=0;allow_partial=0;
    endtask
    task finish_request;
        wait(dut.phase==0 && !dut.active);#100;read(0,status);
    endtask
    initial begin
        rst=1;#1;reset();
        for(integer bad=0;bad<5;bad++) begin
            submit(bad==0 ? 64:3,bad==1 ? 1:bad==2 ? 4:3,bad==3 ? 0:bad==4 ? 1001:5);
            #1000;read(0,status);
            check(status[2] && !pending && writes==0 && cs==3,"invalid row/parity/dwell rejected independently");
        end
        command(1,31);command(6,1);
        for(integer op=9;op<=14;op++) if(op==9 || op==13 || op==14) begin
            command(8'(op),8'h5a);
            check(dut.controls==31 && dut.self_test && !dut.release_frame && !dut.reset_epoch,
                  "wrong A5 token leaves control state unchanged");
        end
        for(integer dwell=1;dwell<=5;dwell+=4) begin
            reset();submit(3,3,16'(dwell));check(pending,"measurement accepted");
            wait(capture);#1;
            check(writes==72 && mode==3 && !dut.self_test,"68 clears, injection and row advance before capture");
            for(integer i=1;i<4;i++) begin read(8'(i),status);check(status==0,"no echo during capture");end
            command(6,1);check(!dut.self_test,"pending request blocks self-test mode change");
            command(2,1);check(dut.telemetry==0,"pending request blocks telemetry enable");
            submit(3,3,1);read(0,status);check(status[2] && status[0],"pending measurement rejects overwrite");
            wait(!capture);check(capture_cycles==20480*dwell,"exact production-clock multi-ms dwell");
            finish_request();check(status==6 && writes==140,"completion follows 68 cleanup writes");
        end
        reset();submit(63,2,1000);wait(capture);#1;
        check(mode==2 && dut.dwell_ms==1000 && writes==132,"maximum legal row and dwell accepted without truncation");
        command(2,0);finish_request();check(status[3] && !pending && !capture,"long dwell can be explicitly stopped and retired");
        reset();submit(0,2,16);wait(capture);#1;
        check(dut.dwell_ms==16,"dwell high byte-independent boundary retained");
        command(2,0);finish_request();check(status[3] && !capture,"16 ms dwell interrupted safely");
        // Stop, reset and safety fault at every phase; no illegal-state forcing.
        for(integer kind=0;kind<3;kind++) for(integer phase=1;phase<=5;phase++) begin
            integer before_cleanup,after_abort;
            reset();submit(3,3,5);
            wait(dut.phase==phase);
            if(phase!=4) begin wait(aclk);#100;end else #100000;
            allow_partial=1;
            if(kind==0) begin
                command(2,0);
                wait(dut.abort_sync[1]==dut.abort_seen && dut.phase==5 && !dut.active);
                before_cleanup=writes;
                finish_request();
                check(status[3] && !status[0] && !capture && writes-before_cleanup==68,
                      "stop clears all injection positions before completion");
            end else begin
                if(kind==1) rst=0; else fault=1;
                #1;check(cs==3 && !aclk && !am && !capture,"reset/fault immediately parks ASIC pins");
                read(0,status);
                if(kind==2) begin
                    check(status[3] && !status[0],"fault status suppresses pending completion");
                    command(1,31);command(6,1);command(2,1);
                    check(dut.controls==0 && !dut.self_test && dut.telemetry==0,"fault blocks output controls");
                    submit(3,3,1);read(0,status);check(status[2],"fault rejects new measurement");
                end
                rst=1;fault=0;
            end
            after_abort=writes;
            for(integer i=1;i<4;i++) begin read(8'(i),status);check(status==0,"abandoned echo unavailable");end
            #100000;check(writes==after_abort && cs==3 && !capture,"clearing fault/reset never replays abandoned request");
            allow_partial=0;
            submit(0,2,1);wait(capture);wait(!capture);finish_request();
            check(status==2,"explicit new measurement recovers after every interruption");
        end
        $display("RESULTS: %0d passed, 0 failed",passes);$display("STATUS: PASS");$finish;
    end
    initial begin #200000000;$fatal(1,"sequence timeout");end
endmodule
