`timescale 1ns/1ps
module tb_asic_routing;
    reg clk=0,rst=0,sclk=0,ss=0,mosi=0;
    reg drdy=1,asic_reply=1;
    tri1 scl,sda;
    wire miso,aclk,am,cs0,cs1,test_sig,ro_rstn,led;
    wire [15:0] sd; // no ASIC driver: high impedance unless the pin test drives it
    wire [19:0] asic_pins={cs1,cs0,aclk,am,sd};
    integer passes=0,edges=0;
    reg [23:0] captured=0;
    always #24.414 clk=~clk;
    tail dut (
        .RO1_SD(sd),.RO1_FRAME(1'b0),.RO1_CLK(clk),.RO_RSTn(ro_rstn),
        .SPI_RO_MOSI(am),.SPI_RO_MISO(asic_reply),.SPI_RO_SCLK(aclk),
        .SPI_RO_SS0_B(cs0),.SPI_RO_SS1_B(cs1),
        .FPGA_SPI_MOSI(mosi),.FPGA_SPI_MISO(miso),.FPGA_SPI_SCLK(sclk),.FPGA_SPI_SS(ss),
        .MCLK_EN(),.TEST_SIG(test_sig),.REC_TEST_AMP_SHDN(),.MCLK_20_48M(clk),.DEVRST_N(rst),
        .SDA_CurrentSense_ADC(sda),.SCL_CurrentSense_ADC(scl),.DRDY_CurrentSense_ADC(drdy),.LEDn_0(led));
    always @(posedge aclk) begin captured={captured[22:0],am};edges++;end
    always @(negedge sclk) if(rst && !dut.core.watchdog_fault &&
        dut.core.local_pending && !dut.core.capture_sync[2] && |dut.core.acquisition_mode)
        $fatal(1,"pending work cannot retain manual telemetry outside measurement capture");
    task check(input bit ok,input string why);
        if(!ok) $fatal(1,"FAIL: %s",why);passes++;
    endtask
    reg [7:0] rx;
    task byte_xfer(input [7:0] data);
        for(integer i=7;i>=0;i--) begin sclk=0;mosi=data[i];#10;sclk=1;#1;rx[i]=miso;#9;end
        sclk=0;
    endtask
    task cmd(input [7:0] op,input [7:0] data);
        #20;ss=0;#10;byte_xfer(op);byte_xfer(data);byte_xfer(0);#10;ss=1;#20;
    endtask
    task adc(input [7:0] selector,input [7:0] data);
        #20;ss=0;#10;byte_xfer('h30);byte_xfer(selector);byte_xfer(data);#10;ss=1;#2000;
    endtask
    initial begin
        rst=1;#1;rst=0;#10;ss=1;#100;
        check(led===1'b0,"LED dark during reset");
        rst=1;#1000;
        check(led===1'b0,"LED dark at startup, before any command");
        #20;ss=0;byte_xfer('h0a);byte_xfer(0);byte_xfer('h95);byte_xfer('hac);byte_xfer('h31);ss=1;
        cmd(2,1);
        check(dut.core.local_pending && !dut.core.telem_active,"stream start held while ASIC configuration pending");
        #39000;
        check(edges==24 && captured==24'h95ac31 && cs0 && cs1,"local ASIC payload reaches board pins");
        cmd('h0b,0);check(rx==2 && !dut.core.telem_active,"configuration completion does not restart acquisition");
        cmd(2,1);check(dut.core.telem_active,"explicit start after configuration completes");
        cmd(2,0);check(!dut.core.telem_active,"stream stop still works");
        // Pin test: static levels on 20 ASIC pins, one pin inverted at a time. RO_RSTn keeps its control.
        check(sd===16'bz,"readout data pins are inputs outside the pin test");
        cmd('h0f,'h80);check(rx=='h80 && asic_pins===20'h0 && !ro_rstn,"pin test drives every ASIC pin low");
        for(integer i=0;i<20;i++) begin
            cmd('h0f,8'ha0|8'(i));
            check(rx==(8'ha0|8'(i)) && asic_pins===(20'h1<<i) && !ro_rstn,$sformatf("one high pin among lows: pin=%0d pins=%h",i,asic_pins));
        end
        cmd('h0f,'hc0);check(rx=='hc0 && asic_pins===20'hfffff && !ro_rstn,"pin test drives every ASIC pin high and leaves reset asserted");
        for(integer i=0;i<20;i++) begin
            cmd('h0f,8'he0|8'(i));
            check(rx==(8'he0|8'(i)) && asic_pins===~(20'h1<<i) && !ro_rstn,$sformatf("one low pin among highs: pin=%0d pins=%h",i,asic_pins));
        end
        #20;ss=0;byte_xfer('h0a);byte_xfer(0);byte_xfer('h12);byte_xfer('h34);byte_xfer('h56);ss=1;
        cmd('h0b,0);check(rx[2] && !rx[0],"ASIC write rejected while the pin test owns the pins");
        force dut.core.watchdog_fault=1;#1;
        check(sd===16'bz && cs0 && cs1 && !ro_rstn && !aclk && !am,"watchdog fault releases the pin test");
        cmd('h0f,'h80);check(rx==0 && sd===16'bz,"pin test refused while faulted");
        release dut.core.watchdog_fault;#1;
        cmd(9,'ha5);#1000;cmd('h0f,'hc0);check(asic_pins===20'hfffff,"pin test restarts after the fault is cleared");
        cmd(2,1);check(sd===16'bz && !ro_rstn && dut.core.telem_active,"stream start ends the pin test");
        cmd('h0f,'h80);check(rx==0 && sd===16'bz,"pin test refused while streaming");
        cmd(2,0);cmd('h0f,'hc0);cmd(9,'ha5);#1000;
        check(sd===16'bz && cs0 && cs1 && !ro_rstn,"explicit clear ends the pin test");
        cmd('h0f,'hc0);cmd('h0f,0);
        check(rx==0 && sd===16'bz && cs0 && cs1 && !ro_rstn,"pin test off returns the pins to normal ownership");
        // Removed relay opcodes must never select or clock the ASIC.
        cmd(3,0);
        #10;sclk=1;#10;sclk=0;#10; // relay arm priming edge with SS high
        edges=0;captured=0;ss=0;#10;
        byte_xfer('h0a);byte_xfer('h76);byte_xfer('h53);
        check(cs0 && cs1,"old relay command cannot select ASIC");
        ss=1;#20;sclk=1;#10;sclk=0;
        check(edges==0,"raw relay payload cannot clock ASIC");
        #40000;check(edges==0,"truncated local-looking payload has no effect");
        // TEST_SIG runs independently of the acquisition self-test selector.
        cmd(1,8'h04); #1000;
        check(!dut.core.test_en && dut.core.local_test_enable,"test output enabled without BIST acquisition");
        begin
            bit saw_low,saw_high;
            saw_low=0;saw_high=0;
            repeat(40000) begin @(posedge clk);#1;
                saw_low|=!test_sig;saw_high|=test_sig;
            end
            check(saw_low && saw_high,"TEST_SIG switches both ways at the pad");
        end
        cmd(1,0);#1000;check(!test_sig,"disabled TEST_SIG stays low");
        cmd(8'h08,0);check(rx==0,"healthy watchdog status");
        cmd(8'h09,8'ha5);#1000;
        check(dut.core.ctrl_reg==0 && !dut.core.test_en && !dut.core.telem_active,"explicit clear resets controls and epoch without starting");
        // The GSR primitive is modeled: assert the request pulse, not a silicon reset claim.
        ss=0;byte_xfer(5);byte_xfer(0);
        check(dut.core.soft_reset,"reset opcode drives GSR request");
        byte_xfer(0);ss=1;check(!dut.core.soft_reset,"GSR request is a pulse");
        // Exercise the complete decoder/mailbox/pad wrapper, not just child units.
        for(integer bitn=0;bitn<8;bitn++) begin
            adc('h82,8'(1<<bitn));adc(2,0);cmd('h31,1);
            check(rx==8'(1<<bitn),$sformatf("current-sense register byte survives board wrapper: bit=%0d rx=%h status=%h result=%h",bitn,rx,dut.core.current_status,dut.core.current_result));
        end
        adc(8,0);cmd('h31,0);check(rx==2,"upper legal EFB offset completes");
        adc(9,0);cmd('h31,0);check(rx==2,"last legal EFB offset completes");
        drdy=0;cmd('h31,0);check(rx[4],"board DRDY asserted");
        drdy=1;cmd('h31,0);check(!rx[4],"board DRDY released");
        dut.core.current_sense.efb.ack_block=1;
        adc('h82,0);#20000;cmd('h31,0);
        check(rx[2:0]==6,"board current-sense timeout is explicit");
        dut.core.current_sense.efb.ack_block=0;
        adc('h80,'h80);adc('h84,'h80);adc('h81,'h90);#10000;
        adc(5,0);cmd('h31,1);check(rx[7] && rx[5],"physical open I2C pads report NACK");
        adc('h81,'h40);
        for(integer parity=2;parity<=3;parity++) begin
            bit saw_capture;
            saw_capture=0;
            cmd(1,'h11);
            ss=0;byte_xfer('h0c);byte_xfer(parity==2 ? 63:0);byte_xfer(8'(parity));
            byte_xfer(0);byte_xfer(parity==2 ? 1:5);ss=1;mosi=0;
            // Continuous host SPI supplies the capture-active synchronizer.
            repeat(12000) begin
                #500;sclk=1;#1;
                if(dut.core.capture_sync[2]) begin
                    saw_capture=1;
                    check(dut.core.telem_active && dut.core.local_pending && dut.core.acquisition_mode==parity,
                          "measurement capture owns streaming while pending");
                end
                #499;sclk=0;
            end
            cmd('h0b,0);check(rx==2 && saw_capture && !dut.core.telem_active,"measurement retires capture and completes in wrapper");
        end
        // Both directions of every control and manual telemetry mode.
        cmd(1,31);#1000;
        check(dut.core.ctrl_reg==31 && !dut.core.REC_TEST_AMP_SHDN && led,"all output control bits reach pads");
        cmd(1,0);#1000;check(dut.core.REC_TEST_AMP_SHDN && !led,"disabled amplifier asserts shutdown and the LED goes dark");
        cmd(2,2);check(dut.core.telem_mode==2 && dut.core.telem_active,"manual even impedance mode");
        cmd(2,3);check(dut.core.telem_mode==3 && dut.core.telem_active,"manual odd impedance mode");
        cmd(2,0);check(!dut.core.telem_active,"manual impedance stops");
        cmd(9,'ha5);#1000;cmd(9,'ha5);#1000;
        rst=0;#100;rst=1;#1000;
        check(!dut.core.capture_mode && !dut.core.clear_toggle,"reset clears held capture metadata");
        for(integer pattern=0;pattern<2;pattern++) begin
            asic_reply=pattern;
            #20;ss=0;byte_xfer('h0a);byte_xfer(0);byte_xfer('ha5);byte_xfer('h5a);byte_xfer(0);ss=1;
            #39000;cmd('h0b,0);check(rx==2,"board echo transaction completes");
            for(integer index=1;index<=3;index++) begin
                cmd('h0b,index);check(rx==(pattern ? 255:0),"board echo carries both input levels");
            end
        end
        for(integer phase=2;phase<=4;phase+=2) begin
            bit reached;
            reached=0;cmd(1,'h11);cmd(6,1);cmd(2,1);ss=1;mosi=1;
            begin: reset_wire_phase
                repeat(100000) begin
                    #10;sclk=1;#1;
                    if(dut.core.u_stream_tx.state==phase) begin
                        reached=1;#4;rst=0;#100;sclk=0;
                        check(dut.core.u_stream_tx.state==0 &&
                              !dut.core.MCLK_EN && dut.core.REC_TEST_AMP_SHDN,
                              "external reset abandons START/PARITY and parks safe outputs");
                        disable reset_wire_phase;
                    end
                    #9;sclk=0;
                end
            end
            check(reached,"requested physical stream phase reached before reset");
            rst=1;#1000;
        end
        $display("RESULTS: %0d passed, 0 failed",passes);$display("STATUS: PASS");$finish;
    end
    initial begin #50000000;$fatal(1,"timeout");end
endmodule
