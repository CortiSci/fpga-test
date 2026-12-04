`timescale 1ns/1ps
// Reproduce a responsive tail whose ASIC configuration never completes.
// Missing MCLK is injected at the board pin, not into DUT registers. This
// tests a candidate explanation for the observed pending status, not its
// physical cause. +require_completion makes the reproduced timeout a FAIL.
module tb_impedance_startup;
    reg osc=0, rst=0, sclk=0, ss=1, mosi=0, clock_present=1;
    always #24.4140625 osc=~osc;
    wire enabled, miso, aclk, am, cs0, cs1, ro, shdn;
    wire board_clk=osc && enabled && clock_present;
    integer passes=0, edges=0;
    reg [23:0] captured=0;
    reg [7:0] rx;
    time began;
    tail_core dut (
        .RO1_SD(16'b0), .RO1_FRAME(1'b0), .RO1_CLK(board_clk), .RO_RSTn(ro),
        .SPI_RO_MOSI(am), .SPI_RO_MISO(1'b1), .SPI_RO_SCLK(aclk),
        .SPI_RO_SS0_B(cs0), .SPI_RO_SS1_B(cs1),
        .FPGA_SPI_MOSI(mosi), .FPGA_SPI_MISO(miso), .FPGA_SPI_SCLK(sclk), .FPGA_SPI_SS(ss),
        .MCLK_EN(enabled), .TEST_SIG(), .REC_TEST_AMP_SHDN(shdn),
        .MCLK_20_48M(board_clk), .DEVRST_N(rst),
        .SDA_CurrentSense_ADC(), .SCL_CurrentSense_ADC(), .DRDY_CurrentSense_ADC(1'b1), .LEDn_0());
    always @(posedge aclk) begin captured={captured[22:0],am}; edges++; end
    task check(input bit ok, input string why);
        if (!ok) $fatal(1,"FAIL: %s",why);
        passes++;
    endtask
    // Approximately 800 kHz configuration SPI, independent of ASIC MCLK.
    task byte_xfer(input [7:0] data);
        for (integer i=7;i>=0;i--) begin
            sclk=0; mosi=data[i]; #625; sclk=1; #1; rx[i]=miso; #624;
        end
        sclk=0;
    endtask
    task end_command;
        ss=1; mosi=0;
        repeat (4) begin #625; sclk=1; #625; sclk=0; end
        #1000;
    endtask
    task read(input [7:0] op, input [7:0] index);
        ss=0; #625; byte_xfer(op); byte_xfer(index); byte_xfer(0); end_command();
    endtask
    task submit_global;
        ss=0; #625;
        byte_xfer(8'h0a); byte_xfer(0);
        byte_xfer(8'h50); byte_xfer(8'h4e); byte_xfer(8'h10);
        end_command();
    endtask
    task completed;
        #100000; read(8'h0b,0);
        check(rx===2,"ASIC configuration completes when the board clock runs");
        check(edges==24 && captured==24'h504e10 && cs0 && cs1,
              "exact impedance global word reaches ASIC pins once");
        read(8'h0b,1); check(rx===8'hff,"ASIC readback comes from MISO");
    endtask
    initial begin
        rst=1; #1; rst=0; #100; rst=1;
        read(1,8'h11);
        check(enabled && ro,"normal startup releases clock and ASIC reset");
        submit_global(); completed();

        @(negedge osc); clock_present=0; edges=0; captured=0;
        submit_global(); began=$time;
        // Match the host's 250 ms deadline. Polling preserves the independent
        // supervisor: USB/SPI liveness alone does not prove ASIC-clock liveness.
        while ($time-began < 250_000_000) begin
            #5_000_000; read(8'h0b,0);
            check(rx===1,"ASIC status remains pending throughout the host deadline");
            read(8'haa,0); check(rx===8'h55,"tail still answers PING during ASIC timeout");
        end
        read(8'h08,0); check(rx===0,"pending timeout is not a local watchdog fault");
        check(edges==0 && cs0 && cs1,"no ASIC clocks or selected chip while MCLK is absent");
        $display("REPRODUCED: ASIC completion timeout after 250 ms; status=01, PING=55, fault=00");
        if ($test$plusargs("require_completion"))
            $fatal(1,"FAIL: impedance startup did not complete before the host deadline");

        @(negedge osc); clock_present=1;
        completed();
        // Contrast the independent watchdog: its timeout is explicit status 08,
        // not endless status 01. Use the production deadline, without defparam.
        #825_000_000;
        read(8'h08,0); check(rx===1,"unserviced watchdog is observable separately");
        read(8'h0b,0); check(rx[3] && !rx[0],"watchdog abort is not reported as pending");
        check(!enabled && !ro && shdn,"watchdog removes clock and holds safe outputs");
        read(9,8'ha5); read(1,8'h11);
        edges=0; captured=0; submit_global(); completed();
        // Verify that the timed measurement engine is usable after recovery.
        ss=0; #625; byte_xfer(8'h0c); byte_xfer(0); byte_xfer(2);
        byte_xfer(0); byte_xfer(1); end_command();
        #6_000_000; read(8'h0b,0);
        check(rx===2,"one-millisecond impedance sequence completes after explicit recovery");
        $display("RESULTS: %0d passed, 0 failed",passes);
        $display("STATUS: PASS"); $finish;
    end
    initial begin #1_300_000_000; $fatal(1,"bench deadline"); end
endmodule
