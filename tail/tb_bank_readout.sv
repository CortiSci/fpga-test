`timescale 1ns/1ps
// Exercise the physical SPI interface across every bank, in both RTL and the
// LSE-generated tail netlist. No hierarchical forcing of storage or controls.
module tb_bank_readout;
    reg osc=0, rst=0, sclk=0, ss=1, mosi=0;
    wire enabled, miso;
    wire board_clk=osc && enabled;
    integer passes=0, polls, half_period=100;
    reg asic_clk=0;
    reg [9:0] asic_index=0;
    reg [15:0] pattern=16'haced;
    wire [15:0] asic_data={16{pattern[15-asic_index[3:0]]}};
    reg [15:0] received;
    reg [15:0] first_word;
    always #24.414 osc=~osc;
    always #195.312 asic_clk=~asic_clk;
    always @(negedge asic_clk) asic_index<=asic_index+1'b1;
    tail dut (
        .RO1_SD(asic_data), .RO1_FRAME(asic_index==0), .RO1_CLK(asic_clk),
        .SPI_RO_MISO(1'b0), .FPGA_SPI_MOSI(mosi), .FPGA_SPI_MISO(miso),
        .FPGA_SPI_SCLK(sclk), .FPGA_SPI_SS(ss), .MCLK_EN(enabled),
        .MCLK_20_48M(board_clk), .DEVRST_N(rst), .DRDY_CurrentSense_ADC(1'b1));
    task tick;
        sclk=0; #(half_period); sclk=1; #(half_period);
    endtask
    task command(input [7:0] op, input [7:0] value);
        half_period=100; sclk=0; ss=0; #100;
        for(integer b=7;b>=0;b--) begin mosi=op[b]; tick(); end
        for(integer b=7;b>=0;b--) begin mosi=value[b]; tick(); end
        sclk=0; ss=1; mosi=0; #1000; half_period=10;
    endtask
    task read_word;
        mosi=1; polls=0;
        while(miso!==1'b1 && polls<100000) begin tick(); polls++; end
        if(polls==100000) $fatal(1,"FAIL: no word on MISO");
        received=0;
        for(integer b=0;b<16;b++) begin tick(); received={received[14:0],miso}; end
        tick();
        if(miso!==^received) $fatal(1,"FAIL: parity");
        passes++; tick();
    endtask
    initial begin
        rst=1; #1; rst=0; #100; rst=1; #100;
        command(1,8'h11); command(6,1); command(2,1);
        for(integer sweep=0;sweep<6;sweep++) begin
            read_word();
            if(received[15:1]!==15'h2d6b) $fatal(1,"FAIL: header %h",received);
            for(integer i=0;i<1024;i++) begin
                read_word();
                if(i==0) first_word=received;
                if(received[9:0]!==i || received!==(first_word+i))
                    $fatal(1,"FAIL: sweep=%0d word=%0d got=%h first=%h",sweep,i,received,first_word);
                passes++;
            end
            command(8'h0d,8'ha5);
        end
        // Real-ASIC modes traverse the same bank ring. Feed the bit planes of
        // the two advertised sentinel values, not an emulator-only shortcut.
        for(integer mode=0;mode<2;mode++) begin
            command(2,0); command(6,0);
            pattern=mode==0 ? 16'haced : 16'h8000;
            command(2,1);
            for(integer sweep=0;sweep<6;sweep++) begin
                read_word();
                if(received[15:1]!==15'h2d6b) $fatal(1,"FAIL: ASIC header");
                for(integer i=0;i<1024;i++) begin
                    read_word();
                    if(received!=={16{pattern[15-(i%16)]}})
                        $fatal(1,"FAIL: pattern=%h sweep=%0d word=%0d got=%h",pattern,sweep,i,received);
                    passes++;
                end
                command(8'h0d,8'ha5);
            end
        end
        $display("RESULTS: %0d passed, 0 failed",passes);
        $display("STATUS: PASS"); $finish;
    end
    initial begin #40000000; $fatal(1,"FAIL: timeout"); end
endmodule
