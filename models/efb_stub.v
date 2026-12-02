// Simulation stub for Lattice MachXO2 EFB (Enhanced Function Block).
// Port names match Diamond 3.14 machxo2.v EFB exactly — all Wishbone
// address/data buses are individual scalar pins, and SPI ports use
// Diamond 3.14 names (SPISCKI / SPISCSN).
//
// Compile this file BEFORE the RTL that instantiates EFB so ModelSim/
// QuestaSim resolves the EFB module here. Do NOT include in synthesis fileset.
//
// I2C1: register accesses and isolated byte commands are modeled. Continuous
// receiver stretching and analog ADC behavior require hardware validation. I2C operations
// execute as tasks with #-delays; SCL/SDA are driven via I2C1SCLOEN/I2C1SDAOEN
// (open-drain: 1 = Hi-Z/HIGH via pull-up, 0 = drive LOW).
`timescale 1ns/1ps

// The stub exposes the complete vendor primitive interface but implements only
// the exercised UFM/Wishbone behavior. Production synthesis uses Diamond EFB.
/* verilator lint_off DECLFILENAME */
/* verilator lint_off BLKSEQ */
/* verilator lint_off UNUSEDPARAM */
/* verilator lint_off UNUSEDSIGNAL */
/* verilator lint_off CASEINCOMPLETE */
module EFB #(
    parameter EFB_TC_PORTMODE = "NO_WB",
    parameter UFM_INIT_PAGES = 0,
    parameter UFM_INIT_START_PAGE = 0,
    parameter UFM_INIT_ALL_ZEROS = "ENABLED",
    parameter I2C2_ADDRESSING = "7BIT",
    parameter I2C1_SLAVE_ADDR = "0b1000001",
    parameter I2C2_SLAVE_ADDR = "0b1000010",
    parameter I2C2_BUS_PERF = "100kHz",
    parameter I2C2_CLK_DIVIDER = 1,
    parameter I2C2_GEN_CALL = "DISABLED",
    parameter I2C2_WAKEUP = "DISABLED",
    parameter SPI_MODE = "SLAVE",
    parameter SPI_CLK_DIVIDER = 1,
    parameter SPI_LSB_FIRST = "DISABLED",
    parameter SPI_CLK_INV = "DISABLED",
    parameter SPI_PHASE_ADJ = "DISABLED",
    parameter SPI_SLAVE_HANDSHAKE = "DISABLED",
    parameter SPI_INTR_TXRDY = "DISABLED",
    parameter SPI_INTR_RXRDY = "DISABLED",
    parameter SPI_INTR_TXOVR = "DISABLED",
    parameter SPI_INTR_RXOVR = "DISABLED",
    parameter SPI_WAKEUP = "DISABLED",
    parameter TC_MODE = "CTCM",
    parameter TC_SCLK_SEL = "PCLOCK",
    parameter TC_CCLK_SEL = 1,
    parameter TC_TOP_SET = 65535,
    parameter TC_OCR_SET = 32767,
    parameter TC_OC_MODE = "TOGGLE",
    parameter TC_RESETN = "ENABLED",
    parameter TC_TOP_SEL = "ON",
    parameter TC_OV_INT = "OFF",
    parameter TC_OCR_INT = "OFF",
    parameter TC_ICR_INT = "OFF",
    parameter TC_OVERFLOW = "ENABLED",
    parameter EFB_UFM               = "DISABLED",
    parameter EFB_SPI               = "DISABLED",
    parameter EFB_I2C1              = "DISABLED",
    parameter EFB_I2C2              = "DISABLED",
    parameter EFB_TC                = "DISABLED",
    parameter EFB_WB_CLK_FREQ       = "48.0",
    parameter DEV_DENSITY           = "1200L",
    parameter I2C1_ADDRESSING       = "7BIT",
    parameter I2C1_BUS_PERF         = "100kHz",
    parameter I2C1_CLK_DIVIDER      = 1,
    parameter I2C1_GEN_CALL         = "DISABLED",
    parameter I2C1_WAKEUP           = "DISABLED",
    parameter UFM_INIT_FILE_FORMAT  = "NONE",
    parameter UFM_INIT_FILE_NAME    = "NONE",
    parameter TC_ICAPTURE           = "DISABLED",
    parameter GSR                   = "DISABLED",
    parameter SPI_ENABLE            = "DISABLED",
    parameter I2C1_ENABLE          = "DISABLED",
    parameter I2C2_ENABLE          = "DISABLED",
    parameter TC_ENABLE             = "DISABLED",
    parameter UFM_ENABLE            = "DISABLED",
    parameter WBCLK_EDGE            = "POSEDGE"
) (
    // Wishbone clock / reset
    input  wire        WBCLKI,
    input  wire        WBRSTI,
    // Wishbone control
    input  wire        WBCYCI,
    input  wire        WBSTBI,
    input  wire        WBWEI,
    // Address bus — individual scalar bits (Diamond 3.14 style)
    input  wire        WBADRI7, WBADRI6, WBADRI5, WBADRI4,
    input  wire        WBADRI3, WBADRI2, WBADRI1, WBADRI0,
    // Write data — individual scalar bits
    input  wire        WBDATI7, WBDATI6, WBDATI5, WBDATI4,
    input  wire        WBDATI3, WBDATI2, WBDATI1, WBDATI0,
    // Read data — individual scalar bits
    output wire        WBDATO7, WBDATO6, WBDATO5, WBDATO4,
    output wire        WBDATO3, WBDATO2, WBDATO1, WBDATO0,
    output reg         WBACKO,

    // PLL0 interface — individual scalar data bits
    input  wire        PLL0DATI7, PLL0DATI6, PLL0DATI5, PLL0DATI4,
    input  wire        PLL0DATI3, PLL0DATI2, PLL0DATI1, PLL0DATI0,
    input  wire        PLL0ACKI,
    output wire [7:0]  PLL0DATO,
    output wire        PLL0STBO,

    // PLL1 interface — individual scalar data bits
    input  wire        PLL1DATI7, PLL1DATI6, PLL1DATI5, PLL1DATI4,
    input  wire        PLL1DATI3, PLL1DATI2, PLL1DATI1, PLL1DATI0,
    input  wire        PLL1ACKI,
    output wire [7:0]  PLL1DATO,
    output wire        PLL1STBO,

    // PLL control outputs (EFB → external PLL)
    output wire        PLLCLKO,
    output wire        PLLRSTO,
    output wire        PLLWEO,
    output wire        PLLADRO4, PLLADRO3, PLLADRO2, PLLADRO1, PLLADRO0,
    output wire        PLLDATO7, PLLDATO6, PLLDATO5, PLLDATO4,
    output wire        PLLDATO3, PLLDATO2, PLLDATO1, PLLDATO0,

    // I2C1
    input  wire        I2C1SCLI,
    input  wire        I2C1SDAI,
    output wire        I2C1SCLO,
    output wire        I2C1SDAO,
    output wire        I2C1SCLOEN,
    output wire        I2C1SDAOEN,
    output wire        I2C1IRQ,

    // I2C2
    input  wire        I2C2SCLI,
    input  wire        I2C2SDAI,
    output wire        I2C2SCLO,
    output wire        I2C2SDAO,
    output wire        I2C2SCLOEN,
    output wire        I2C2SDAOEN,
    output wire        I2C2IRQ,

    // SPI — Diamond 3.14 port names
    input  wire        SPISCKI,
    input  wire        SPIMISOI,
    input  wire        SPIMOSII,
    input  wire        SPISCSN,
    output wire        SPIMISOO,
    output wire        SPIIRQ,
    output wire        SPICSNO,
    output wire        SPIMOSIO,
    output wire        SPICSO,
    output wire        SPICLKO,

    // Timer/counter
    input  wire        TCCLKI,
    input  wire        TCRSTN,
    input  wire        TCIC,
    output wire        TCINT,
    output wire        TCOC,
    output wire        TCOCOE,
    output wire        TCLIN,
    output wire        TCGSR,

    // UFM chip-select (active-low)
    input  wire        UFMSN,

    // Wishbone / configuration outputs
    output wire        WBINT,
    output wire        WBCUFMIRQ,
    output wire        CFGWAKE,
    output wire        CFGSTDBY
);

    // -------------------------------------------------------------------------
    // Reassemble bus signals from individual scalar inputs
    // -------------------------------------------------------------------------
    wire [7:0] wbadri_bus = {WBADRI7, WBADRI6, WBADRI5, WBADRI4,
                              WBADRI3, WBADRI2, WBADRI1, WBADRI0};
    wire [7:0] wbdati_bus = {WBDATI7, WBDATI6, WBDATI5, WBDATI4,
                              WBDATI3, WBDATI2, WBDATI1, WBDATI0};

    // Internal read-data register — fanned out to individual output wires
    reg [7:0] wbdato_r;
    assign {WBDATO7, WBDATO6, WBDATO5, WBDATO4,
            WBDATO3, WBDATO2, WBDATO1, WBDATO0} = wbdato_r;

    // -------------------------------------------------------------------------
    // Flash interface per FPGA-TN-02163, tables 16.1-16.5 and 19.3.
    // Test knobs are deliberately independent of the DUT sequencer.
    `ifndef EFB_TRACEID
    `define EFB_TRACEID 64'hDEAD_BEEF_CAFE_F00D
    `endif

    localparam [63:0] TRACE_ID = `EFB_TRACEID;

    reg [7:0] opcode;
    reg ack_block = 0;
    reg tx_block = 0;
    reg rx_block = 0;
    reg arbitration_lost = 0;
    integer flash_busy_reads = 0;
    reg [2:0] object_fail = 0; // serial, digest, signature receive failures
    integer page_address = 0;
    integer ready_reads = 0, serial_reads = 0, digest_reads = 0, signature_reads = 0;
    wire object_rx_fail=(opcode==8'h19 && object_fail[0]) ||
        (opcode==8'hca && (page_address==4 ? object_fail[1] : object_fail[2]));
    wire receive_blocked=rx_block || object_rx_fail;
    reg [7:0] ufm [0:95];
    integer init_byte;
    initial for (init_byte=0; init_byte<96; init_byte=init_byte+1)
        ufm[init_byte] = 8'hff; // unprovisioned device, never a valid signature
    reg selected, enabled;
    integer tx_count, rx_count;
    reg [23:0] operands;
    integer protocol_errors = 0;
    integer flush_count = 0;
    integer disabled_count = 0;
    integer bypass_count = 0;

    // -------------------------------------------------------------------------
    // I2C master registers (spi_clk / WBCLKI domain)
    // -------------------------------------------------------------------------
    // Primary I2C Wishbone addresses, Lattice TN-02163 table 11.1.
    // TIP is bit 7, and means byte COMPLETE. It is not OpenCores TIP bit 1.
    localparam WB_I2C_CR   = 8'h41;   // command (not enable/control)
    localparam WB_I2C_TXDR = 8'h44;
    localparam WB_I2C_SR   = 8'h45;
    localparam WB_I2C_RXDR = 8'h47;
    reg [7:0] i2c_control, i2c_br0, i2c_br1;
    reg i2c_nack=0, i2c_busy=0;

    reg [7:0] i2c_txdr;    // byte to transmit (loaded from WB TXDR write)
    reg [7:0] i2c_rxdr;    // byte received    (returned on WB RXDR read)
    reg       i2c_tip;     // TIP: 1 = I2C transaction in progress

    // I2C bus open-drain drivers (1 = Hi-Z/HIGH via pull-up, 0 = drive LOW)
    // I2C1SCLOEN: 0 → BB T=0 → pad LOW; 1 → BB T=1 → pad Hi-Z=HIGH (tri1 pull-up)
    reg i2c_scl_oe;
    reg i2c_sda_oe;
    assign I2C1SCLOEN = i2c_scl_oe;
    assign I2C1SDAOEN = i2c_sda_oe;

    // I2C half-period for simulation (100 ns → 5 MHz SCL).
    // Full READ sequence: 5 bytes × ~1.8-2.7 µs ≈ 12 µs << test's 50 µs window.
    localparam integer I2C_HALF = 100;

    // Named event + latch: WB write to CR triggers I2C execution
    event   i2c_cr_event;
    reg [7:0] i2c_cr_cmd;

    // -------------------------------------------------------------------------
    // Wishbone slave — registered ACK, one cycle after STB qualifies.
    // Handles TXDR writes, CR write (triggers I2C), SR/RXDR/TRACEID reads.
    // -------------------------------------------------------------------------
    always @(posedge WBCLKI or posedge WBRSTI) begin
        if (WBRSTI) begin
            wbdato_r <= 8'h00;
            WBACKO   <= 1'b0;
            i2c_txdr <= 8'h00;
            i2c_control<=0; i2c_br0<=I2C1_CLK_DIVIDER[7:0]; i2c_br1<=0;
            selected <= 0; enabled <= 0; opcode <= 0;
            tx_count <= 0; rx_count <= 0; operands <= 0; page_address<=0;
        end else begin
            WBACKO <= WBCYCI & WBSTBI & ~WBACKO & ~ack_block;
            if (WBCYCI & WBSTBI & ~WBACKO & ~ack_block) begin
                if (WBWEI) begin
                    // Write transaction
                    case (wbadri_bus)
                        8'h70: begin
                            if(wbdati_bus[6]) flush_count=flush_count+1;
                            if (wbdati_bus & 8'h3f) protocol_errors = protocol_errors+1;
                            selected <= wbdati_bus[7];
                            if (wbdati_bus[7]) begin
                                tx_count <= 0; rx_count <= 0; operands <= 0;
                            end else if (selected) begin
                                case(opcode)
                                    8'h19: if(tx_count!=4 || (rx_count!=8 && !receive_blocked) || operands!=0) protocol_errors=protocol_errors+1;
                                    8'h74: begin
                                        if(tx_count!=4 || operands!=24'h080000) protocol_errors=protocol_errors+1;
                                        enabled<=1;
                                    end
                                    8'h47: if(!enabled || tx_count!=4 || operands!=0) protocol_errors=protocol_errors+1;
                                    8'hb4: begin
                                        if(!enabled || tx_count!=8 || (operands!=0 && operands!=4)) protocol_errors=protocol_errors+1;
                                        page_address<=operands[13:0];
                                    end
                                    8'hf0: if(tx_count!=4 || rx_count!=1 || operands!=0) protocol_errors=protocol_errors+1;
                                    8'hca: if(!enabled || tx_count!=4 ||
                                        (operands!=24'h100003 && operands!=24'h100005) ||
                                        (rx_count!=16*operands[13:0] && !receive_blocked)) protocol_errors=protocol_errors+1;
                                    8'h26: begin enabled<=0; disabled_count=disabled_count+1; end
                                    8'hff: bypass_count=bypass_count+1;
                                    default: protocol_errors=protocol_errors+1;
                                endcase
                            end
                        end
                        8'h71: begin
                            if (!selected || tx_block) protocol_errors=protocol_errors+1;
                            if(tx_count==0) begin
                                opcode<=wbdati_bus;
                                if(wbdati_bus==8'h19) serial_reads=serial_reads+1;
                                if(wbdati_bus==8'hca) begin
                                    if(page_address==4) digest_reads=digest_reads+1;
                                    else signature_reads=signature_reads+1;
                                end
                            end
                            else begin operands<={operands[15:0],wbdati_bus};end
                            tx_count<=tx_count+1;
                        end
                        8'h40: i2c_control <= wbdati_bus;
                        8'h42: i2c_br0 <= wbdati_bus;
                        8'h43: i2c_br1 <= wbdati_bus & 3;
                        WB_I2C_TXDR: i2c_txdr <= wbdati_bus;
                        WB_I2C_CR: begin
                            // Latch CR value immediately (blocking) then fire event
                            i2c_cr_cmd = wbdati_bus;
                            -> i2c_cr_event;
                        end
                    endcase
                end else begin
                    // Read transaction
                    case (wbadri_bus)
                        8'h40: wbdato_r <= i2c_control;
                        8'h42: wbdato_r <= i2c_br0;
                        8'h43: wbdato_r <= i2c_br1;
                        WB_I2C_SR: wbdato_r <= {!i2c_tip,i2c_busy,i2c_nack,2'b0,!i2c_tip,2'b0};
                        WB_I2C_RXDR: wbdato_r <= i2c_rxdr;
                        8'h72: wbdato_r <= {selected & ~arbitration_lost,1'b0,~tx_block,tx_block,receive_blocked,3'b0};
                        8'h73: begin
                            if(!selected || receive_blocked) protocol_errors=protocol_errors+1;
                            if(opcode==8'hf0 && tx_count==4 && rx_count==0) begin
                                wbdato_r<=flash_busy_reads>0 ? 8'h80 : 0;
                                ready_reads=ready_reads+1;
                                if(flash_busy_reads>0) flash_busy_reads=flash_busy_reads-1;
                            end
                            else if(opcode==8'h19 && tx_count==4 && rx_count<8)
                                wbdato_r<=TRACE_ID[63-rx_count*8 -: 8];
                            else if(opcode==8'hca && tx_count==4 && enabled && rx_count<16*operands[13:0])
                                wbdato_r <= rx_count<16 ? 8'ha5 : ufm[page_address*16+rx_count-16];
                            else begin wbdato_r<=0; protocol_errors=protocol_errors+1; end
                            rx_count<=rx_count+1;
                        end
                        8'h70: wbdato_r <= {selected,7'b0};
                        default: wbdato_r <= 8'h00;
                    endcase
                end
            end
        end
    end

    // -------------------------------------------------------------------------
    // I2C master tasks
    // -------------------------------------------------------------------------

    // START condition: SCL=1, SDA falls 1→0.
    // Precondition: any SCL/SDA state.  After: SCL=0, SDA=0.
    task automatic i2c_start;
        begin
            i2c_sda_oe = 1'b1; i2c_scl_oe = 1'b1; #(I2C_HALF); // ensure idle
            i2c_sda_oe = 1'b0;                      #(I2C_HALF); // SDA falls → START
            i2c_scl_oe = 1'b0;                      #(I2C_HALF); // SCL falls
        end
    endtask

    // Write one byte MSB-first; return got_ack=1 if slave ACKed.
    // Precondition: SCL=0.  After: SCL=0, SDA=1 (released).
    task automatic i2c_write_byte;
        input [7:0] data;
        output      got_ack;
        integer j;
        begin
            for (j = 7; j >= 0; j = j - 1) begin
                // Data bit: set SDA while SCL=0
                // sda_oe=data[j]: 1 → release (tri1=HIGH), 0 → drive LOW
                i2c_sda_oe = data[j]; #(I2C_HALF);
                i2c_scl_oe = 1'b1;    #(I2C_HALF);  // SCL high — slave samples
                i2c_scl_oe = 1'b0;    #(I2C_HALF);  // SCL low  — slave advances
            end
            // ACK slot: release SDA, raise SCL, sample, lower SCL
            i2c_sda_oe = 1'b1;        #(I2C_HALF);
            i2c_scl_oe = 1'b1;        #(I2C_HALF);
            got_ack    = ~I2C1SDAI;                  // 1 = slave pulled SDA low
            i2c_scl_oe = 1'b0;        #(I2C_HALF);
        end
    endtask

    // Read one byte MSB-first from slave.
    // send_nack=1 → master sends NACK (last byte); send_nack=0 → ACK.
    // Precondition: SCL=0, slave already driving first bit.
    // After: SCL=0, SDA=1 (released).
    task automatic i2c_read_byte;
        input      send_nack;
        output reg [7:0] rxd;
        integer j;
        begin
            i2c_sda_oe = 1'b1;  // release SDA for slave to drive
            for (j = 7; j >= 0; j = j - 1) begin
                i2c_scl_oe = 1'b1; #(I2C_HALF); // SCL high — SDA stable from slave
                rxd[j]     = I2C1SDAI;            // sample
                i2c_scl_oe = 1'b0; #(I2C_HALF);  // SCL low  — slave sets next bit
            end
            // ACK/NACK: 0=drive low=ACK, 1=release=NACK
            i2c_sda_oe = send_nack ? 1'b1 : 1'b0;
            #1; // let sda_prev (#1 lag) settle before SCL rises to avoid false START
            i2c_scl_oe = 1'b1; #(I2C_HALF);
            i2c_scl_oe = 1'b0; #(I2C_HALF);
            i2c_sda_oe = 1'b1;   // release after ACK/NACK
        end
    endtask

    // STOP condition: SCL=1, SDA rises 0→1.
    // Precondition: SCL=0.  After: SCL=1, SDA=1 (bus idle).
    task automatic i2c_stop;
        begin
            i2c_sda_oe = 1'b0; #(I2C_HALF);  // ensure SDA low
            i2c_scl_oe = 1'b1; #(I2C_HALF);  // raise SCL
            i2c_sda_oe = 1'b1; #(I2C_HALF);  // SDA rises → STOP
        end
    endtask

    // Execute one EFB I2C1 CR register command.
    // CR bits: STA[7] STO[6] RD[5] WR[4] ACK[3] (ACK=1→NACK after read)
    task automatic i2c_do_cr;
        input [7:0] cr;
        reg got_ack;
        reg [7:0] rx;
        begin
            i2c_tip = 1'b1;
            if (cr[7]) begin i2c_start(); i2c_busy=1; end
            if (cr[4]) begin i2c_write_byte(i2c_txdr, got_ack); i2c_nack=!got_ack; end
            if (cr[5]) begin
                i2c_read_byte(cr[3], rx);
                i2c_rxdr = rx;
            end
            if (cr[6]) begin i2c_stop(); i2c_busy=0; end
            i2c_tip = 1'b0;
        end
    endtask

    // -------------------------------------------------------------------------
    // I2C master process — waits on i2c_cr_event then executes CR command
    // -------------------------------------------------------------------------
    initial begin
        i2c_tip    = 1'b0;
        i2c_rxdr   = 8'h00;
        i2c_scl_oe = 1'b1;   // bus idle: SCL=H
        i2c_sda_oe = 1'b1;   // bus idle: SDA=H
        forever @(i2c_cr_event) begin
            i2c_do_cr(i2c_cr_cmd);
        end
    end

    // -------------------------------------------------------------------------
    // Tie-off all unused outputs
    // -------------------------------------------------------------------------
    assign PLL0DATO   = 8'h00;
    assign PLL0STBO   = 1'b0;
    assign PLL1DATO   = 8'h00;
    assign PLL1STBO   = 1'b0;
    assign PLLCLKO    = 1'b0;
    assign PLLRSTO    = 1'b0;
    assign PLLWEO     = 1'b0;
    assign {PLLADRO4, PLLADRO3, PLLADRO2, PLLADRO1, PLLADRO0} = 5'b0;
    assign {PLLDATO7, PLLDATO6, PLLDATO5, PLLDATO4,
            PLLDATO3, PLLDATO2, PLLDATO1, PLLDATO0} = 8'h00;
    assign I2C1SCLO   = 1'b1;
    assign I2C1SDAO   = 1'b1;
    assign I2C1IRQ    = 1'b0;
    assign I2C2SCLO   = 1'b1;
    assign I2C2SDAO   = 1'b1;
    assign I2C2SCLOEN = 1'b0;
    assign I2C2SDAOEN = 1'b0;
    assign I2C2IRQ    = 1'b0;
    assign SPIMISOO   = 1'b1;
    assign SPIIRQ     = 1'b0;
    assign SPICSNO    = 1'b1;
    assign SPIMOSIO   = 1'b0;
    assign SPICSO     = 1'b0;
    assign SPICLKO    = 1'b0;
    assign TCINT      = 1'b0;
    assign TCOC       = 1'b0;
    assign TCOCOE     = 1'b0;
    assign TCLIN      = 1'b0;
    assign TCGSR      = 1'b0;
    assign WBINT      = 1'b0;
    assign WBCUFMIRQ  = 1'b0;
    assign CFGWAKE    = 1'b0;
    assign CFGSTDBY   = 1'b0;

endmodule
/* verilator lint_on CASEINCOMPLETE */
/* verilator lint_on UNUSEDSIGNAL */
/* verilator lint_on UNUSEDPARAM */
/* verilator lint_on BLKSEQ */
/* verilator lint_on DECLFILENAME */
