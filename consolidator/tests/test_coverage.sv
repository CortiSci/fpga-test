// Directed board-boundary regressions. No DUT state is forced to hit an FSM bin.
// Counter boundary tests deposit a starting value, then check real clock edges.
`ifdef RUN_COVERAGE
integer cv_checks=0, cv_faults=0, cv_parity_count=0;
reg [15:0] cv_fault_bits=0;
integer cv_go=0, cv_rejected=0, cv_rx_stalls=0, cv_spi_starts=0;
integer cv_fault_rx_boundaries=0, cv_cfg_read_run_overlap=0;
reg [3:0] cv_queue_clear_arrival=0,cv_queue_clear_pop=0;
always @(posedge dut_con.clk_48m) if(dut_con.rst_n) begin
    if(dut_con.cmd_dec.state==0 && dut_con.cmd_dec.word_idx==0 &&
       (|dut_con.cmd_dec.fault_pending_flags || |dut_con.cmd_dec.parity_pending) &&
       dut_con.cmd_dec.rx_valid && dut_con.cmd_dec.rx_ready) cv_fault_rx_boundaries++;
    if(dut_con.cfg_acq_busy_w) cv_cfg_read_run_overlap++;
    if(dut_con.cmd_dec.state==0 && !dut_con.cmd_dec.rx_ready)
        $fatal(1,"RX state must advertise ready");
    if(dut_con.ctrl_tx_valid && !dut_con.ctrl_early)
        $fatal(1,"valid control response must own the frame boundary");
end
integer cv_events[0:3],cv_bad_headers[0:3],cv_resyncs[0:3];
integer cv_gap_stops[0:3];
reg [5:0] cv_release_states[0:3];
wire [3:0] cv_tail_end;
wire [3:0] cv_link_wait;
wire [2:0] cv_link_state[0:3];
wire [3:0] cv_link_bit[0:3];
wire [3:0] cv_link_header;
wire [3:0] cv_admitted={dut_con.engine.phase_locked_3,dut_con.engine.phase_locked_2,
                      dut_con.engine.phase_locked_1,dut_con.engine.phase_locked_0};
genvar cv_g;
generate for(cv_g=0;cv_g<4;cv_g++) begin: coverage_observe
    assign cv_link_state[cv_g]=dut_con.ch_gen[cv_g].strm.state;
    assign cv_link_bit[cv_g]=dut_con.ch_gen[cv_g].strm.bit_count;
    assign cv_link_header[cv_g]=dut_con.ch_gen[cv_g].strm.header;
    assign cv_link_wait[cv_g]=cv_link_state[cv_g]==1;
    assign cv_tail_end[cv_g]=tail_ch[cv_g].dut_tail.pulled_capture.u_stream_tx.state==5;
    reg [2:0] previous_state;
    initial begin cv_events[cv_g]=0;cv_bad_headers[cv_g]=0;cv_resyncs[cv_g]=0;cv_gap_stops[cv_g]=0;cv_release_states[cv_g]=0;end
    always @(posedge dut_con.clk_48m) begin
        if(dut_con.rst_n && dut_con.quad.queue[cv_g].clear) begin
            if(dut_con.quad.wd_valid[cv_g]) begin
                if(!cv_queue_clear_arrival[cv_g]) $display("COVERED: queue clear with arrival LEG%0d",cv_g+5);
                cv_queue_clear_arrival[cv_g]=1;
            end
            if(dut_con.quad.tick_req && dut_con.quad.rd_mask[cv_g] && dut_con.quad.queue[cv_g].count!=0) begin
                if(!cv_queue_clear_pop[cv_g]) $display("COVERED: queue clear with nonempty read LEG%0d",cv_g+5);
                cv_queue_clear_pop[cv_g]=1;
            end
        end
        // PRE_RESET clears anchored; the engine clears aligned one clock
        // later, before RESET can be released. Its RESET->GAP arc is masked
        // by this actual integration, unlike the standalone receiver API.
        if(dut_con.rst_n && cv_link_state[cv_g]==0 && dut_con.pull_frame_done[cv_g])
            $fatal(1,"bank release cannot target an unanchored RESET receiver");
        if(dut_con.pull_frame_done[cv_g] && dut_con.ch_gen[cv_g].strm.run &&
           !dut_con.ch_gen[cv_g].strm.cfg_hold && !dut_con.ch_gen[cv_g].strm.resync_req)
            cv_release_states[cv_g][cv_link_state[cv_g]]=1;
        if(previous_state==4 && cv_link_state[cv_g]==5) cv_gap_stops[cv_g]++;
        previous_state<=cv_link_state[cv_g];
        if(dut_con.strm_par_err_flag_w[cv_g]) cv_events[cv_g]++;
        if(dut_con.eng_leg_resync_w[cv_g]) cv_resyncs[cv_g]++;
        if(dut_con.ch_gen[cv_g].strm.state==3 && dut_con.ch_gen[cv_g].strm.header &&
           dut_con.ch_gen[cv_g].strm.parity==dut_con.ch_gen[cv_g].strm.miso_q &&
           dut_con.ch_gen[cv_g].strm.shift_word[15:1]!=15'h2d6b) cv_bad_headers[cv_g]++;
    end
end endgenerate

// Provision only the external EFB model; never substitute DUT identity logic.
initial begin
    #1;
    for(integer i=0;i<96;i++) dut_con.esn_reader.efb_inst.ufm[i]=8'(i);
end

task automatic cv_check(input bit ok,input string why);
    if(!ok) $fatal(1,"COVERAGE case %0d: %s",`COVERAGE_CASE,why);
    cv_checks++;
endtask

// The USB admission level must see two receiving-clock samples, including
// start, stop and reset. Check the consumer, not a particular DUT flop name.
reg [1:0] cv_run_history=0;
reg cv_run_checked=0;
always @(posedge usb_fifo_clk or negedge dut_con.rst_n_66m)
    if(!dut_con.rst_n_66m) cv_run_history<=0;
    else cv_run_history<={cv_run_history[0],|dut_con.ch_run};
always @(negedge usb_fifo_clk) if(dut_con.rst_n_66m) begin
    if(cv_run_checked != cv_run_history[1] ||
       dut_con.usb_fifo.telemetry_active !== cv_run_history[1]) begin
        cv_check(dut_con.usb_fifo.telemetry_active===cv_run_history[1],
                 "USB telemetry-active uses two receiving-clock samples");
        cv_run_checked=cv_run_history[1];
    end
end

task automatic cv_pin_cdc();
    reg [2:0] old_value,new_value;
    cv_write(16'h11,0);
    gpio_drive_enable=3;gpio_drive=0;daisy_input_tb=0;
    repeat(3) @(posedge dut_con.clk_48m);
    #1;
    for(integer p=1;p<=8;p++) begin
        old_value={dut_con.daisy_in_raw,dut_con.gpio_in};
        new_value=3'(p^(p>>1));
        @(negedge dut_con.clk_48m);
        {daisy_input_tb,gpio_drive}=new_value;
        #1;cv_check({dut_con.daisy_in_raw,dut_con.gpio_in}===old_value,
                    "pin changes cannot directly change register inputs");
        @(posedge dut_con.clk_48m);
        #1;cv_check({dut_con.daisy_in_raw,dut_con.gpio_in}===old_value,
                    "first sampling stage is not exposed to register reads");
        @(posedge dut_con.clk_48m);
        #1;cv_check({dut_con.daisy_in_raw,dut_con.gpio_in}===new_value,
                    "second sample reaches register inputs");
    end
    gpio_drive_enable=0;daisy_input_tb=0;
endtask

always @(posedge dut_con.clk_48m) if(dut_con.rst_n) begin
    if(dut_con.ctrl_tx_valid && !dut_con.ctrl_early)
        $fatal(1,"control data cannot precede its frame reservation");
    if(dut_con.cdc_rx_full && !dut_con.cdc_rx_almost_full)
        $fatal(1,"RX full must imply the earlier admission threshold");
    if(dut_con.cfg_ctrl.state==1 && (dut_con.cfg_spi_busy_in || dut_con.cfg_acq_busy_w))
        $fatal(1,"integrated configuration admission must own an idle master and leg");
    if(dut_con.telem_start_w)
        cv_check(dut_con.engine.state==0 || dut_con.engine.state==1 || dut_con.engine.state==7,
                 "serialized USB restart cannot interrupt a committed frame");
    if(dut_con.cfg_go_accept_w) cv_go++;
    if(dut_con.cfg_spi_collision_w) cv_rejected++;
    if(dut_con.cfg_spi_start) cv_spi_starts++;
end
always @(posedge usb_fifo_clk)
    if(dut_con.rst_n && !dut_con.fsm_rx_ready) cv_rx_stalls++;

task automatic cv_response(input [15:0] expected_flags,input [15:0] address,output reg [15:0] value);
    reg [15:0] m,f,a,d;
    begin: response_loop
        for(integer n=0;n<4096;n++) begin
            u_ft600q.wait_response_frame_typed(m,f,a,d);
            cv_check(m===16'h55aa,"response magic");
            if(f==16'hffff) begin
                cv_faults++; cv_fault_bits=cv_fault_bits|a; cv_parity_count+=d;
            end else begin
                cv_check(f===expected_flags && a===address,$sformatf("response identity got %h/%h expected %h/%h",f,a,expected_flags,address));
                value=d; disable response_loop;
            end
        end
        $fatal(1,"too many fault responses");
    end
endtask
task automatic cv_write(input [15:0] address,input [15:0] value);
    reg [15:0] d;
    u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),address,value);
    cv_response(flags_wr(),address,d);
    cv_check(d===value,"write echo");
endtask
task automatic cv_read(input [15:0] address,output reg [15:0] value);
    u_ft600q.send_command_frame(CMD_MAGIC,flags_rd(),address,0);
    cv_response(flags_rd(),address,value);
endtask
task automatic cv_expect(input [15:0] address,input [15:0] expected);
    reg [15:0] d;
    cv_read(address,d);
    cv_check(d===expected,$sformatf("register %04h got %04h expected %04h",address,d,expected));
endtask

// Full external reset also abandons the host's in-flight USB transfer and parser.
task automatic cv_reset(input bit use_programn);
    @(negedge dut_con.clk_48m);
    if(use_programn) programn_tb=0; else devrst_n=0;
    #100;
    cv_check(usb_reset_n===0,"reset reaches FT600");
    u_ft600q.rx_wr_ptr=0; u_ft600q.rx_rd_ptr=0;
    u_ft600q.ctrl_wr_ptr=0; u_ft600q.ctrl_rd_ptr=0;
    u_ft600q.telem_wr_ptr=0; u_ft600q.telem_rd_ptr=0;
    u_ft600q.tx_rd_ptr=0;
    u_ft600q.set_txe_backpressure(0);
    link_flip=0;link_silent=0;link_clock_stop=0;link_driver_enable=0;link_driver_data=0;faultn_tb=1;
    #500; programn_tb=1; devrst_n=1;
    wait(dut_con.rst_n); #1000;
    cv_expect(16'h0140,0);
    cv_check(dut_con.engine.state==0,"reset leaves telemetry idle");
endtask

task automatic cv_tail_write(input integer ch,input [7:0] opcode,input [7:0] value);
    reg [15:0] d;
    cv_write(16'h0030,{opcode,value});
    cv_write(16'h0031,16'h004c|ch);
    #40000;
    cv_read(16'h0031,d);cv_check(!d[3],"tail write completed");
endtask
task automatic cv_tails_ready();
    cv_write(16'h0002,15);cv_write(16'h0060,1);
    for(integer ch=0;ch<4;ch++) begin
        cv_tail_write(ch,8'h01,8'h11);
        cv_tail_write(ch,8'h06,8'h01);
        cv_tail_write(ch,8'h02,8'h01);
    end
    cv_write(16'h0060,0);
endtask
task automatic cv_start();
    cv_tails_ready();cv_write(16'h0140,15);
endtask

function automatic [31:0] cv_crc_word(input [31:0] previous,input [15:0] word_value);
    reg [31:0] c;
    c=previous;
    // Wire CRC is reflected, high byte then low byte.
    for(integer b=0;b<16;b++) c=(c>>1) ^ ((c[0]^word_value[b^8]) ? 32'hedb88320:0);
    return c;
endfunction
task automatic cv_frame(input bit require_clean);
    reg [15:0] hdr,ph;
    reg [31:0] crc;
    reg [15:0] last_word;
    u_ft600q.wait_telemetry_frame_v3_typed(hdr);
    cv_check(hdr==1,"telemetry header");
    crc=cv_crc_word(32'hffffffff,hdr);
    crc=cv_crc_word(crc,u_ft600q.v3_count_lo);crc=cv_crc_word(crc,u_ft600q.v3_count_hi);
    for(integer i=0;i<4096;i++) crc=cv_crc_word(crc,u_ft600q.v3_data[i]);
    for(integer ch=0;ch<4;ch++) crc=cv_crc_word(crc,u_ft600q.v3_phase[ch]);
    cv_check({u_ft600q.v3_crc[0],u_ft600q.v3_crc[1]}==~crc,"CRC protects header, timestamp, payload and status");
    for(integer ch=0;ch<4;ch++) begin
        ph=u_ft600q.v3_phase[ch];
        if(require_clean) cv_check(!ph[14]&&!ph[12]&&ph[9:0]!=1023,$sformatf("LEG%0d available: %h",ch+5,ph));
        if(!ph[14]&&!ph[12]&&ph[9:0]!=1023) begin
            last_word=u_ft600q.v3_data[ch];
            for(integer i=1;i<1024;i++) begin
                cv_check(u_ft600q.v3_data[4*i+ch]===16'(last_word+1),$sformatf("LEG%0d ordered counter word %0d",ch+5,i));
                last_word=u_ft600q.v3_data[4*i+ch];
            end
        end
    end
endtask

task automatic cv_registers();
    reg [15:0] pattern,d;
    cv_pin_cdc();
    for(integer p=0;p<4;p++) begin
        case(p) 0:pattern=0;1:pattern=16'hffff;2:pattern=16'haaaa;3:pattern=16'h5555;endcase
        cv_write(4,pattern);cv_expect(4,pattern);cv_write(5,~pattern);cv_expect(5,~pattern);
        cv_write(2,pattern);cv_expect(2,pattern&15);
        cv_write(3,pattern);cv_expect(3,pattern&1);
        cv_check(dut_con.LEDn_0===~pattern[0],"active-low LED");
        daisy_input_tb=pattern[1];cv_write(16'h10,pattern);cv_expect(16'h10,pattern&3);
        cv_check(dut_con.DaisyChain_output0===pattern[0],"daisy output");
        cv_write(16'h30,pattern);cv_expect(16'h30,pattern);
        cv_write(16'h32,pattern);cv_expect(16'h32,pattern);
        cv_write(16'h33,~pattern);cv_expect(16'h33,~pattern);
        cv_write(16'h60,pattern);cv_expect(16'h60,pattern&63);
    end
    for(integer oe=0;oe<4;oe++) for(integer value=0;value<4;value++) begin
        gpio_drive_enable=0;cv_write(16'h11,(oe<<2)|value);
        #100;for(integer b=0;b<2;b++)
            cv_check(usb_gpio[b]===(oe[b] ? value[b]:1'bz),"GPIO output enable/high impedance");
        gpio_drive_enable=~oe[1:0];gpio_drive=~value[1:0];
        #100;cv_expect(16'h11,(oe<<2)|((value&oe)|((~value)&(~oe)&3)));
    end
    gpio_drive_enable=0;cv_write(16'h11,0);cv_write(2,0);
    for(integer ch=0;ch<4;ch++) begin
        cv_write(16'h100+16*ch,3);cv_expect(16'h100+16*ch,1);
        cv_check(dut_con.ch_local_rst==0,"local-reset strobe clears");
        cv_expect(16'h101+16*ch,1);cv_expect(16'h102+16*ch,0);
        cv_write(16'h100+16*ch,0);cv_expect(16'h100+16*ch,0);
    end
    cv_write(16'h140,15);cv_expect(16'h140,15);cv_write(16'h140,0);
    cv_write(16'h52,1);cv_read(16'h53,d);cv_check(d[2],"watchdog enable");
    cv_write(16'h52,0);cv_read(16'h53,d);cv_check(d[2],"zero pet does not disable watchdog");
    cv_check(!dut_con.wd_pet_w,"watchdog pet strobe clears");
    for(integer a=6;a<=9;a++) begin cv_read(a,d);cv_write(a,~d);cv_expect(a,d);end
    for(integer a=16'h34;a<=16'h36;a++) cv_expect(a,0);
    cv_expect(16'h12,9);cv_expect(16'h5c,0);
    cv_read(16'h55,d);cv_check(d[15:13]==0,"timestamp high reserved bits");
    cv_read(16'h58,d);cv_check(d[15:4]==0,"fault register reserved bits");
    cv_read(16'h5f,d);cv_check(d[7:6]==0,"USB status reserved bits");
    cv_write(16'hffff,16'hdead);cv_expect(16'hffff,0);cv_expect(4,16'h5555);
endtask

task automatic cv_identity_ready(input integer block_id);
    reg [15:0] status;
    integer polls;
    cv_write(16'h61,block_id);
    polls=0;
    do begin
        #10000; cv_read(16'h62,status); polls++;
    end while(status==2 && polls<2000);
    cv_check(status==1,"identity completed within 20 ms");
endtask

task automatic cv_identity();
    integer length_words;
    reg [15:0] expected;
    cv_expect(16'h62,0);cv_expect(16'h200,0);
    // A build-ID request must wait for the shared RAM, never return microcode.
    dut_con.esn_reader.efb_inst.ack_block=1;
    cv_write(16'h61,201);
    fork
        begin
            wait(dut_con.cmd_dec.state==dut_con.cmd_dec.ST_REG_RD && dut_con.reg_addr==7);
            repeat(20) @(negedge dut_con.clk_48m);
            cv_check(!dut_con.register_ready,"build-ID read waits while EFB owns RAM");
            dut_con.esn_reader.efb_inst.ack_block=0;
        end
        begin cv_expect(7,dut_con.u_build_id.hash[31:16]);end
    join
    cv_expect(8,dut_con.u_build_id.hash[15:0]);cv_expect(9,{15'b0,dut_con.u_build_id.dirty});
    cv_expect(16'h62,1);cv_expect(16'h200,16'hdead);
    for(integer round_index=0;round_index<2;round_index++) begin
        for(integer block_index=200;block_index<=202;block_index++) begin
            length_words=block_index==200 ? 32 : block_index==201 ? 4 : 16;
            cv_identity_ready(block_index);
            cv_expect(16'h63,block_index);cv_expect(16'h64,2*length_words);
            for(integer i=0;i<length_words;i++) begin
                if(block_index==201) case(i)
                    0:expected=16'hdead;1:expected=16'hbeef;
                    2:expected=16'hcafe;3:expected=16'hf00d;
                endcase
                else expected=16'(((block_index==202 ? 64 : 0)+2*i)*256+
                                  (block_index==202 ? 64 : 0)+2*i+1);
                cv_expect(16'h200+i,expected);
                cv_write(16'h200+i,0);cv_expect(16'h200+i,expected);
            end
            cv_expect(16'h200+length_words,0);cv_expect(16'h27f,0);
        end
        cv_write(16'h61,round_index ? 16'hffff:16'd203);
        cv_expect(16'h62,4);cv_expect(16'h64,0);cv_expect(16'h200,0);
    end
    cv_write(16'h61,0);cv_expect(16'h62,4);cv_expect(16'h64,0);cv_expect(16'h200,0);
    cv_reset(1);cv_expect(16'h62,0);cv_expect(16'h200,0);
    // A second request cancels an in-flight read and performs bounded cleanup.
    // Request through USB while the external EFB model refuses its ACK.
    dut_con.esn_reader.efb_inst.ack_block=1;
    cv_write(16'h61,200);cv_expect(16'h62,2);
    cv_write(16'h61,201);
    dut_con.esn_reader.efb_inst.ack_block=0;
    begin
        reg [15:0] status;
        integer polls;
        polls=0;
        do begin #10000;cv_read(16'h62,status);polls++;end while(status==2 && polls<1000);
        cv_check(status==4,"overlapping identity request reports error after bounded cleanup");
        cv_expect(16'h200,0);
    end
    cv_identity_ready(201);cv_expect(16'h200,16'hdead);
    cv_check(dut_con.esn_reader.efb_inst.protocol_errors==0,"documented EFB command sequence");
    for(integer fault=0;fault<3;fault++) begin
        reg [15:0] status;
        integer polls;
        dut_con.esn_reader.efb_inst.ack_block=fault==0;
        dut_con.esn_reader.efb_inst.tx_block=fault==1;
        dut_con.esn_reader.efb_inst.rx_block=fault==2;
        cv_write(16'h61,200);polls=0;
        do begin #10000;cv_read(16'h62,status);polls++;end while(status[1] && polls<2000);
        cv_check(status==4,"EFB acknowledgement/TX/RX stall terminates with error");
        cv_expect(16'h200,0);
        dut_con.esn_reader.efb_inst.ack_block=0;
        dut_con.esn_reader.efb_inst.tx_block=0;
        dut_con.esn_reader.efb_inst.rx_block=0;
        cv_identity_ready(200);cv_expect(16'h200,16'h0001);
    end
endtask

bit cv_waiting_deadline=0;

task automatic cv_config();
    integer before_go,before_reject,before_spi,divider;
    bit rejected;
    reg [15:0] d;
    for(integer running=0;running<2;running++) begin
        for(integer ch=0;ch<4;ch++) begin
            cv_write(2,1<<ch);cv_write(16'h140,running ? 1<<ch:0);
            for(integer mode=0;mode<2;mode++) for(integer n=0;n<8;n++) begin
                // Harmless read-only ping opcode; transport direction still varies.
                cv_write(16'h30,16'haa00);
                before_go=cv_go;before_reject=cv_rejected;before_spi=cv_spi_starts;
                rejected=(n!=2 && n!=3 && n!=5) || (!mode && (n>3 || running));
                cv_write(16'h31,(n<<5)|(mode<<2)|8|ch);
                #80000;
                cv_check(cv_go-before_go==!rejected,"configuration admission matrix");
                cv_check(cv_rejected-before_reject==rejected,"configuration rejection pulse");
                cv_check(cv_spi_starts-before_spi==!rejected,"only accepted command starts a pin transaction");
                cv_read(16'h31,d);cv_check(!d[3],"configuration completes or is rejected");
            end
            for(integer op=3;op<=4;op++) begin
                cv_write(16'h30,op<<8);before_go=cv_go;before_reject=cv_rejected;
                cv_write(16'h31,16'h4c|ch);#1000;
                cv_check(cv_go==before_go && cv_rejected==before_reject+1,"passthrough rejected");
            end
            cv_write(16'h140,0);
            cv_write(16'h30,16'haa00);cv_write(16'h31,16'h68|ch);#80000;
            cv_read(16'h35,d);cv_check(d[15:8]==8'h55,"legal ping after rejection");
        end
    end
    for(integer rate=0;rate<4;rate++) begin
        case(rate) 0:divider=0;1:divider=1;2:divider=31;3:divider=63;endcase
        cv_write(16'h60,divider);
        for(integer ch=0;ch<4;ch++) begin
            cv_write(2,1<<ch);cv_write(16'h30,16'haa00);cv_write(16'h31,16'h68|ch);#80000;
            cv_read(16'h35,d);cv_check(d[15:8]==8'h55,"ping at divider 0/1/31/63 on each leg");
        end
    end
    cv_read(6,d);cv_check(cv_fault_bits[4],"rejection delivered as USB fault bit 4");
    cv_write(2,15);cv_write(16'h140,0);cv_write(16'h60,1);
    for(integer pattern=0;pattern<4;pattern++) begin
        reg [15:0] value;
        case(pattern) 0:value=16'hffff;1:value=16'haaaa;2:value=16'h5555;3:value=0;endcase
        cv_write(16'h30,value);cv_write(16'h32,value);cv_write(16'h33,value);
        cv_write(16'h31,16'hac);#80000;cv_read(16'h31,d);
        cv_check(!d[3],"five-byte harmless pattern completes without replay");
    end
    cv_write(16'h30,16'haa00);cv_write(16'h31,16'h68);#80000;
    cv_read(16'h35,d);cv_check(d[15:8]==8'h55,"legal ping recovers after unsupported pattern opcodes");
    cv_read_start_overlap();
endtask

`include "tests/test_coverage_stream.sv"
`include "tests/test_coverage_boundary.sv"

initial begin
    @(posedge devrst_n);#1500;
    $display("SCENARIO: coverage case %0d",`COVERAGE_CASE);
    case(`COVERAGE_CASE)
        0:cv_resets(); 1:cv_links(); 2:cv_config(); 3:cv_registers();
        4:cv_usb_pressure(); 5:cv_fault_overlap(); 6:cv_counters(); 7:cv_identity();
        8:cv_queue_reset_overlap();
        9:cv_frame_boundaries();
    endcase
    $display("RESULTS: %0d passed, 0 failed",cv_checks);
    $display("STATUS: PASS");$finish;
end
initial begin : progress_timeout
    integer previous_checks;
    forever begin
        previous_checks=cv_checks;#5_000_000;
        if(previous_checks==cv_checks && !cv_waiting_deadline)
            $fatal(1,"coverage case %0d made no progress: decoder=%0d engine=%0d cfg=%0d",`COVERAGE_CASE,dut_con.cmd_dec.state,dut_con.engine.state,dut_con.cfg_ctrl.state);
    end
end
initial begin
    if (`COVERAGE_CASE==8 || `COVERAGE_CASE==9) #1_200_000_000; else #300_000_000;
    $fatal(1,"coverage case %0d timeout",`COVERAGE_CASE);
end
`endif

