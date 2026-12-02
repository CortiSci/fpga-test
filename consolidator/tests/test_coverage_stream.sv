// Included only by test_coverage.sv, inside tb_top.
task automatic cv_resets();
    reg [15:0] d;
    // Real decoder states reached by complete/partial USB commands.
    for(integer state_index=0;state_index<6;state_index++) begin
        $display("SCENARIO: reset decoder state %0d",state_index);
        u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_rd());
        if(state_index==0) begin
            wait(dut_con.cmd_dec.word_idx==2);cv_reset(0);
        end else begin
            u_ft600q.send_word(6);u_ft600q.send_word(0);
            wait(dut_con.cmd_dec.state==state_index);
            cv_reset(state_index[0]);
        end
        cv_expect(4,16'hcefa);cv_expect(6,2);
        cv_check(u_ft600q.ctrl_wr_ptr==u_ft600q.ctrl_rd_ptr,"no stale response after reset");
    end
    cv_write(2,1);cv_write(16'h30,16'haa00);
    u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),16'h31,16'h68);
    wait(dut_con.cfg_ctrl.state==1);cv_reset(1);
    cv_check(!dut_con.cfg_busy_w,"reset aborts pending configuration");
    // Header, payload, status and CRC phases, reached by ordinary streaming.
    for(integer phase=0;phase<6;phase++) begin
        $display("SCENARIO: reset frame phase %0d",phase);
        cv_start();
        case(phase)
            0:wait(dut_con.engine.state==dut_con.engine.S_HDR);
            1:wait(dut_con.engine.state==dut_con.engine.S_DATA_WR);
            2:wait(dut_con.engine.state==dut_con.engine.S_PHASE_WR);
            3:wait(dut_con.engine.state==dut_con.engine.S_CRC_WR);
            4:wait(dut_con.engine.state==dut_con.engine.S_TICK_REQ);
            5:wait(dut_con.engine.state==dut_con.engine.S_TICK_WAIT);
        endcase
        cv_reset(phase[0]);
        cv_start();cv_frame(0);cv_frame(1);
        cv_write(16'h140,0);cv_write(0,1);#500;
        cv_check(dut_con.engine.state==0,"host reset leaves engine idle");
        cv_write(16'h140,15);cv_frame(0);cv_frame(1);
        cv_reset(0);
    end
    // A queued stop may reach registers mid-frame; its response must wait for
    // a complete frame. A subsequent start cannot jump from a committed-frame
    // state directly to HDR. Exercise all phases through USB, not forced state.
    for(integer phase=1;phase<=6;phase++) begin
        cv_start();cv_frame(0);cv_frame(1);
        wait(dut_con.engine.state==phase);
        cv_write(16'h140,0);
        // Stop removes the data sources. The finishing packet must retain CRC
        // and flag unavailable legs; only still-valid legs require sample order.
        cv_frame(0);
        cv_check(!dut_con.any_run,"stop reaches every streaming phase");
        cv_write(16'h140,15);cv_frame(0);cv_frame(1);
        cv_reset(0);
    end
endtask

task automatic cv_links();
    integer before_events,before_headers,before_resync;
    bit flagged,other_clean;
    cv_start();cv_frame(0);cv_frame(1);
    for(integer ch=0;ch<4;ch++) begin
        for(integer kind=0;kind<3;kind++) begin
            $display("SCENARIO: fault LEG%0d kind %0d",ch+5,kind);
            before_events=cv_events[ch];before_headers=cv_bad_headers[ch];before_resync=cv_resyncs[ch];
            if(kind==0) begin
                // Flip exactly one payload parity bit at the external MISO pin.
                // The receiver samples the pin one clock before consuming miso_q.
                wait(cv_link_state[ch]==2 && cv_link_bit[ch]==0 && !cv_link_header[ch]);
                @(negedge dut_con.clk_48m);link_flip[ch]=1;
                @(negedge dut_con.clk_48m);link_flip[ch]=0;
            end else if(kind==1) begin
                // Flip a header bit AND its parity: bad header with valid parity.
                wait(cv_link_state[ch]==2 && cv_link_bit[ch]==14 && cv_link_header[ch]);
                @(negedge dut_con.clk_48m);link_flip[ch]=1;
                @(negedge dut_con.clk_48m);link_flip[ch]=0;
                wait(cv_link_state[ch]==2 && cv_link_bit[ch]==0);
                @(negedge dut_con.clk_48m);link_flip[ch]=1;
                @(negedge dut_con.clk_48m);link_flip[ch]=0;
            end else begin
                // Stop the actual tail SPI clock after bank admission.
                wait(cv_link_state[ch]==1 && !cv_link_header[ch] && cv_admitted[ch]);
                @(negedge spi_sclk_t2b[ch]);link_clock_stop[ch]=1;link_silent[ch]=1;
            end
            flagged=0;other_clean=0;
            for(integer frame=0;frame<3;frame++) begin
                cv_frame(0);
                if(u_ft600q.v3_phase[ch][14] || u_ft600q.v3_phase[ch][12] || u_ft600q.v3_phase[ch][9:0]==1023) flagged=1;
                if(!u_ft600q.v3_phase[(ch+1)%4][14] && !u_ft600q.v3_phase[(ch+1)%4][12] && u_ft600q.v3_phase[(ch+1)%4][9:0]!=1023) other_clean=1;
            end
            cv_check(flagged,$sformatf("LEG%0d damaged/unavailable acquisition flagged, kind %0d",ch+5,kind));
            cv_check(other_clean,"unaffected leg continues ordered data");
            if(kind<2) cv_check(cv_events[ch]>before_events,"bad wire word rejected by selected tail receiver");
            if(kind==1) cv_check(cv_bad_headers[ch]>before_headers,"malformed header has correct parity");
            if(kind==2) cv_check(cv_resyncs[ch]>before_resync,"admitted silent leg triggers bounded resynchronization");
            @(negedge spi_sclk_t2b[ch]);link_clock_stop[ch]=0;link_silent[ch]=0;
            begin: recovery_frames
                bit recovered;
                recovered=0;
                begin: recovery_loop
                    for(integer frame=0;frame<8;frame++) begin
                        cv_frame(0);
                        if(!u_ft600q.v3_phase[ch][14] && !u_ft600q.v3_phase[ch][12] && u_ft600q.v3_phase[ch][9:0]!=1023) begin
                            recovered=1;disable recovery_loop;
                        end
                    end
                end
                cv_check(recovered,$sformatf("LEG%0d recovers within eight frames after fault %0d",ch+5,kind));
            end
            begin reg [15:0] d;cv_read(6,d);end
        end
    end
    begin reg [15:0] d;cv_read(6,d);end
    cv_check(cv_fault_bits[5] && cv_parity_count>=8,"USB parity summary accounts for injected errors");
    cv_check(dut_con.ch_buf_ovf==0,"pull grant prevents FIFO overflow");
endtask

task automatic cv_fragment_word(input [15:0] value,input integer split);
    if(split==0) u_ft600q.send_word(value);
    else begin
        u_ft600q.send_beat({8'he7,value[7:0]},1);
        u_ft600q.send_beat({value[15:8],8'hd3},2);
    end
endtask
task automatic cv_usb_pressure();
    reg [15:0] d;
    integer stalls_before;
    // Alternating lanes with poisoned invalid bytes through real USB+CDC+decoder.
    u_ft600q.set_rxf_packet_gap(1,5);
    for(integer split=0;split<4;split++) begin
        cv_fragment_word(CMD_MAGIC,split%2);
        cv_fragment_word(flags_wr(),(split+1)%2);
        cv_fragment_word(4,split%2);cv_fragment_word(16'hb170+split,(split+1)%2);
        cv_response(flags_wr(),4,d);cv_check(d==16'hb170+split,"fragmented command byte order");
        cv_expect(4,16'hb170+split);
    end
    // A dangling single byte must not poison the next connection's command.
    u_ft600q.send_beat(16'hee55,1);#1000;cv_reset(0);cv_expect(6,2);
    u_ft600q.set_rxf_packet_gap(0,0);
    cv_start();cv_frame(0);cv_frame(1);
    stalls_before=cv_rx_stalls;
    wait(dut_con.engine.state==dut_con.engine.S_PHASE_WR);
    u_ft600q.set_txe_backpressure(1);
    // Less than host-queue capacity, more than the device command FIFO.
    for(integer i=0;i<48;i++) u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),4,16'h7000+i);
    #1_000_000;
    cv_check(cv_rx_stalls>stalls_before,"integrated RX backpressure exercised");
    u_ft600q.set_txe_backpressure(0);
    for(integer i=0;i<48;i++) begin
        cv_response(flags_wr(),4,d);cv_check(d==16'h7000+i,"burst response exactly once, in order");
        // Keep the capture bounded while commands are deferred between frames.
        while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
    end
    cv_expect(4,16'h702f);cv_frame(0);cv_frame(1);
    cv_check(u_ft600q.overflow_drop_count==0,"no USB writes while refused");
    // Drain slowly enough to keep the real TX FIFO full at the CRC boundary.
    wait(dut_con.engine.state==dut_con.engine.S_DATA_WR && dut_con.engine.tick_cnt==100);
    u_ft600q.set_txe_drain_limit(20,1);
    wait(dut_con.engine.state==dut_con.engine.S_CRC_WR && dut_con.engine.crc_ready && !dut_con.telem_tx_ready && !dut_con.engine.discard_frame);
    cv_check(1,"CRC ready while USB FIFO is refusing the tail of the frame");
    u_ft600q.set_txe_drain_limit(0,2048);
    cv_frame(0);cv_frame(0);cv_frame(1);
endtask

task automatic cv_fault_overlap();
    reg [15:0] d;
    integer faults_before;
    // A partial command delays fault dispatch; low pin returns high before ACK.
    u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_rd());
    wait(dut_con.cmd_dec.word_idx==2);
    faultn_tb=0;#1000;faultn_tb=1;#1000;
    cv_check(dut_con.fault_latch,"short isolator fault latched");
    u_ft600q.set_txe_backpressure(1);
    u_ft600q.send_word(6);u_ft600q.send_word(0);#10000;
    cv_check(!dut_con.fault_latch,"queued fault snapshot clears inactive latch");
    u_ft600q.set_txe_backpressure(0);cv_response(flags_rd(),6,d);cv_expect(6,2);
    cv_check(cv_fault_bits[0],"isolator fault delivered over USB");
    // Active faults win over acknowledgement. A later edge gets its own report.
    faults_before=cv_faults;faultn_tb=0;#10000;
    cv_read(1,d);cv_check(d[1:0]==3,"active isolator fault survives ACK");
    faultn_tb=1;#1000;
    u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_rd());
    wait(dut_con.cmd_dec.word_idx==2);
    faultn_tb=0;#1000;faultn_tb=1;#1000;
    u_ft600q.send_word(6);u_ft600q.send_word(0);cv_response(flags_rd(),6,d);
    cv_read(1,d);cv_check(cv_faults>=faults_before+2,"separate fault edges are not lost");
    cv_expect(1,0);
    // Configuration rejection alongside a physical fault must preserve both.
    u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_wr());
    u_ft600q.send_word(16'h30);u_ft600q.send_word(16'h0300);cv_response(flags_wr(),16'h30,d);
    u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),16'h31,16'h004c);
    wait(dut_con.cfg_spi_collision_w);faultn_tb=0;#300;faultn_tb=1;
    cv_response(flags_wr(),16'h31,d);cv_expect(6,2);
    cv_check((cv_fault_bits&16'h11)==16'h11,"overlapping system/rejection events preserved");
`ifdef SIM_SHORT_WD
    for(integer bite=0;bite<2;bite++) begin
        cv_fault_bits=0;
        cv_write(16'h52,1);
        @(negedge usb_reset_n);#100;
        cv_check(dut_con.ch_run==0,"watchdog stops acquisition");
        // Host reconnect abandons its old transfer, not the sticky reset cause.
        u_ft600q.rx_wr_ptr=0;u_ft600q.rx_rd_ptr=0;
        u_ft600q.ctrl_wr_ptr=0;u_ft600q.ctrl_rd_ptr=0;
        u_ft600q.telem_wr_ptr=0;u_ft600q.telem_rd_ptr=0;u_ft600q.tx_rd_ptr=0;
        @(posedge usb_reset_n);wait(dut_con.rst_n);#2000;
        cv_expect(6,2);cv_check(cv_fault_bits[3],"watchdog cause survives its reset");
        cv_check(dut_con.wd_rst_clr_tog==!bite[0],"watchdog ACK toggle exercises both directions");
        #1000;cv_check(!dut_con.wd_rst_occurred,"watchdog cause acknowledged across CDC");
    end
`endif
endtask

task automatic cv_counters();
    reg [15:0] d;
    reg [15:0] expected_rx;
    reg [7:0] expected_stall;
    bit count_stall;
    // Accelerated boundary setup, not a measurement of 59.6-hour elapsed time.
    @(negedge dut_con.clk_48m);
    dut_con.frame_ctr.frame_cnt=29'h1fffffff;dut_con.frame_ctr.div=19999;
    @(posedge dut_con.clk_48m);#1;
    cv_check(dut_con.frame_cnt_w==0 && dut_con.tick_2k5_w,"29-bit timestamp wraps on tick");
    cv_write(16'h57,0);cv_expect(16'h56,0);
    // Issue an ordinary reset command, arrange a coincident natural divider tick.
    u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),16'h57,1);
    wait(dut_con.frame_cnt_rst_w);
    @(negedge dut_con.clk_48m);dut_con.frame_ctr.div=19999;
    @(posedge dut_con.clk_48m);#1;
    cv_check(dut_con.frame_cnt_w==0 && dut_con.tick_2k5_w,"counter reset wins over tick");
    cv_response(flags_wr(),16'h57,d);
    @(negedge dut_con.clk_48m);dut_con.usb_rx_words_r=16'hfffc;
    cv_read(16'h5e,d);cv_check(d==0,"USB RX count wraps on fourth accepted word");
    cv_start();cv_frame(0);cv_frame(1);
    // Score every clock, including low/no-backlog ticks and rollover under stall.
    u_ft600q.set_txe_backpressure(1);
    wait(dut_con.cdc_tx_almost_full);
    @(negedge dut_con.clk_48m);dut_con.usb_txe_stall_r=8'hfe;
    expected_stall=8'hfe;expected_rx=dut_con.usb_rx_words_r;
    for(integer cycle=0;cycle<100000;cycle++) begin
        @(posedge dut_con.clk_48m);
        count_stall=dut_con.tick_2k5_w && dut_con.usb_dbg_s1[6] && dut_con.cdc_tx_almost_full;
        if(count_stall) expected_stall++;
        if(dut_con.cmd_rx_valid_w && dut_con.cmd_rx_ready_w) expected_rx++;
        #1;cv_check(dut_con.usb_txe_stall_r===expected_stall,"TXE stall counter event qualification");
        cv_check(dut_con.usb_rx_words_r===expected_rx,"RX count matches accepted commands");
    end
    cv_check(expected_stall<8'hfe,"8-bit stall counter rollover reached");
    u_ft600q.set_txe_backpressure(0);
    wait(!dut_con.usb_dbg_s1[6] && dut_con.cdc_tx_almost_full);
    // Place the divider at its boundary; do not alter USB readiness or the FIFO.
    @(negedge dut_con.clk_48m);dut_con.frame_ctr.div=19999;
    wait(dut_con.tick_2k5_w);
    expected_stall=dut_con.usb_txe_stall_r;
    @(posedge dut_con.clk_48m);#1;
    cv_check(dut_con.usb_txe_stall_r==expected_stall,"ready USB with backlog is not counted as a stall");
    cv_frame(0);cv_frame(0);
    cv_read(16'h5d,d);cv_check(d[15:8]==0,"stall register zero extension");
endtask
