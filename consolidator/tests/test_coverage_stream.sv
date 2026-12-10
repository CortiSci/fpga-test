// Per-leg reset remains a legal register write during acquisition. It may
// discard queued words, but cannot leave shifted samples labelled as valid.
task automatic cv_queue_reset_overlap();
    for(integer ch=0;ch<4;ch++) begin
        // Try observed edge offsets first; retain the bounded search if a
        // simulator's USB/core phase ordering differs. Hits are mandatory.
        for(integer attempt=0;attempt<68;attempt++) begin
            integer phase;
            case(attempt)
                0:phase=1;1:phase=19;2:phase=20;3:phase=37;
                default:phase=attempt-4;
            endcase
            $display("SCENARIO: queue reset LEG%0d phase %0d",ch+5,phase);
            cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
            wait(dut_con.engine.state==dut_con.engine.S_DATA_WR && dut_con.engine.tick_cnt==100);
            wait(cv_link_state[ch]==2 && cv_link_bit[ch]==8 && !cv_link_header[ch]);
            repeat(phase) @(negedge dut_con.clk_48m);
            cv_write(16'h100+16*ch,3); // Keep RUN, pulse this queue's reset.
            cv_frame(0);cv_frame(0);cv_frame(1);
            if(cv_queue_clear_arrival[ch] && cv_queue_clear_pop[ch]) break;
        end
    end
    $display("Queue overlap: arrival=%b pop=%b",cv_queue_clear_arrival,cv_queue_clear_pop);
    cv_check(cv_queue_clear_arrival==15,"queue reset overlaps a word arrival on every leg");
    cv_check(cv_queue_clear_pop==15,"queue reset overlaps a nonempty read on every leg");
    cv_reset(0);
endtask

// Keep a complete second command queued while a fault waits behind a frame.
// The decoder must accept that command at RX index zero without dispatching a
// fault packet over its words. All stimulus enters through USB and FAULTN.
task automatic cv_fault_command_boundary();
    reg [15:0] d;
    integer before_hits;
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
    before_hits=cv_fault_rx_boundaries;
    wait(dut_con.engine.state==dut_con.engine.S_DATA_WR && dut_con.engine.tick_cnt==100);
    // Scratch reads back a non-zero reset value, so a lost reply cannot pass as zero.
    u_ft600q.send_command_frame(CMD_MAGIC,flags_rd(),4,0);
    wait(dut_con.cmd_dec.state==dut_con.cmd_dec.ST_TX_WAIT && dut_con.framer_busy);
    faultn_tb=0;repeat(8) @(posedge dut_con.clk_48m);
    u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),4,16'hb453);
    cv_response(flags_rd(),4,d);cv_check(d==16'hcefa,"first response survives queued command/fault overlap");
    cv_response(flags_wr(),4,d);cv_check(d==16'hb453,"queued command executes exactly once");
    cv_expect(4,16'hb453);
    cv_check(cv_fault_rx_boundaries>before_hits,"pending fault overlaps valid RX at command boundary");
    cv_check(cv_fault_bits[0],"deferred isolator report reaches the host");
    // The held fault has stopped acquisition; the committed frame completes.
    cv_expect(16'h140,0);
    while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
    cv_reset(0);
endtask

task automatic cv_read_start_overlap();
    reg [15:0] d;
    integer before_overlap;
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
    cv_write(16'h140,0);
    while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
    // Admit a read while stopped, then start RUN before it completes.
    // This differs from a read submitted against an already-streaming leg.
    cv_write(16'h30,16'haa00);
    cv_write(16'h31,16'h68);
    cv_check(dut_con.cfg_busy_w,"read is still in progress before RUN request");
    before_overlap=cv_cfg_read_run_overlap;
    cv_write(16'h140,15);
    cv_check(cv_cfg_read_run_overlap>before_overlap,"RUN overlaps an admitted read transaction");
    begin: poll_read_done
        // The read needs about 35 us for 24 bits plus reply clocks.
        for(integer polls=0;polls<1024;polls++) begin
            cv_read(16'h31,d);
            if(!d[3]) disable poll_read_done;
        end
        $fatal(1,"admitted read did not complete after RUN started");
    end
    cv_read(16'h35,d);cv_check(d[15:8]==8'h55,"admitted read keeps its byte-2 reply");
    cv_frame(0);cv_frame(0);cv_frame(1);
    cv_reset(0);
endtask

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
        cv_expect(4,16'hcefa);cv_expect(6,0);
        cv_check(u_ft600q.ctrl_wr_ptr==u_ft600q.ctrl_rd_ptr,"no stale response after reset");
    end
    cv_write(16'h30,16'haa00);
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
        cv_write(16'h140,0);cv_host_reset();
        cv_check(dut_con.engine.state==0,"host reset leaves engine idle");
        cv_expect(16'h140,0);
        cv_start();cv_frame(0);cv_frame(1);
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
    // Sweep the USB command phase across bank release. The mover can defer
    // an idle RX probe, so sending at GAP itself is too late on this board.
    begin
        bit all_stopped;
        all_stopped=0;
        begin: stop_phase_search
            for(integer phase=0;phase<48;phase++) begin
                cv_start();cv_frame(0);cv_frame(1);
                u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_wr());
                u_ft600q.send_word(16'h140);
                wait(dut_con.cmd_dec.word_idx==3);
                wait(dut_con.engine.tick_cnt==1020 && dut_con.engine.state==dut_con.engine.S_TICK_REQ);
                u_ft600q.set_txe_backpressure(1);
                repeat(phase*4) @(posedge dut_con.clk_48m);
                u_ft600q.send_word(0);
                wait(!dut_con.any_run);
                $display("STOP phase=%0d engine=%0d tick=%0d links=%0d,%0d,%0d,%0d",phase,dut_con.engine.state,dut_con.engine.tick_cnt,cv_link_state[0],cv_link_state[1],cv_link_state[2],cv_link_state[3]);
                u_ft600q.set_txe_backpressure(0);
                cv_response(flags_wr(),16'h140,d);
                all_stopped=1;
                for(integer ch=0;ch<4;ch++) all_stopped &= cv_gap_stops[ch]>0;
                cv_reset(0);
                if(all_stopped) disable stop_phase_search;
            end
        end
        cv_check(all_stopped,"USB stop interrupts release-bank command on every leg");
        cv_start();cv_frame(0);cv_frame(1);cv_reset(0);
    end
endtask

// Replace only the external MISO wire. Fault injection never drives DUT state.
task automatic cv_wire_word(input integer ch,input [15:0] word_value,input bit bad_parity);
    @(negedge dut_con.clk_48m);link_driver_data[ch]=1;
    for(integer bitn=15;bitn>=0;bitn--) begin
        @(negedge dut_con.clk_48m);link_driver_data[ch]=word_value[bitn];
    end
    @(negedge dut_con.clk_48m);link_driver_data[ch]=(^word_value)^bad_parity;
    @(negedge dut_con.clk_48m);link_driver_data[ch]=0;
    repeat(3) @(negedge dut_con.clk_48m);
endtask

task automatic cv_wire_group(input [3:0] mask,input [15:0] word_value,input bit bad_parity);
    @(negedge dut_con.clk_48m);link_driver_data=mask;
    for(integer bitn=15;bitn>=0;bitn--) begin
        @(negedge dut_con.clk_48m);link_driver_data=word_value[bitn] ? mask:0;
    end
    @(negedge dut_con.clk_48m);link_driver_data=((^word_value)^bad_parity) ? mask:0;
    @(negedge dut_con.clk_48m);link_driver_data=0;
    repeat(3) @(negedge dut_con.clk_48m);
endtask

task automatic cv_links();
    integer before_events,before_headers,before_resync;
    bit flagged,other_clean;
    for(integer invalid=0;invalid<2;invalid++) begin
        cv_reset(0);link_driver_enable=15;cv_start();wait(&cv_link_wait);
        before_events=cv_events[0];
        cv_wire_group(15,invalid ? 16'h1111 : 16'h5ad6,!invalid);
        cv_check(cv_events[0]>before_events && dut_con.ch_buf_empty==15,
                 "bad first header is rejected before a bank can be published");
    end
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
    for(integer ch=0;ch<4;ch++) begin
        cv_tail_write(ch,8'haa,0);
        cv_frame(0);cv_frame(0);cv_frame(1);
    end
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
    cv_check(cv_fault_bits[4] && cv_parity_count>=8,"USB parity summary accounts for injected errors");
    cv_check(dut_con.ch_buf_ovf==0,"pull grant prevents FIFO overflow");
    // A faulty source may ignore grants. Emulate the MISO endpoints from
    // the epoch start, avoiding an unrelated mid-bit clock-cut experiment.
    for(integer ch=0;ch<4;ch++) begin
        reg [15:0] status;
        cv_reset(0);link_driver_enable=15;link_driver_data=0;cv_start();
        for(integer source=0;source<4;source++) begin
            wait(cv_link_state[source]==1);cv_wire_word(source,16'h5ad6,0);
        end
        for(integer n=0;n<6;n++) begin
            wait(cv_link_state[ch]==1);cv_wire_word(ch,16'(n),0);
        end
        cv_check(dut_con.ch_buf_ovf[ch],"grant-violating source produces sticky overflow");
        cv_read(16'h101+16*ch,status);
        cv_check(status[7],"overflow is visible through the leg status register");
        cv_write(16'h140,0);link_driver_enable=0;cv_start();cv_frame(0);cv_frame(1);
    end
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
    // Defer fault reporting with a partial host command, then inject >16
    // actual parity faults. Verify saturation and recovery over USB.
    u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_rd());
    wait(dut_con.cmd_dec.word_idx==2);
    link_clock_stop=15;link_silent=15;link_driver_enable=15;link_driver_data=0;
    for(integer n=0;n<20;n++) begin
        reg [3:0] mask;
        mask=n[0] ? 15:3;
        wait((cv_link_wait&mask)==mask);cv_wire_group(mask,16'h5ad6,1);
    end
    begin
        reg [15:0] d;
        integer before_count;
        before_count=cv_parity_count;
        u_ft600q.send_word(6);u_ft600q.send_word(0);cv_response(flags_rd(),6,d);
        cv_read(6,d);cv_check(cv_parity_count-before_count>=16,"deferred parity count saturates and is delivered");
    end
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
    // Spurious start/parity after a complete tail bank: sweep pin-fault phase
    // against the consolidator's bank release, while keeping payload intact.
    begin
        bit all_release_states;
        all_release_states=0;
        begin: release_phase_search
            for(integer phase=0;phase<64;phase++) begin
                $display("SCENARIO: release fault phase %0d masks=%b/%b/%b/%b",phase,cv_release_states[0],cv_release_states[1],cv_release_states[2],cv_release_states[3]);
                wait(dut_con.engine.state==dut_con.engine.S_DATA_WR && dut_con.engine.tick_cnt==100);
                u_ft600q.set_txe_drain_limit(20,1);
                wait(dut_con.engine.state==dut_con.engine.S_CRC_WR && dut_con.engine.crc_ready &&
                     !dut_con.telem_tx_ready && !dut_con.engine.discard_frame);
                // Exercise both a replenishing USB credit and a held TXE.
                // Hard stall settles the crossing before the later phases.
                if(phase>=16) begin
                    u_ft600q.set_txe_backpressure(1);
                    repeat(16) @(negedge dut_con.clk_48m);
                    cv_check(dut_con.engine.state==dut_con.engine.S_CRC_WR && !dut_con.telem_tx_ready,
                             "CRC boundary held for phase-controlled fault");
                end
                @(negedge dut_con.clk_48m);link_driver_enable=15;link_driver_data=15;
                // Arm the boundary observer before the delay: rate limiting
                // alone can release a word (and the frame) during that delay.
                fork
                    begin
                        wait(dut_con.engine.state==dut_con.engine.S_GAP);
                        repeat(2) @(negedge dut_con.clk_48m);
                        link_driver_data=0;link_driver_enable=0;
                    end
                    begin
                        repeat(phase<16 ? phase : phase-16) @(negedge dut_con.clk_48m);
                        u_ft600q.set_txe_drain_limit(0,2048);
                        u_ft600q.set_txe_backpressure(0);
                    end
                join
                cv_frame(0);
                all_release_states=1;
                for(integer ch=0;ch<4;ch++) all_release_states &= (cv_release_states[ch]&6'b101100)==6'b101100;
                cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
                if(all_release_states) disable release_phase_search;
            end
        end
        cv_check(all_release_states,$sformatf("bank release recovers each reachable wire-fault receiver phase on all legs: %b %b %b %b",cv_release_states[0],cv_release_states[1],cv_release_states[2],cv_release_states[3]));
    end
endtask

task automatic cv_fragment_word(input [15:0] value,input integer split);
    if(split==0) u_ft600q.send_word(value);
    else begin
        u_ft600q.send_beat({8'he7,value[7:0]},1);
        u_ft600q.send_beat(16'h55aa,0);
        u_ft600q.send_beat({value[15:8],8'hd3},2);
    end
endtask
task automatic cv_usb_pressure();
    reg [15:0] d;
    integer stalls_before;
    // Empty byte lanes and non-magic idle words are not a command.
    cv_write(4,16'hca5e);
    u_ft600q.send_beat(16'h55aa,0);
    u_ft600q.send_word(16'h0000);u_ft600q.send_word(16'hffff);
    u_ft600q.send_word(16'h0004);u_ft600q.send_word(16'h1234);
    cv_expect(4,16'hca5e);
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
    u_ft600q.send_beat(16'hee55,1);#1000;cv_reset(0);cv_expect(6,0);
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
    cv_reset(0);cv_expect(16'h58,0);
    // Control replies bypass telemetry's almost-full reservation. Fill the
    // actual TX FIFO with legal commands while the host refuses all reads.
    u_ft600q.set_txe_backpressure(1);
    for(integer i=0;i<540;i++) begin
        while(u_ft600q.rx_count()>=248) @(negedge usb_fifo_clk);
        u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),4,16'h9000+i);
        // Host refill can arrive between USB clocks while RXF_N is high.
        #100;
    end
    #100000;
    cv_check(dut_con.cdc_tx_full,"legal replies fill the production TX FIFO");
    cv_check(!dut_con.ctrl_tx_ready,"full response FIFO stalls the command writer");
    #10000;
    u_ft600q.set_txe_backpressure(0);
    for(integer i=0;i<540;i++) begin
        cv_response(flags_wr(),4,d);
        cv_check(d==16'h9000+i,"full FIFO preserves every command reply exactly once");
    end
    cv_expect(4,16'h921b);
    cv_check(!dut_con.cdc_tx_full,"full response FIFO drains and recovers");
endtask

task automatic cv_fault_overlap();
    reg [15:0] d;
    integer faults_before;
    cv_fault_command_boundary();
    // A partial command delays fault dispatch; low pin returns high before ACK.
    u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_rd());
    wait(dut_con.cmd_dec.word_idx==2);
    faultn_tb=0;#1000;faultn_tb=1;#1000;
    cv_check(dut_con.fault_latch,"short isolator fault latched");
    u_ft600q.set_txe_backpressure(1);
    u_ft600q.send_word(6);u_ft600q.send_word(0);#10000;
    cv_check(!dut_con.fault_latch,"queued fault snapshot clears inactive latch");
    u_ft600q.set_txe_backpressure(0);cv_response(flags_rd(),6,d);cv_expect(6,0);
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
    cv_response(flags_wr(),16'h31,d);cv_expect(6,0);
    cv_check((cv_fault_bits&16'h09)==16'h09,"overlapping system/rejection events preserved");
    for(integer bite=0;bite<2;bite++) begin
        cv_fault_bits=0;
        cv_write(16'h52,1);
        cv_waiting_deadline=1;
        @(negedge usb_reset_n);#100;
        cv_waiting_deadline=0;
        cv_check(dut_con.ch_run==0,"watchdog stops acquisition");
        // Host reconnect abandons its old transfer, not the sticky reset cause.
        u_ft600q.rx_wr_ptr=0;u_ft600q.rx_rd_ptr=0;
        u_ft600q.ctrl_wr_ptr=0;u_ft600q.ctrl_rd_ptr=0;
        u_ft600q.telem_wr_ptr=0;u_ft600q.telem_rd_ptr=0;u_ft600q.tx_rd_ptr=0;
        @(posedge usb_reset_n);wait(dut_con.rst_n);#2000;
        cv_expect(6,0);cv_check(cv_fault_bits[2],"watchdog cause survives its reset");
        cv_check(dut_con.wd_rst_clr_tog==!bite[0],"watchdog ACK toggle exercises both directions");
        #1000;cv_check(!dut_con.wd_rst_occurred,"watchdog cause acknowledged across CDC");
    end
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
    @(negedge dut_con.clk_48m);dut_con.frame_ctr.frame_cnt=29'h1fffff80;
    cv_frame(0);cv_frame(1);cv_frame(1);
    cv_check(u_ft600q.v3_count_hi[12:4]==9'h1ff,"high timestamp bits survive the complete frame and CRC");
    cv_write(16'h57,1);cv_frame(0);cv_frame(1);cv_frame(1);
    cv_check(u_ft600q.v3_count_hi==0,"counter reset clears high timestamp bits on the wire");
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
