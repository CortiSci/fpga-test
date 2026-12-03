// Frame-boundary regressions, included only by test_coverage.sv inside tb_top.
// Stimulus enters through USB commands, host backpressure and the MISO pins.
// Internal signals are observed to prove an overlap happened, never forced.
integer cv_since_tick=0,cv_tick_period=0;
integer cv_shed_refused=0,cv_header_stops=0,cv_reset_reads=0,cv_idle_divider_phase=0;
integer cv_packet_end_refused=0,cv_shed_held=0,cv_held_sent=0;
wire [11:0] cv_tx_level=dut_con.cdc_tx.storage.wr_occupancy;
always @(posedge usb_fifo_clk) if(dut_con.rst_n_66m)
    if(dut_con.usb_fifo.packet_last && !dut_con.usb_fifo.tx_prefetch_admissible && dut_con.usb_fifo.wr_launch_n)
        cv_packet_end_refused++;
reg [3:0] cv_full_replace=0;
wire [2:0] cv_queue_count[0:3];
// A reset restarts the divider, so only a tick-to-tick interval is a period.
bit cv_tick_seen=0;
always @(posedge dut_con.clk_48m) if(!dut_con.rst_n) cv_tick_seen<=0; else begin
    if(dut_con.tick_2k5_w) begin
        if(cv_tick_seen) cv_tick_period<=cv_since_tick;
        cv_tick_seen<=1;cv_since_tick<=1;
    end else cv_since_tick<=cv_since_tick+1;
    if(dut_con.engine.discard_frame && !dut_con.telem_tx_ready && !dut_con.engine.crc_valid) cv_shed_refused++;
    if(dut_con.engine.state==dut_con.engine.S_HDR && dut_con.engine.hdr_idx!=0 && !dut_con.any_run) cv_header_stops++;
    if(dut_con.sw_reset_pulse && dut_con.quad.tick_req) cv_reset_reads++;
    if(!dut_con.spi_cfg_m.active && dut_con.spi_cfg_m.pre_cnt==0 && dut_con.spi_cfg_m.sclk_pol) cv_idle_divider_phase++;
    if(dut_con.engine.state==dut_con.engine.S_HDR && dut_con.engine.hdr_idx==0 && dut_con.any_run &&
       dut_con.engine.header_admissible && dut_con.engine.discard_frame && !dut_con.cdc_tx_half_full) cv_shed_held++;
    // A shed frame never offers a word to the FIFO.
    if(dut_con.engine.discard_frame && dut_con.telem_tx_valid)
        $fatal(1,"shed frame offered a telemetry word");
end
integer cv_half_fall=0,cv_early_rise=0,cv_early_fall=0;
reg cv_half_q=0,cv_early_q=0;
always @(posedge dut_con.clk_48m) begin
    cv_half_q<=dut_con.cdc_tx_half_full;cv_early_q<=dut_con.ctrl_early;
    if(cv_half_q && !dut_con.cdc_tx_half_full) cv_half_fall<=cv_since_tick;
    if(!cv_early_q && dut_con.ctrl_early) cv_early_rise<=cv_since_tick;
    if(cv_early_q && !dut_con.ctrl_early) cv_early_fall<=cv_since_tick;
end
genvar cv_b;
generate for(cv_b=0;cv_b<4;cv_b++) begin: boundary_observe
    assign cv_queue_count[cv_b]=dut_con.quad.queue[cv_b].count;
    always @(posedge dut_con.clk_48m)
        if(dut_con.rst_n && dut_con.quad.wd_valid[cv_b] && dut_con.quad.queue[cv_b].count==4 &&
           dut_con.quad.queue[cv_b].pop) cv_full_replace[cv_b]=1;
end endgenerate

task automatic cv_leg_clean(input integer ch,input string why);
    reg [15:0] ph;
    ph=u_ft600q.v3_phase[ch];
    cv_check(ph[14:12]==0 && ph[9:0]==0,$sformatf("%s: LEG%0d status %h",why,ch+5,ph));
endtask

// Start acquisition with every tail unheard, then let ordinary replies fill
// the transmit FIFO while the host refuses reads. When the tails are heard
// again every frame must be shed whole: no header or payload word may be
// offered, and no reply is lost when the host returns.
task automatic cv_shed_at_header();
    reg [15:0] d;
    integer before_words;
    bit clean;
    cv_reset(0);cv_tails_ready();
    link_silent=15;
    cv_write(16'h140,15);
    u_ft600q.set_txe_backpressure(1);
    for(integer i=0;i<540;i++) begin
        while(u_ft600q.rx_count()>=248) @(negedge usb_fifo_clk);
        u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),4,16'ha000+i);
        #100;
    end
    #100000;
    cv_check(dut_con.cdc_tx_full && !dut_con.telem_tx_ready,"replies fill the FIFO before any frame starts");
    cv_check(dut_con.engine.state==dut_con.engine.S_HDR && cv_shed_refused==0,"engine waits for a first bank");
    before_words=u_ft600q.telem_wr_ptr;
    link_silent=0;
    cv_waiting_deadline=1;
    for(integer n=0;n<400 && cv_shed_refused==0;n++) #100000;
    cv_check(cv_shed_refused>0,"a frame header is reached with the FIFO refusing telemetry");
    #2_000_000;
    cv_waiting_deadline=0;
    cv_check(cv_shed_refused>1,"shedding continues while the host refuses reads");
    cv_check(u_ft600q.telem_wr_ptr==before_words,"no telemetry word leaves while frames are shed");
    u_ft600q.set_txe_backpressure(0);
    for(integer i=0;i<540;i++) begin
        cv_response(flags_wr(),4,d);
        cv_check(d==16'ha000+i,"queued replies survive shedding exactly once, in order");
        while(u_ft600q.telem_frames_pending()>2) cv_frame(0);
    end
    cv_expect(4,16'ha21b);
    while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
    // The links were released mid-word; allow bounded re-anchoring.
    clean=0;
    begin: shed_recovery
        for(integer frame=0;frame<8;frame++) begin
            cv_frame(0);
            clean=1;
            for(integer ch=0;ch<4;ch++) clean&=u_ft600q.v3_phase[ch][14:12]==0 && u_ft600q.v3_phase[ch][9:0]==0;
            if(clean) disable shed_recovery;
        end
    end
    cv_check(clean,"all legs deliver a clean frame after shedding ends");
    cv_frame(1);
    cv_reset(0);
endtask

// Stop acquisition between the first and last header word. The committed
// frame must finish with a valid CRC before the stop reply, and nothing
// partial may follow it.
task automatic cv_header_stop();
    reg [15:0] d;
    integer lead,measured,sent_at,before_hits;
    bit hit;
    lead=24;hit=0;
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
    begin: header_stop_search
        for(integer attempt=0;attempt<64;attempt++) begin
            before_hits=cv_header_stops;
            u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_wr());
            u_ft600q.send_word(16'h140);
            wait(dut_con.cmd_dec.word_idx==3);
            wait(dut_con.engine.state==dut_con.engine.S_GAP);
            wait(dut_con.engine.state==dut_con.engine.S_HDR && dut_con.engine.progress);
            wait(cv_since_tick==cv_tick_period-lead);
            sent_at=cv_since_tick;
            u_ft600q.send_word(0);
            wait(!dut_con.any_run);
            measured=cv_since_tick<sent_at ? cv_since_tick+cv_tick_period-sent_at : cv_since_tick-sent_at;
            cv_response(flags_wr(),16'h140,d);
            hit=cv_header_stops>before_hits;
            $display("STOP in header: attempt %0d lead %0d latency %0d hit %0d",attempt,lead,measured,hit);
            // Every word already captured belongs to a complete, valid frame.
            #200000;
            cv_check((u_ft600q.telem_wr_ptr-u_ft600q.telem_rd_ptr)%4105==0,"stop leaves only complete frames");
            while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
            cv_check(dut_con.engine.state==0,"engine idles after the committed frame");
            if(hit) disable header_stop_search;
            // Aim the register write three clocks after the tick, then dither.
            lead=measured-3+((attempt%5)-2);
            cv_write(16'h140,15);cv_frame(0);cv_frame(1);
        end
    end
    cv_check(hit,"stop lands between header words");
    cv_write(16'h140,15);cv_frame(0);cv_frame(1);
    cv_reset(0);
endtask

// A source that ignores the pull grant delivers a fifth word to a full queue
// on the same clock as the engine's read. The queue must accept it without
// loss or overflow, and the complete bank must stay ordered and valid.
task automatic cv_full_queue_replace();
    for(integer ch=0;ch<4;ch++) begin
        bit hit;
        hit=0;
        begin: replace_search
            for(integer attempt=0;attempt<32;attempt++) begin
                integer offset;
                // The read follows the tick by seven clocks; dither around it.
                offset=12+(attempt[0] ? (attempt+1)/2 : -(attempt/2));
                cv_reset(0);
                link_driver_enable=1<<ch;link_driver_data=0;
                cv_write(2,1<<ch);cv_write(16'h140,1<<ch);
                wait(cv_link_state[ch]==1);
                wait(cv_since_tick==64);
                cv_wire_word(ch,16'h5ad6,0);
                for(integer n=0;n<4;n++) cv_wire_word(ch,16'h4000+n,0);
                cv_check(cv_queue_count[ch]==4 && !dut_con.ch_buf_ovf[ch],"four words wait for the frame tick");
                wait(cv_since_tick==cv_tick_period-offset);
                cv_wire_word(ch,16'h4004,0);
                hit=cv_full_replace[ch];
                $display("FULL queue LEG%0d offset %0d hit %0d overflow %0d",ch+5,offset,hit,dut_con.ch_buf_ovf[ch]);
                if(hit) begin
                    cv_check(!dut_con.ch_buf_ovf[ch],"arrival at a full queue with a read is not an overflow");
                    for(integer n=5;n<1024;n++) begin
                        wait(cv_queue_count[ch]<2);
                        cv_wire_word(ch,16'h4000+n,0);
                    end
                    cv_frame(0);
                    cv_leg_clean(ch,"replaced-at-full bank is valid");
                    cv_check(u_ft600q.v3_data[ch]==16'h4000 && u_ft600q.v3_data[4*1023+ch]==16'h43ff,
                             "bank carries every driven word");
                    cv_check(!dut_con.ch_buf_ovf[ch],"no overflow across the bank");
                    disable replace_search;
                end
            end
        end
        cv_check(hit,$sformatf("LEG%0d full-queue arrival coincides with a read",ch+5));
        cv_write(16'h140,0);
        link_driver_enable=0;link_driver_data=0;
    end
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);cv_reset(0);
endtask

// Change the read divider while a write shares the running leg's stream clock.
// The divided clock is unused by that write: the command must still complete,
// telemetry must recover as after any write, and a later divided read must work.
task automatic cv_divider_during_write();
    reg [15:0] d;
    integer prior_hits;
    bit hit;
    hit=0;
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
    begin: divider_search
        for(integer attempt=0;attempt<96;attempt++) begin
            integer old_divider,new_divider,gap;
            old_divider=1+(attempt%3);new_divider=(attempt/3)%2 ? 2:0;gap=attempt/6;
            cv_write(16'h60,old_divider);
            cv_write(16'h30,16'haa00);cv_write(16'h32,0);cv_write(16'h33,0);
            while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
            prior_hits=cv_idle_divider_phase;
            wait(dut_con.engine.state==dut_con.engine.S_GAP);
            u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),16'h31,16'hac);
            repeat(8+gap) @(posedge dut_con.clk_48m);
            u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),16'h60,new_divider);
            cv_response(flags_wr(),16'h31,d);cv_response(flags_wr(),16'h60,d);
            cv_check(d==new_divider,"divider write echo");
            hit=cv_idle_divider_phase>prior_hits;
            $display("DIVIDER during write: %0d to %0d gap %0d hit %0d",old_divider,new_divider,gap,hit);
            cv_read(16'h31,d);cv_check(!d[3],"shared-clock write completes across the divider change");
            cv_frame(0);cv_frame(0);cv_frame(1);
            if(hit) disable divider_search;
        end
    end
    cv_check(hit,"divider changes inside a shared-clock write");
    cv_write(16'h140,0);
    while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
    for(integer rate=0;rate<3;rate++) begin
        cv_write(16'h60,rate==0 ? 0 : rate==1 ? 1 : 63);
        cv_write(16'h30,16'haa00);cv_write(16'h31,16'h68);#80000;
        cv_read(16'h35,d);cv_check(d[15:8]==8'h55,"divided read works after the divider change");
    end
    cv_write(16'h60,0);
    cv_reset(0);
endtask

// Soft reset during a frame, on the clock of an engine read. The frame is cut
// short by design; the reply must follow intact, nothing partial may trail it,
// and cycling RUN must restore clean frames.
task automatic cv_soft_reset_mid_frame();
    reg [15:0] d;
    integer prior_hits,words;
    bit hit;
    hit=0;
    begin: reset_search
        for(integer attempt=0;attempt<24;attempt++) begin
            cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
            prior_hits=cv_reset_reads;
            u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_wr());u_ft600q.send_word(0);
            wait(dut_con.cmd_dec.word_idx==3);
            wait(dut_con.engine.state==dut_con.engine.S_DATA_WR && dut_con.engine.tick_cnt==500);
            repeat(attempt) @(posedge dut_con.clk_48m);
            u_ft600q.send_word(1);
            wait(dut_con.sw_reset_pulse);
            #200000;
            hit=cv_reset_reads>prior_hits;
            words=u_ft600q.tx_wr_ptr;
            $display("SOFT reset in frame: attempt %0d hit %0d run=%b engine=%0d",attempt,hit,dut_con.ch_run,dut_con.engine.state);
            cv_check(dut_con.engine.state==0,"soft reset idles the engine");
            cv_check(u_ft600q.tx_capture[(words-4)%u_ft600q.CAPN]==16'h55aa &&
                     u_ft600q.tx_capture[(words-3)%u_ft600q.CAPN]==flags_wr() &&
                     u_ft600q.tx_capture[(words-2)%u_ft600q.CAPN]==0 &&
                     u_ft600q.tx_capture[(words-1)%u_ft600q.CAPN]==1,
                     "reply follows the cut frame intact");
            #1_000_000;
            cv_check(u_ft600q.tx_wr_ptr==words,"nothing trails the soft-reset reply");
            // The host discards the cut frame and realigns on the next tag.
            u_ft600q.tx_frame_pos=0;
            u_ft600q.ctrl_wr_ptr=0;u_ft600q.ctrl_rd_ptr=0;
            u_ft600q.telem_wr_ptr=0;u_ft600q.telem_rd_ptr=0;u_ft600q.tx_rd_ptr=0;
            cv_write(16'h140,0);cv_write(16'h140,15);
            cv_frame(0);cv_frame(0);cv_frame(1);
            if(hit) disable reset_search;
        end
    end
    cv_check(hit,"soft reset coincides with an engine read");
    cv_reset(0);
endtask

// The host refuses the last word of a 256-word USB packet while less than a
// further packet is queued. The refused word must be retried, not skipped or
// repeated: every following frame stays CRC-valid and ordered.
task automatic cv_packet_end_refusal();
    integer prior_hits;
    bit hit;
    hit=0;
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
    begin: packet_search
        for(integer attempt=0;attempt<64;attempt++) begin
            prior_hits=cv_packet_end_refused;
            while(u_ft600q.telem_frames_pending()>0) cv_frame(1);
            wait(dut_con.usb_fifo.packet_words==255-(attempt%8) && !dut_con.usb_fifo.wr_launch_n);
            u_ft600q.set_txe_backpressure(1);
            repeat(3+attempt/8) @(posedge usb_fifo_clk);
            u_ft600q.set_txe_backpressure(0);
            cv_frame(1);cv_frame(1);
            hit=cv_packet_end_refused>prior_hits;
            if(hit) begin
                $display("PACKET end refused: word %0d held %0d",255-(attempt%8),3+attempt/8);
                disable packet_search;
            end
        end
    end
    cv_check(hit,"host refuses the final word of a packet with no further packet queued");
    cv_frame(1);
    cv_check(u_ft600q.overflow_drop_count==0,"no USB write is offered while refused");
    cv_reset(0);
endtask

// Rest the transmit FIFO at its shed threshold while the host refuses reads,
// then let it dip below on the clock after a frame header was refused by a
// reply in progress. The shed decision already taken must stand: the frame
// is dropped whole, and replies and later frames are intact.
task automatic cv_held_reply();
    u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),4,16'hc000+cv_held_sent);cv_held_sent++;
    wait(dut_con.cmd_dec.state==dut_con.cmd_dec.ST_TX_SEND);
    wait(dut_con.cmd_dec.state==dut_con.cmd_dec.ST_RX);
    repeat(4) @(posedge dut_con.clk_48m);
endtask
// Refuse reads late in a frame so that it ends just above the threshold,
// then trim. Every following frame is shed while the host stays away.
task automatic cv_rest_at_threshold();
    while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
    wait(dut_con.engine.state==dut_con.engine.S_TICK_REQ && dut_con.engine.tick_cnt>512 &&
         cv_tx_level+4*(1024-dut_con.engine.tick_cnt)+6<=620);
    u_ft600q.set_txe_backpressure(1);
    wait(dut_con.engine.state==dut_con.engine.S_GAP);
    cv_check(cv_tx_level>=512 && !dut_con.cdc_tx_almost_full,"refused frame ends above the shed threshold");
    wait(cv_since_tick==1000);
    cv_check(dut_con.engine.discard_frame,"next frame is shed");
    u_ft600q.set_txe_backpressure(0);
    wait(cv_tx_level<=516);
    u_ft600q.set_txe_backpressure(1);
    repeat(64) @(posedge dut_con.clk_48m);
endtask
task automatic cv_shed_decision_held();
    reg [15:0] d;
    integer prior_hits,excess;
    bit hit;
    hit=0;cv_held_sent=0;
    cv_reset(0);cv_start();cv_frame(0);cv_frame(1);
    cv_rest_at_threshold();
    begin
        // No disable here: the loop body forks.
        for(integer attempt=0;attempt<80 && !hit;attempt++) begin
            integer command_lead,release_lead;
            // Top up with an ordinary reply; a level below the threshold at a
            // tick commits a frame instead of shedding it.
            // Simulators differ in how far a brief release drains: settle the
            // level between frames until it rests just above the threshold.
            for(integer settle=0;settle<8;settle++) begin
                while(cv_tx_level<512) cv_held_reply();
                if(cv_tx_level>=520) begin
                    u_ft600q.set_txe_backpressure(0);
                    wait(cv_tx_level<=516);
                    u_ft600q.set_txe_backpressure(1);
                    repeat(64) @(posedge dut_con.clk_48m);
                end
                wait(dut_con.engine.state==dut_con.engine.S_GAP);
                wait(dut_con.cmd_dec.state==dut_con.cmd_dec.ST_RX && dut_con.engine.state==dut_con.engine.S_HDR);
                if(cv_tx_level>=512 && cv_tx_level<520 && cv_since_tick<cv_tick_period-100) break;
                $display("SHED settle: level %0d since %0d",cv_tx_level,cv_since_tick);
                wait(cv_since_tick==1000);
            end
            cv_check(cv_tx_level>=512 && cv_tx_level<520 && cv_since_tick<cv_tick_period-100,
                     $sformatf("FIFO rests at the shed threshold before the tick: level %0d since %0d",cv_tx_level,cv_since_tick));
            // The reply must own the boundary at the tick; the level must
            // fall one clock later. Each queued word above the threshold
            // delays the fall by one USB clock.
            excess=cv_tx_level-512;
            command_lead=8+attempt[0];
            release_lead=5+(attempt[1] ? (attempt/4+1) : -(attempt/4))%6+(5*excess+2)/4;
            prior_hits=cv_shed_held;
            u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_wr());u_ft600q.send_word(4);
            wait(dut_con.cmd_dec.word_idx==3);
            fork
                begin
                    wait(cv_since_tick==cv_tick_period-command_lead);
                    u_ft600q.send_word(16'hc000+cv_held_sent);cv_held_sent++;
                end
                begin
                    wait(cv_since_tick==cv_tick_period-release_lead);
                    u_ft600q.set_txe_backpressure(0);
                    wait(cv_tx_level<512);
                    u_ft600q.set_txe_backpressure(1);
                end
            join
            wait(cv_since_tick==64);
            hit=cv_shed_held>prior_hits;
            $display("SHED held: excess %0d command lead %0d release lead %0d hit %0d discard %0d half fell %0d reply %0d..%0d",
                     excess,command_lead,release_lead,hit,dut_con.engine.discard_frame,cv_half_fall,cv_early_rise,cv_early_fall);
            if(hit) cv_check(dut_con.engine.discard_frame,"shed decision stands after the level dips");
            else if(!dut_con.engine.discard_frame) begin
                // The level fell before the tick: this frame was committed.
                // Let the host take it, then rest at the threshold again.
                u_ft600q.set_txe_backpressure(0);
                wait(dut_con.engine.state==dut_con.engine.S_GAP);
                cv_rest_at_threshold();
            end
        end
    end
    cv_check(hit,"FIFO dips below the shed threshold one clock after a refused header");
    wait(dut_con.engine.state==dut_con.engine.S_GAP);
    u_ft600q.set_txe_backpressure(0);
    for(integer i=0;i<cv_held_sent;i++) begin
        cv_response(flags_wr(),4,d);
        cv_check(d==16'hc000+i,"replies around shed frames arrive exactly once, in order");
        while(u_ft600q.telem_frames_pending()>2) cv_frame(0);
    end
    while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
    cv_frame(0);cv_frame(1);
    cv_reset(0);
endtask

task automatic cv_frame_boundaries();
    cv_shed_at_header();
    cv_header_stop();
    cv_full_queue_replace();
    cv_divider_during_write();
    cv_soft_reset_mid_frame();
    cv_packet_end_refusal();
    cv_shed_decision_held();
endtask
