// Physical FAULTN injection; no DUT state forcing or shortened watchdog.
task automatic cv_fault_stop_option();
    reg [15:0] d;
    integer before_frames;
    cv_write(2,15);
    faultn_tb=0;repeat(8) @(posedge dut_con.clk_48m);#1;
    cv_write(16'h140,15);
`ifdef CONSOLIDATOR_STOP_ON_ISOLATOR_FAULT
    cv_expect(16'h140,0);
    cv_check(!dut_con.any_run,"held fault prevents starting idle acquisition");
`else
    cv_expect(16'h140,15);
`endif
    cv_expect(2,15);
    cv_read(16'h58,d);cv_check(d[1:0]==3,"fault report remains available");
    faultn_tb=1;repeat(8) @(posedge dut_con.clk_48m);#1;
`ifdef CONSOLIDATOR_STOP_ON_ISOLATOR_FAULT
    cv_expect(16'h140,0);
`endif
    cv_reset(0);
    // A fault may arrive while an ordinary tail command is in flight.
    cv_write(2,1);cv_write(16'h30,16'haa00);
    u_ft600q.send_command_frame(CMD_MAGIC,flags_wr(),16'h31,16'h68);
    wait(dut_con.cfg_ctrl.state==1);faultn_tb=0;
    cv_response(flags_wr(),16'h31,d);#80000;
    cv_read(16'h35,d);cv_check(d[15:8]==8'h55,"fault does not abort an admitted config command");
    cv_reset(0);
    for(integer phase=1;phase<=6;phase++) begin
        cv_start();cv_frame(0);cv_frame(1);
        wait(dut_con.engine.state==phase && (phase!=1 || dut_con.engine.hdr_idx!=0));
        @(negedge dut_con.clk_48m);faultn_tb=0;
        repeat(8) @(posedge dut_con.clk_48m);#1;
`ifdef CONSOLIDATOR_STOP_ON_ISOLATOR_FAULT
        cv_check(dut_con.ch_run==0,"synchronized fault clears all RUN bits");
        cv_write(16'h140,15);cv_expect(16'h140,0);
        cv_check(dut_con.engine.state==0,"committed frame finishes before stop reply");
        while(u_ft600q.telem_frames_pending()>0) cv_frame(0);
        faultn_tb=1;repeat(8) @(posedge dut_con.clk_48m);#1;
        cv_expect(16'h140,0);
        cv_write(16'h140,15);cv_frame(0);cv_frame(0);cv_frame(1);
`else
        cv_check(dut_con.ch_run==15,"release default keeps acquisition running on fault");
        cv_frame(0);cv_frame(1);
        faultn_tb=1;
`endif
        cv_reset(0);
    end
`ifdef CONSOLIDATOR_STOP_ON_ISOLATOR_FAULT
    // Stage a restart before the fault so fault dispatch cannot serialize it
    // behind the current frame. This is legal USB traffic, not a forced state.
    cv_start();cv_frame(0);cv_frame(1);
    u_ft600q.send_word(CMD_MAGIC);u_ft600q.send_word(flags_wr());
    u_ft600q.send_word(16'h140);wait(dut_con.cmd_dec.word_idx==3);
    wait(dut_con.engine.state==dut_con.engine.S_DATA_WR && dut_con.engine.tick_cnt==100);
    u_ft600q.set_txe_backpressure(1);
    faultn_tb=0;repeat(8) @(posedge dut_con.clk_48m);#1;
    cv_check(!dut_con.any_run,"fault stops while USB is blocked");
    faultn_tb=1;repeat(8) @(posedge dut_con.clk_48m);#1;
    cv_check(!dut_con.any_run,"fault release alone never restarts");
    u_ft600q.send_word(15);wait(dut_con.any_run);#1;
    cv_check(!dut_con.telem_start_w,"restart cannot reset a committed frame");
    u_ft600q.set_txe_backpressure(0);
    cv_response(flags_wr(),16'h140,d);
    cv_frame(0);cv_frame(0);cv_frame(1);
    cv_check(u_ft600q.overflow_drop_count==0,"fault/restart respects FT600 backpressure");
    cv_reset(0);
`endif
endtask
