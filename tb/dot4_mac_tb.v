// dot4_mac_tb.v - self-checking testbench for dot4_mac
//
// Each channel is fed identifiable frames (id = ch*32 + sequence).  A simple
// 64-bit integer reference, entirely separate from the DUT multiplier,
// accumulates each frame as its items are accepted and predicts the saturated
// result and the saturation flag per frame.  A per-channel checker compares
// every result handshake against that reference.  Cancel is predicted from
// stimulus knowledge (unconfirmed vs confirmed frame).
//
// Tests
//   T1 short frames, frame-boundary adjacency between channels
//   T2 upper and lower saturation
//   T3 cancel of an unconfirmed frame (ack, no result, counter) and cancel of
//      a confirmed result (ignored, result still readable)
//   T4 a stalled output on one channel must not stop the MAC for the others;
//      healthy-channel throughput is measured separately
//   T5 continuous shortest (single-item) frames
//   T6 interleaved long frames
//   T7 randomized traffic with backpressure, stalls and saturation
//   T8 randomized cancels of the frame still being accepted
`timescale 1ns / 1ps
`default_nettype none

module dot4_mac_tb;

  localparam integer NCH     = 4;
  localparam integer IN_W    = 16;
  localparam integer OUT_W   = 24;
  localparam integer FRAME_W = 12;   // 1024 ids per channel: no reuse in a test
  localparam integer CNT_W   = 16;
  localparam integer Q_DEPTH = 8;
  localparam integer R_DEPTH = 2;
  localparam integer MAXF    = 512;         // max frames tracked per channel
  localparam integer MAXV    =  (1 <<< (OUT_W-1)) - 1;
  localparam integer MINV    = -(1 <<< (OUT_W-1));

  reg clk, rstn;
  reg  [NCH-1:0]          in_valid;
  wire [NCH-1:0]          in_ready;
  reg  [NCH*IN_W-1:0]     in_a, in_b;
  reg  [NCH*FRAME_W-1:0]  in_tag;
  reg  [NCH-1:0]          in_last;
  reg  [NCH-1:0]          out_ready;
  wire [NCH-1:0]          out_valid;
  wire [NCH*OUT_W-1:0]    out_data;
  wire [NCH*FRAME_W-1:0]  out_frame;
  wire [NCH-1:0]          out_sat;
  reg  [NCH-1:0]          cancel;
  reg  [NCH*FRAME_W-1:0]  cancel_frame;
  wire [NCH-1:0]          cancel_ack, cancel_ignored;
  wire [NCH*CNT_W-1:0]    completed_cnt, cancelled_cnt;
  wire [NCH-1:0]          sat_sticky;

  dot4_mac #(
    .NCH(NCH), .IN_W(IN_W), .OUT_W(OUT_W), .FRAME_W(FRAME_W),
    .CNT_W(CNT_W), .Q_DEPTH(Q_DEPTH), .R_DEPTH(R_DEPTH)
  ) dut (
    .clk(clk), .rstn(rstn),
    .in_valid(in_valid), .in_ready(in_ready),
    .in_a(in_a), .in_b(in_b), .in_frame(in_tag), .in_last(in_last),
    .out_ready(out_ready), .out_valid(out_valid),
    .out_data(out_data), .out_frame(out_frame), .out_sat(out_sat),
    .cancel(cancel), .cancel_frame(cancel_frame),
    .cancel_ack(cancel_ack),
    .cancel_ignored(cancel_ignored),
    .completed_cnt(completed_cnt), .cancelled_cnt(cancelled_cnt),
    .sat_sticky(sat_sticky)
  );

  initial clk = 1'b0;
  always #5 clk = ~clk;

  // ------------------------------------------------------------ scoreboard
  integer exp_sum   [0:NCH-1][0:MAXF-1];
  integer exp_id    [0:NCH-1][0:MAXF-1];
  integer exp_sat   [0:NCH-1][0:MAXF-1];
  integer exp_head  [0:NCH-1];
  integer exp_tail  [0:NCH-1];
  integer exp_done  [0:NCH-1];       // frames whose last item was accepted
  integer got_cnt   [0:NCH-1];       // result handshakes seen
  integer canc_ok   [0:NCH-1];       // effective cancels expected
  integer sat_seen  [0:NCH-1];

  reg signed [63:0] ref_acc [0:NCH-1];
  reg [FRAME_W-1:0] ref_id  [0:NCH-1];
  reg               ref_open[0:NCH-1];

  // frames revoked by cancel; their remaining accepted items are dropped
  reg [FRAME_W-1:0] canc_list[0:NCH-1][0:15];
  integer           canc_n  [0:NCH-1];

  integer errors = 0;
  integer checks = 0;

  task automatic fail(input [1023:0] msg);
    begin
      errors = errors + 1;
      $display("[%0t] FAIL: %0s", $time, msg);
    end
  endtask

  task automatic chk_int(input [255:0] what, input integer got, input integer want);
    begin
      checks = checks + 1;
      if (got !== want) begin
        errors = errors + 1;
        $display("[%0t] FAIL: %0s got %0d want %0d", $time, what, got, want);
      end
    end
  endtask

  task automatic ref_push(input integer ch, input [FRAME_W-1:0] id);
    begin
      exp_id [ch][exp_tail[ch]] = id;
      exp_sat[ch][exp_tail[ch]] = 0;
      if (ref_acc[ch] > MAXV) begin
        exp_sum[ch][exp_tail[ch]] = MAXV;
        exp_sat[ch][exp_tail[ch]] = 1;
      end else if (ref_acc[ch] < MINV) begin
        exp_sum[ch][exp_tail[ch]] = MINV;
        exp_sat[ch][exp_tail[ch]] = 1;
      end else begin
        exp_sum[ch][exp_tail[ch]] = ref_acc[ch];
      end
      exp_tail[ch] = exp_tail[ch] + 1;
      exp_done[ch] = exp_done[ch] + 1;
    end
  endtask

  function automatic is_cancelled(input integer ch, input [FRAME_W-1:0] id);
    integer j;
    reg hit;
    begin
      hit = 1'b0;
      for (j = 0; j < canc_n[ch]; j = j + 1)
        if (canc_list[ch][j] == id) hit = 1'b1;
      is_cancelled = hit;
    end
  endfunction

  task automatic forget_cancelled(input integer ch, input [FRAME_W-1:0] id);
    integer j, k;
    begin
      for (j = 0; j < canc_n[ch]; j = j + 1)
        if (canc_list[ch][j] == id) begin
          for (k = j; k < canc_n[ch] - 1; k = k + 1)
            canc_list[ch][k] = canc_list[ch][k+1];
          canc_n[ch] = canc_n[ch] - 1;
        end
    end
  endtask

  // Reference update: called when the DUT accepts an item.
  task automatic ref_accept(input integer ch, input signed [15:0] a,
                            input signed [15:0] b, input [FRAME_W-1:0] id,
                            input last);
    begin
      if (is_cancelled(ch, id)) begin
        // revoked frame: the DUT discards these items; drop them here too
        if (last) begin
          forget_cancelled(ch, id);
          ref_open[ch] = 1'b0;
          ref_acc[ch]  = 0;
          sub_acc[ch] = sub_acc[ch] + 1;
          acc_cnt[ch] = 0;
        end
      end else if (ref_open[ch] && ref_id[ch] != id) begin
        fail("frame interleaved on one channel");
      end else begin
        if (!ref_open[ch]) ref_acc[ch] = 0;
        ref_acc[ch] = ref_acc[ch] + $signed(a) * $signed(b);
        ref_id[ch]  = id;
        acc_cnt[ch] = acc_cnt[ch] + 1;
        if (last) begin
          ref_open[ch] = 1'b0;
          ref_push(ch, id);
          sub_acc[ch] = sub_acc[ch] + 1;
          acc_cnt[ch] = 0;
        end else begin
          ref_open[ch] = 1'b1;
        end
      end
    end
  endtask

  // Record a cancel the DUT is expected to honour for frame id on ch:
  // drop any already-computed expected result and blacklist the frame so its
  // remaining accepted items do not reach the reference.
  task automatic expect_cancel(input integer ch, input [FRAME_W-1:0] id);
    integer j, k;
    begin
      for (j = exp_head[ch]; j < exp_tail[ch]; j = j + 1)
        if (exp_id[ch][j] == id) begin
          for (k = j; k < exp_tail[ch] - 1; k = k + 1) begin
            exp_id[ch][k]  = exp_id[ch][k+1];
            exp_sum[ch][k] = exp_sum[ch][k+1];
            exp_sat[ch][k] = exp_sat[ch][k+1];
          end
          exp_tail[ch] = exp_tail[ch] - 1;
          exp_done[ch] = exp_done[ch] - 1;
        end
      canc_list[ch][canc_n[ch]] = id;
      canc_n[ch] = canc_n[ch] + 1;
      if (ref_open[ch] && ref_id[ch] == id) ref_acc[ch] = 0;
    end
  endtask

  // ------------------------------------------------------- stimulus queues
  localparam integer MAXI = 512;
  integer   st_n   [0:NCH-1];
  integer   st_ptr [0:NCH-1];
  reg [15:0] st_a  [0:NCH-1][0:MAXI-1];
  reg [15:0] st_b  [0:NCH-1][0:MAXI-1];
  reg [FRAME_W-1:0] st_f [0:NCH-1][0:MAXI-1];
  reg        st_l  [0:NCH-1][0:MAXI-1];

  integer   fseq   [0:NCH-1];
  integer   cur_fid[0:NCH-1];
  reg [FRAME_W-1:0] sub_id [0:NCH-1][0:MAXF-1];  // ids in submission order
  integer   sub_n  [0:NCH-1];
  integer   sub_acc[0:NCH-1];      // index of the frame currently being accepted
  integer   acc_cnt[0:NCH-1];      // items accepted of that frame
  reg       in_frame [0:NCH-1];
  integer   frames_submitted [0:NCH-1];

  // per-channel interface control
  reg       stall_out [0:NCH-1];
  reg       pause_in  [0:NCH-1];

  // observed
  integer   got_ack  [0:NCH-1];
  integer   got_ign  [0:NCH-1];
  integer   exp_ign  [0:NCH-1];
  reg       rev_pend [0:NCH-1];    // a revoke is draining on this channel
  integer   take_cnt [0:NCH-1];
  integer   take_cycles;
  integer   sim_cycle;

  task automatic add_item(input integer ch, input [15:0] a, input [15:0] b,
                          input last);
    begin
      if (!in_frame[ch]) begin
        cur_fid[ch] = (ch*1024 + fseq[ch]) % (1 << FRAME_W);
        fseq[ch]    = fseq[ch] + 1;
        sub_id[ch][sub_n[ch]] = cur_fid[ch][FRAME_W-1:0];
        sub_n[ch]   = sub_n[ch] + 1;
        in_frame[ch] = 1'b1;
        frames_submitted[ch] = frames_submitted[ch] + 1;
      end
      st_a[ch][st_n[ch]] = a;
      st_b[ch][st_n[ch]] = b;
      st_f[ch][st_n[ch]] = cur_fid[ch][FRAME_W-1:0];
      st_l[ch][st_n[ch]] = last;
      st_n[ch] = st_n[ch] + 1;
      if (last) in_frame[ch] = 1'b0;
    end
  endtask

  task automatic add_frame2(input integer ch, input [15:0] a0, input [15:0] b0,
                            input [15:0] a1, input [15:0] b1);
    begin
      add_item(ch, a0, b0, 1'b0);
      add_item(ch, a1, b1, 1'b1);
    end
  endtask

  task automatic clear_stim(input integer ch);
    begin
      st_n[ch] = 0;
      st_ptr[ch] = 0;
      fseq[ch] = 0;
      sub_n[ch] = 0;
      sub_acc[ch] = 0;
      acc_cnt[ch] = 0;
      in_frame[ch] = 0;
      ref_open[ch] = 0;
      ref_acc[ch] = 0;
    end
  endtask

  // ------------------------------------------------------------- checking
  task automatic check_result(input integer ch);
    reg [OUT_W-1:0]   d;
    reg [FRAME_W-1:0] f;
    reg               s;
    begin
      if (exp_head[ch] >= exp_tail[ch]) begin
        fail("unexpected result");
      end else begin
        d = out_data[ch*OUT_W +: OUT_W];
        f = out_frame[ch*FRAME_W +: FRAME_W];
        s = out_sat[ch];
        checks = checks + 1;
        if (d !== exp_sum[ch][exp_head[ch]][OUT_W-1:0]) begin
          errors = errors + 1;
          $display("[%0t] FAIL ch%0d result data %0d (frame %0d) want %0d",
                   $time, ch, $signed(d), f, exp_sum[ch][exp_head[ch]]);
        end
        if (f !== exp_id[ch][exp_head[ch]][FRAME_W-1:0]) begin
          errors = errors + 1;
          $display("[%0t] FAIL ch%0d result frame %0d want %0d",
                   $time, ch, f, exp_id[ch][exp_head[ch]]);
        end
        if (s !== exp_sat[ch][exp_head[ch]][0]) begin
          errors = errors + 1;
          $display("[%0t] FAIL ch%0d frame %0d sat %0b want %0b",
                   $time, ch, f, s, exp_sat[ch][exp_head[ch]][0]);
        end
        if (s) sat_seen[ch] = sat_seen[ch] + 1;
        exp_head[ch] = exp_head[ch] + 1;
        got_cnt[ch] = got_cnt[ch] + 1;
      end
    end
  endtask

  // one clock of interface traffic
  task automatic step;
    integer ch;
    begin
      sim_cycle = sim_cycle + 1;
      @(negedge clk);
      for (ch = 0; ch < NCH; ch = ch + 1) begin
        if (st_ptr[ch] < st_n[ch] && !pause_in[ch]) begin
          in_valid[ch] = 1'b1;
          in_a[ch*IN_W +: IN_W] = st_a[ch][st_ptr[ch]];
          in_b[ch*IN_W +: IN_W] = st_b[ch][st_ptr[ch]];
          in_tag[ch*FRAME_W +: FRAME_W] = st_f[ch][st_ptr[ch]];
          in_last[ch] = st_l[ch][st_ptr[ch]];
        end else begin
          in_valid[ch] = 1'b0;
        end
        out_ready[ch] = ~stall_out[ch];
      end
      #1;
      for (ch = 0; ch < NCH; ch = ch + 1) begin
        if (in_valid[ch] && in_ready[ch]) begin
          ref_accept(ch, $signed(st_a[ch][st_ptr[ch]]),
                     $signed(st_b[ch][st_ptr[ch]]),
                     st_f[ch][st_ptr[ch]], st_l[ch][st_ptr[ch]]);
          st_ptr[ch] = st_ptr[ch] + 1;
        end
        if (out_valid[ch] && out_ready[ch]) check_result(ch);
      end
    end
  endtask

  task automatic run(input integer n);
    integer i;
    begin
      for (i = 0; i < n; i = i + 1) step;
    end
  endtask

  // Monitor cancel handshakes and MAC grants, sampled at posedge.
  integer last_take_ch;
  integer adj_hits;
  // Throughput is measured on the channel handshake (accepted items and the
  // cycles that carried at least one accept).  This is observable both on the
  // RTL and on the synthesized netlist, whose internal nets are renamed.
  always @(posedge clk) if (rstn) begin
    integer ch;
    take_cycles = take_cycles + 1;
    for (ch = 0; ch < NCH; ch = ch + 1)
      if (in_valid[ch] && in_ready[ch]) begin
        take_cnt[ch] = take_cnt[ch] + 1;
        if (last_take_ch != -1 && last_take_ch != ch) adj_hits = adj_hits + 1;
        last_take_ch = ch;
      end
    for (ch = 0; ch < NCH; ch = ch + 1) begin
      if (cancel[ch] && cancel_ignored[ch]) got_ign[ch] = got_ign[ch] + 1;
      if (cancel_ack[ch]) begin
        got_ack[ch] = got_ack[ch] + 1;
        rev_pend[ch] = 1'b0;
      end
    end
  end

  task automatic wait_take(input integer ch, input integer n);
    integer guard;
    begin
      guard = 0;
      while (take_cnt[ch] < n && guard < 200) begin
        step;
        guard = guard + 1;
      end
      if (take_cnt[ch] < n) fail("wait_take timeout");
    end
  endtask

  task automatic issue_cancel(input integer ch, input [FRAME_W-1:0] id);
    begin
      @(negedge clk);
      // Do not present data this cycle: the stimulus holds in_valid until the
      // item is accepted, and an extra unaccounted accept would duplicate it.
      in_valid = {NCH{1'b0}};
      // Hold results in the queues: the checker samples handshakes only in
      // step(), and a pop during this cycle would go unobserved.
      out_ready = {NCH{1'b0}};
      cancel[ch] = 1'b1;
      cancel_frame[ch*FRAME_W +: FRAME_W] = id;
      @(posedge clk);
      #1;
      cancel[ch] = 1'b0;
      cancel_frame[ch*FRAME_W +: FRAME_W] = 0;
    end
  endtask

  // --------------------------------------------------------------- helpers
  task automatic reset_all;
    integer ch, i;
    begin
      rstn = 1'b0;
      in_valid = 0; in_a = 0; in_b = 0; in_tag = 0; in_last = 0;
      out_ready = {NCH{1'b1}}; cancel = 0; cancel_frame = 0;
      t_start = 0; t_end = 0;
      for (ch = 0; ch < NCH; ch = ch + 1) begin
        clear_stim(ch);
        for (i = 0; i < MAXF; i = i + 1) begin
          exp_id[ch][i] = 0; exp_sum[ch][i] = 0; exp_sat[ch][i] = 0;
        end
        exp_head[ch] = 0; exp_tail[ch] = 0; exp_done[ch] = 0;
        got_cnt[ch] = 0; canc_ok[ch] = 0; sat_seen[ch] = 0;
        exp_ign[ch] = 0; got_ack[ch] = 0; got_ign[ch] = 0;
        rev_pend[ch] = 0;
        canc_n[ch] = 0;
        take_cnt[ch] = 0;
        stall_out[ch] = 0; pause_in[ch] = 0;
        frames_submitted[ch] = 0;
      end
      take_cycles = 0; sim_cycle = 0; adj_hits = 0; last_take_ch = -1;
      repeat (3) @(posedge clk);
      #1 rstn = 1'b1;
      repeat (2) @(posedge clk);
    end
  endtask

  task automatic check_totals(input integer ch, input [127:0] tag);
    begin
      checks = checks + 1;
      if (completed_cnt[ch*CNT_W +: CNT_W] !== exp_done[ch]) begin
        errors = errors + 1;
        $display("[%0t] FAIL %0s ch%0d completed_cnt got %0d want %0d",
                 $time, tag, ch, completed_cnt[ch*CNT_W +: CNT_W], exp_done[ch]);
      end
      chk_int({tag, " cancelled_cnt"}, cancelled_cnt[ch*CNT_W +: CNT_W], canc_ok[ch]);
      chk_int({tag, " results"},        got_cnt[ch], exp_tail[ch]);
      chk_int({tag, " acks"},           got_ack[ch], canc_ok[ch]);
      chk_int({tag, " ignores"},        got_ign[ch], exp_ign[ch]);
    end
  endtask

  integer t_start, t_end;

  initial begin
    $dumpfile("tb/dot4_mac.vcd");
    $dumpvars(0, dot4_mac_tb);

    // ---------------------------------------------------------------- T1
    $display("== T1 short frames, cross-channel adjacency ==");
    reset_all;
    add_frame2(0, 16'sd3, 16'sd5, -16'sd2, 16'sd7);
    add_frame2(1, 16'sd100, 16'sd100, 16'sd1, -16'sd1);
    add_frame2(2, -16'sd9, 16'sd4, 16'sd6, 16'sd6);
    add_frame2(3, 16'sd11, -16'sd3, 16'sd2, 16'sd2);
    // second short frame per channel, more adjacency
    add_frame2(0, 16'sd8, 16'sd8, 16'sd8, -16'sd8);
    add_frame2(1, -16'sd5, -16'sd5, 16'sd3, 16'sd4);
    add_frame2(2, 16'sd1, 16'sd2, 16'sd3, 16'sd4);
    add_frame2(3, -16'sd7, 16'sd6, 16'sd5, -16'sd5);
    run(120);
    run(20);
    for (integer c = 0; c < NCH; c = c + 1) check_totals(c, "T1");
    $display("T1 takes per channel: %0d %0d %0d %0d, adjacent take pairs %0d",
             take_cnt[0], take_cnt[1], take_cnt[2], take_cnt[3], adj_hits);
    chk_int("T1 adjacency seen", adj_hits > 0, 1);

    // ---------------------------------------------------------------- T2
    $display("== T2 saturation ==");
    reset_all;
    // ch0: upper rail, +32767*+32767 *32 items
    for (integer i = 0; i < 32; i = i + 1)
      add_item(0, 16'sd32767, 16'sd32767, (i == 31));
    // ch1: lower rail, product -32768*32767, 32 items
    for (integer i = 0; i < 32; i = i + 1)
      add_item(1, -16'sd32768, 16'sd32767, (i == 31));
    // ch2: fits exactly at the positive rail away from saturation
    add_item(2, 16'sd8191, 16'sd1024, 1'b1);     // 8_387_584 < 8_388_607
    // ch3: exact negative rail
    add_item(3, -16'sd8192, 16'sd1024, 1'b1);    // -8_388_608 == MINV
    // ch0 again: tiny frame after the saturated one must not inherit residue
    add_frame2(0, 16'sd1, 16'sd1, 16'sd1, 16'sd1);
    // ch1: tiny frame too
    add_item(1, 16'sd2, 16'sd2, 1'b1);
    run(200); run(20);
    for (integer c = 0; c < NCH; c = c + 1) check_totals(c, "T2");
    chk_int("T2 ch0 saturating frames", sat_seen[0] > 0, 1);
    chk_int("T2 ch1 saturating frames", sat_seen[1] > 0, 1);
    chk_int("T2 ch0 sticky", sat_sticky[0], 1);
    chk_int("T2 ch2 sticky", sat_sticky[2], 0);
    chk_int("T2 ch3 sticky", sat_sticky[3], 0);

    // ---------------------------------------------------------------- T3
    $display("== T3 cancel unconfirmed, cancel confirmed ==");
    reset_all;
    // ch0: output stalled so two results are complete but unread and the
    // result FIFO is full; a third frame then sits fully queued.  Cancelling
    // it must hit the queued-head path, and the two completed results must
    // remain readable afterwards.
    stall_out[0] = 1'b1;
    add_frame2(0, 16'sd2, 16'sd3, 16'sd4, 16'sd5);        // frame A
    add_frame2(0, 16'sd6, 16'sd7, -16'sd8, 16'sd9);       // frame B
    for (integer i = 0; i < 4; i = i + 1)
      add_item(0, 16'sd10 + i, 16'sd10, (i == 3));        // frame C, cancelled
    // ch2: long frame revoked while partially accumulated.
    for (integer i = 0; i < 24; i = i + 1)
      add_item(2, 16'sd100 + i, 16'sd2, (i == 23));       // frame A, cancelled
    add_frame2(2, 16'sd4, 16'sd4, 16'sd4, 16'sd4);        // kept
    // ch3: long frame revoked while accumulated.
    for (integer i = 0; i < 24; i = i + 1)
      add_item(3, 16'sd9 + i, 16'sd9, (i == 23));         // frame A, cancelled
    add_frame2(3, 16'sd1, 16'sd1, 16'sd1, 16'sd1);        // kept
    // ch1 stays idle until its confirmed-cancel check.
    pause_in[1] = 1'b1;

    wait_take(0, 4);              // A and B consumed; C cannot start (R full)
    // ch0 frame C is still wholly queued: cancel it (queued-head path).
    expect_cancel(0, sub_id[0][2]);
    issue_cancel(0, sub_id[0][2]);
    canc_ok[0] = canc_ok[0] + 1;
    // ch2/ch3 revokes land mid-frame: wait for the second item, which leaves
    // the frame open in the accumulator.
    wait_take(2, 2);
    expect_cancel(2, sub_id[2][0]);
    issue_cancel(2, sub_id[2][0]);
    canc_ok[2] = canc_ok[2] + 1;
    wait_take(3, 2);
    expect_cancel(3, sub_id[3][0]);
    issue_cancel(3, sub_id[3][0]);
    canc_ok[3] = canc_ok[3] + 1;
    run(8);
    // ch1: a completed single-item frame; a cancel for it must be ignored.
    pause_in[1] = 1'b0;
    add_item(1, 16'sd5, 16'sd6, 1'b1);
    run(60);
    issue_cancel(1, sub_id[1][0]);
    exp_ign[1] = exp_ign[1] + 1;
    run(20);
    // release ch0's stalled output: only A and B may appear.
    stall_out[0] = 1'b0;
    run(40); run(20);
    for (integer c = 0; c < NCH; c = c + 1) check_totals(c, "T3");
    chk_int("T3 ch0 unread results survived", got_cnt[0], 2);

    // ------------------------------------------------------------- T3b
    $display("== T3b cancel after the frame's tail was already consumed ==");
    reset_all;
    for (integer i = 0; i < 5; i = i + 1)
      add_item(0, 16'sd21 + i, 16'sd3, 1'b0);      // frame L, five items
    wait_take(0, 5);            // frame L is open in the accumulator
    // issue the cancel while L is open but its last item is not yet presented
    expect_cancel(0, sub_id[0][0]);
    issue_cancel(0, sub_id[0][0]);
    canc_ok[0] = canc_ok[0] + 1;
    // now present the last item of L and then a following frame M
    add_item(0, 16'sd26, 16'sd3, 1'b1);
    add_frame2(0, 16'sd7, 16'sd7, 16'sd7, 16'sd7);
    run(120); run(20);
    chk_int("T3b revoked frame produced no result", got_cnt[0], 1);
    check_totals(0, "T3b");

    // ---------------------------------------------------------------- T4
    $display("== T4 stalled output must not stop the MAC ==");
    reset_all;
    stall_out[0] = 1'b1;           // channel 0 output blocked (R_DEPTH=2)
    for (integer i = 0; i < 8; i = i + 1) begin
      add_frame2(0, 16'sd3, 16'sd4, 16'sd5, 16'sd6); // 8 results, R fills at 2
    end
    for (integer i = 0; i < 3; i = i + 1) begin
      add_frame2(1, 16'sd100, 16'sd2, 16'sd50, 16'sd2);
      add_frame2(2, 16'sd20, -16'sd3, 16'sd7, 16'sd7);
      add_frame2(3, -16'sd4, 16'sd9, 16'sd1, 16'sd1);
    end
    // healthy-channel work: 9 two-item frames = 18 items per healthy channel.
    // The MAC must finish those 18 items in ~18 cycles while ch0 is wedged.
    begin : t4_measure
      integer i, guard;
      t_start = sim_cycle;
      guard = 0;
      while ((got_cnt[1] < 3 || got_cnt[2] < 3 || got_cnt[3] < 3) && guard < 200) begin
        step;
        guard = guard + 1;
      end
      t_end = sim_cycle;
    end
    for (integer c = 1; c < NCH; c = c + 1) begin
      chk_int("T4 healthy channel results", got_cnt[c], exp_tail[c]);
      chk_int("T4 healthy frames complete", exp_tail[c], 3);
    end
    chk_int("T4 healthy takes", take_cnt[1] + take_cnt[2] + take_cnt[3], 18);
    // The MAC is busy essentially one cycle per healthy item plus ch0's
    // accepted items; a global stop would strand the healthy channels.
    $display("T4 healthy burst completed in %0d cycles (18 items), ch0 accepted %0d, in_ready=%b",
             t_end - t_start, take_cnt[0], in_ready[0]);
    chk_int("T4 healthy burst <= 30 cycles", (t_end - t_start) <= 30, 1);
    chk_int("T4 ch0 accepted only while R had room", take_cnt[0] <= 12, 1);
    chk_int("T4 ch0 blocked (input backpressure)", in_ready[0], 0);
    chk_int("T4 ch1 not blocked by ch0", in_ready[1], 1);
    chk_int("T4 ch1/2/3 all consumed", (st_ptr[1] == st_n[1]) & (st_ptr[2] == st_n[2]) & (st_ptr[3] == st_n[3]), 1);

    // release ch0: its frames must appear with correct data now
    stall_out[0] = 1'b0;
    exp_tail[0] = exp_tail[0] - 0;   // reference already holds all 4 frames
    run(40); run(10);
    chk_int("T4 ch0 results after release", got_cnt[0], exp_tail[0]);
    for (integer c = 0; c < NCH; c = c + 1) check_totals(c, "T4");

    // ---------------------------------------------------------------- T5
    $display("== T5 continuous shortest frames (1 item per frame) ==");
    reset_all;
    for (integer i = 0; i < 24; i = i + 1) begin
      add_item(0, 16'sd1, 16'sd1, 1'b1);
      add_item(1, 16'sd2, 16'sd3, 1'b1);
      add_item(2, -16'sd4, 16'sd5, 1'b1);
      add_item(3, 16'sd6, -16'sd7, 1'b1);
    end
    begin : t5_measure
      integer guard;
      t_start = sim_cycle;
      guard = 0;
      while ((got_cnt[0] < 24 || got_cnt[1] < 24 || got_cnt[2] < 24 ||
              got_cnt[3] < 24) && guard < 300) begin
        step;
        guard = guard + 1;
      end
      t_end = sim_cycle;
    end
    for (integer c = 0; c < NCH; c = c + 1) begin
      chk_int("T5 results", got_cnt[c], 24);
      chk_int("T5 takes", take_cnt[c], 24);
    end
    // One item per cycle is the target; allow pipeline/queue latency on top.
    $display("T5 96 items and 96 results in %0d cycles", t_end - t_start);
    chk_int("T5 96 items <= 110 cycles", (t_end - t_start) <= 110, 1);
    for (integer c = 0; c < NCH; c = c + 1) check_totals(c, "T5");

    // ---------------------------------------------------------------- T6
    $display("== T6 interleaved long frames ==");
    reset_all;
    for (integer i = 0; i < 12; i = i + 1) begin
      for (integer k = 0; k < 8; k = k + 1) begin
        add_item(0, 16'sd2, 16'sd3, (k == 7));
        add_item(1, -16'sd5, 16'sd4, (k == 7));
        add_item(2, 16'sd7, 16'sd2, (k == 7));
        add_item(3, -16'sd3, -16'sd6, (k == 7));
      end
      // a stray short frame right after each long frame tail
      add_item(1 + (i % 3), 16'sd9, 16'sd9, 1'b1);
    end
    run(420); run(30);
    for (integer c = 0; c < NCH; c = c + 1) check_totals(c, "T6");
    $display("T6 takes per channel: %0d %0d %0d %0d",
             take_cnt[0], take_cnt[1], take_cnt[2], take_cnt[3]);
    chk_int("T6 all channels served", (take_cnt[0] > 0) & (take_cnt[1] > 0) &
            (take_cnt[2] > 0) & (take_cnt[3] > 0), 1);

    // ---------------------------------------------------------------- T7
    $display("== T7 randomized traffic, stalls, backpressure, saturation ==");
    reset_all;
    begin : t7_blk
      integer seed, cyc, ch, i, n, a, b;
      seed = 12345;
      cyc = 0;
      while (cyc < 1200) begin
        ch = {$random(seed)} % NCH;
        if (($random(seed) & 7) == 0) pause_in[ch] = ~pause_in[ch];
        if (($random(seed) & 7) == 0) stall_out[ch] = ~stall_out[ch];
        if ((st_n[ch] - st_ptr[ch]) < 64) begin
          n = 1 + ({$random(seed)} % 8);
          for (i = 0; i < n; i = i + 1) begin
            if ($random(seed) & 1) a = {$random(seed)} % 32768;
            else                   a = -({$random(seed)} % 32768) - 1;
            if ($random(seed) & 3) b = 1 + ({$random(seed)} % 50);
            else                   b = {$random(seed)} % 65536 - 32768;
            add_item(ch, a[15:0], b[15:0], (i == n - 1));
          end
        end
        step;
        cyc = cyc + 1;
      end
      for (ch = 0; ch < NCH; ch = ch + 1) begin
        pause_in[ch] = 0; stall_out[ch] = 0;
      end
      run(400);
      for (ch = 0; ch < NCH; ch = ch + 1) begin
        $display("T7 ch%0d: %0d frames, %0d results, %0d saturated results",
                 ch, frames_submitted[ch], got_cnt[ch], sat_seen[ch]);
        check_totals(ch, "T7");
      end
      chk_int("T7 total results", got_cnt[0]+got_cnt[1]+got_cnt[2]+got_cnt[3],
              exp_tail[0]+exp_tail[1]+exp_tail[2]+exp_tail[3]);
      chk_int("T7 some saturation exercised",
              sat_seen[0]+sat_seen[1]+sat_seen[2]+sat_seen[3] > 0, 1);
    end

    // ---------------------------------------------------------------- T8
    $display("== T8 randomized cancels of the in-progress frame ==");
    reset_all;
    begin : t8_blk
      integer seed, cyc, ch, i, n, a, b, idc, guard;
      seed = 999;
      cyc = 0;
      while (cyc < 1500) begin
        // Revoke the frame currently being accepted: it has accepted items
        // inside the DUT and cannot have completed yet, so it is guaranteed
        // unconfirmed and the cancel must be honoured.
        if (($random(seed) & 3) == 0) begin
          ch = {$random(seed)} % NCH;
          // Only one revoke per channel at a time: the channel is busy
          // dropping the previous revoked frame until it acks.
          if (acc_cnt[ch] > 0 && sub_acc[ch] < sub_n[ch] && !rev_pend[ch]) begin
            idc = sub_id[ch][sub_acc[ch]];
            // At least one more item of this frame is still to be presented,
            // so the frame can neither be complete nor complete during the
            // cancel cycle (issue_cancel suppresses input that cycle).
            if (!is_cancelled(ch, idc) && st_ptr[ch] < st_n[ch] &&
                st_l[ch][st_ptr[ch]] == 1'b0) begin
              // The frame is still being accepted, so the producer continues
              // and the channel must drop the rest; mark it before issuing.
              expect_cancel(ch, idc);
              issue_cancel(ch, idc);
              canc_ok[ch] = canc_ok[ch] + 1;
              rev_pend[ch] = 1'b1;
            end
          end
        end
        ch = {$random(seed)} % NCH;
        if (($random(seed) & 7) == 0) pause_in[ch] = ~pause_in[ch];
        if (($random(seed) & 7) == 0) stall_out[ch] = ~stall_out[ch];
        if ((st_n[ch] - st_ptr[ch]) < 64) begin
          n = 1 + ({$random(seed)} % 10);
          for (i = 0; i < n; i = i + 1) begin
            if ($random(seed) & 1) a = {$random(seed)} % 1000;
            else                   a = -({$random(seed)} % 1000) - 1;
            b = {$random(seed)} % 256 - 128;
            add_item(ch, a[15:0], b[15:0], (i == n - 1));
          end
        end
        step;
        cyc = cyc + 1;
      end
      for (ch = 0; ch < NCH; ch = ch + 1) begin
        pause_in[ch] = 0; stall_out[ch] = 0;
      end
      run(600);
      for (ch = 0; ch < NCH; ch = ch + 1) begin
        $display("T8 ch%0d: %0d submitted, %0d results, %0d revoked, %0d ignored",
                 ch, frames_submitted[ch], got_cnt[ch], canc_ok[ch], got_ign[ch]);
        check_totals(ch, "T8");
      end
      chk_int("T8 revokes honoured",
              canc_ok[0]+canc_ok[1]+canc_ok[2]+canc_ok[3] > 0, 1);
      chk_int("T8 no spurious ignores", got_ign[0]+got_ign[1]+got_ign[2]+got_ign[3], 0);
    end

    $display("==========================================");
    if (errors == 0) $display("PASS: %0d checks, 0 errors", checks);
    else             $display("FAIL: %0d errors in %0d checks", errors, checks);
    $display("==========================================");
    $finish;
  end

  initial begin
    #500000;
    $display("FAIL: timeout");
    $finish;
  end

endmodule
`default_nettype wire
