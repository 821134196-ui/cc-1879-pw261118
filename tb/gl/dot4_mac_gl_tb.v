// dot4_mac_gl_tb.v - self-checking gate-level testbench.
//
// Instantiates the synthesized netlist syn/dot4_mac_generic.v (flattened, no
// parameters) and runs randomized interleaved traffic with output stalls, then
// three deterministic cancel cases (open frame, wholly queued frame, confirmed
// frame), all with an independent integer reference.  Checks are port-only so
// they survive synthesis; nothing here references internal signals.
`timescale 1ns / 1ps
`default_nettype none

module dot4_mac_gl_tb;
  localparam integer NCH     = 4;
  localparam integer IN_W    = 16;
  localparam integer OUT_W   = 40;
  localparam integer FRAME_W = 8;
  localparam integer Q_DEPTH = 8;
  localparam integer R_DEPTH = 2;
  localparam integer MAXF    = 256;
  localparam signed [63:0] MAXV =  (64'sd1 <<< (OUT_W-1)) - 1;
  localparam signed [63:0] MINV = -(64'sd1 <<< (OUT_W-1));

  reg clk, rstn;
  reg  [NCH-1:0]         in_valid;
  wire [NCH-1:0]         in_ready;
  reg  [NCH*IN_W-1:0]    in_a, in_b;
  reg  [NCH*FRAME_W-1:0] in_frame;
  reg  [NCH-1:0]         in_last;
  reg  [NCH-1:0]         out_ready;
  wire [NCH-1:0]         out_valid;
  wire [NCH*OUT_W-1:0]   out_data;
  wire [NCH*FRAME_W-1:0] out_frame;
  wire [NCH-1:0]         out_sat;
  reg  [NCH-1:0]         cancel;
  reg  [NCH*FRAME_W-1:0] cancel_frame;
  wire [NCH-1:0]         cancel_ack, cancel_ignored;

  dot4_mac dut (
    .clk(clk), .rstn(rstn),
    .in_valid(in_valid), .in_ready(in_ready),
    .in_a(in_a), .in_b(in_b), .in_frame(in_frame), .in_last(in_last),
    .out_ready(out_ready), .out_valid(out_valid),
    .out_data(out_data), .out_frame(out_frame), .out_sat(out_sat),
    .cancel(cancel), .cancel_frame(cancel_frame),
    .cancel_ack(cancel_ack), .cancel_ignored(cancel_ignored),
    .completed_cnt(), .cancelled_cnt(), .sat_sticky()
  );

  initial clk = 1'b0;
  always #5 clk = ~clk;

  // stimulus queue
  localparam integer MAXI = 4096;
  reg [15:0] qa [0:NCH-1][0:MAXI-1];
  reg [15:0] qb [0:NCH-1][0:MAXI-1];
  reg [7:0]  qf [0:NCH-1][0:MAXI-1];
  reg        ql [0:NCH-1][0:MAXI-1];
  integer    qn [0:NCH-1], qp [0:NCH-1];

  // reference
  reg signed [63:0] ref_acc [0:NCH-1];
  reg [7:0] canc_list [0:NCH-1][0:15];   // frames revoked by cancel
  integer   canc_n [0:NCH-1];
  reg signed [63:0] exp_sum [0:NCH-1][0:MAXF-1];
  reg [7:0] exp_sat [0:NCH-1][0:MAXF-1];
  reg [7:0] exp_id [0:NCH-1][0:MAXF-1];
  integer  exp_head[0:NCH-1], exp_tail[0:NCH-1];
  integer  got_cnt [0:NCH-1];
  integer  got_ack [0:NCH-1];
  integer  got_ign [0:NCH-1];
  integer  canc_ok [0:NCH-1];
  integer  canc_ign[0:NCH-1];
  integer  errors = 0, checks = 0;
  reg      out_stall[0:NCH-1];

  task automatic add(input integer ch, input [15:0] a, input [15:0] b,
                     input [7:0] id, input last);
    begin
      qa[ch][qn[ch]] = a; qb[ch][qn[ch]] = b;
      qf[ch][qn[ch]] = id; ql[ch][qn[ch]] = last;
      qn[ch] = qn[ch] + 1;
    end
  endtask

  function automatic gl_cancelled(input integer ch, input [7:0] id);
    integer j; reg hit;
    begin
      hit = 1'b0;
      for (j = 0; j < canc_n[ch]; j = j + 1)
        if (canc_list[ch][j] == id) hit = 1'b1;
      gl_cancelled = hit;
    end
  endfunction

  task automatic ref_accept(input integer ch, input [15:0] a, input [15:0] b,
                            input [7:0] id, input last);
    integer j, k;
    begin
      if (gl_cancelled(ch, id)) begin
        // the DUT drops these items; drop them here until the frame ends
        if (last) begin
          for (j = 0; j < canc_n[ch]; j = j + 1)
            if (canc_list[ch][j] == id) begin
              for (k = j; k < canc_n[ch] - 1; k = k + 1)
                canc_list[ch][k] = canc_list[ch][k+1];
              canc_n[ch] = canc_n[ch] - 1;
            end
          ref_acc[ch] = 0;
        end
      end else if (last) begin
        ref_acc[ch] = ref_acc[ch] + $signed(a)*$signed(b);
        exp_id [ch][exp_tail[ch]] = id;
        exp_sum[ch][exp_tail[ch]] = (ref_acc[ch] > MAXV) ? MAXV :
                                    (ref_acc[ch] < MINV) ? MINV : ref_acc[ch];
        exp_sat[ch][exp_tail[ch]] = (ref_acc[ch] > MAXV) || (ref_acc[ch] < MINV);
        exp_tail[ch] = exp_tail[ch] + 1;
        ref_acc[ch] = 0;
      end else begin
        ref_acc[ch] = ref_acc[ch] + $signed(a)*$signed(b);
      end
    end
  endtask

  task automatic step;
    integer ch;
    begin
      @(negedge clk);
      for (ch = 0; ch < NCH; ch = ch + 1) begin
        if (qp[ch] < qn[ch]) begin
          in_valid[ch] = 1'b1;
          in_a[ch*IN_W +: IN_W] = qa[ch][qp[ch]];
          in_b[ch*IN_W +: IN_W] = qb[ch][qp[ch]];
          in_frame[ch*FRAME_W +: FRAME_W] = qf[ch][qp[ch]];
          in_last[ch] = ql[ch][qp[ch]];
        end else in_valid[ch] = 1'b0;
        out_ready[ch] = ~out_stall[ch];
      end
      #1;
      for (ch = 0; ch < NCH; ch = ch + 1) begin
        if (in_valid[ch] && in_ready[ch]) begin
          ref_accept(ch, qa[ch][qp[ch]], qb[ch][qp[ch]],
                     qf[ch][qp[ch]], ql[ch][qp[ch]]);
          qp[ch] = qp[ch] + 1;
        end
        if (cancel_ack[ch]) got_ack[ch] = got_ack[ch] + 1;
        if (out_valid[ch] && out_ready[ch]) begin
          checks = checks + 1;
          if (exp_head[ch] >= exp_tail[ch]) begin
            errors = errors + 1;
            $display("[%0t] GL FAIL ch%0d unexpected result", $time, ch);
          end else begin
            if ($signed(out_data[ch*OUT_W +: OUT_W]) !== exp_sum[ch][exp_head[ch]]) begin
              errors = errors + 1;
              $display("[%0t] GL FAIL ch%0d data %0d want %0d", $time, ch,
                       $signed(out_data[ch*OUT_W +: OUT_W]), exp_sum[ch][exp_head[ch]]);
            end
            if (out_frame[ch*FRAME_W +: FRAME_W] !== exp_id[ch][exp_head[ch]]) begin
              errors = errors + 1;
              $display("[%0t] GL FAIL ch%0d frame %0d want %0d", $time, ch,
                       out_frame[ch*FRAME_W +: FRAME_W], exp_id[ch][exp_head[ch]]);
            end
            if (out_sat[ch] !== exp_sat[ch][exp_head[ch]][0]) begin
              errors = errors + 1;
              $display("[%0t] GL FAIL ch%0d sat %0b want %0b", $time, ch,
                       out_sat[ch], exp_sat[ch][exp_head[ch]][0]);
            end
            exp_head[ch] = exp_head[ch] + 1;
            got_cnt[ch]  = got_cnt[ch] + 1;
          end
        end
      end
    end
  endtask

  task automatic expect_cancel(input integer ch, input [7:0] id);
    begin
      canc_list[ch][canc_n[ch]] = id;
      canc_n[ch] = canc_n[ch] + 1;
      canc_ok[ch] = canc_ok[ch] + 1;
    end
  endtask

  task automatic issue_cancel(input integer ch, input [7:0] id);
    begin
      @(negedge clk);
      in_valid = {NCH{1'b0}};      // no accept during the cancel cycle
      out_ready = {NCH{1'b0}};     // no pop the checker cannot see
      cancel[ch] = 1'b1;
      cancel_frame[ch*FRAME_W +: FRAME_W] = id;
      #1;
      // sample the combinational response the DUT will register at this edge
      if (cancel_ignored[ch]) got_ign[ch] = got_ign[ch] + 1;
      @(posedge clk);
      #1;
      cancel[ch] = 1'b0;
      cancel_frame[ch*FRAME_W +: FRAME_W] = 0;
    end
  endtask

  integer seed, ch, i, n, a, b, cyc;

  initial begin
    rstn = 0; in_valid = 0; in_a = 0; in_b = 0; in_frame = 0; in_last = 0;
    out_ready = 0; cancel = 0; cancel_frame = 0;
    for (ch = 0; ch < NCH; ch = ch + 1) begin
      qn[ch] = 0; qp[ch] = 0; ref_acc[ch] = 0;
      exp_head[ch] = 0; exp_tail[ch] = 0; got_cnt[ch] = 0;
      canc_n[ch] = 0; got_ack[ch] = 0; got_ign[ch] = 0;
      canc_ok[ch] = 0; canc_ign[ch] = 0;
      out_stall[ch] = 0;
    end
    repeat (3) @(posedge clk);
    #1 rstn = 1;

    seed = 2024;
    for (cyc = 0; cyc < 900; cyc = cyc + 1) begin
      ch = {$random(seed)} % NCH;
      if (($random(seed) & 7) == 0) out_stall[ch] = ~out_stall[ch];
      if ((qn[ch] - qp[ch]) < 64) begin
        n = 1 + ({$random(seed)} % 8);
        for (i = 0; i < n; i = i + 1) begin
          if ($random(seed) & 1) a = {$random(seed)} % 32768;
          else                   a = -({$random(seed)} % 32768) - 1;
          if ($random(seed) & 3) b = 1 + ({$random(seed)} % 64);
          else                   b = {$random(seed)} % 65536 - 32768;
          add(ch, a[15:0], b[15:0], (ch*64 + (qn[ch] / 9)) % 256, (i == n - 1));
        end
      end
      step;
    end
    for (ch = 0; ch < NCH; ch = ch + 1) out_stall[ch] = 0;
    for (i = 0; i < 400; i = i + 1) step;

    // ---- cancel phase -------------------------------------------------
    // ch0: a five-item frame revoked after part of it was accepted; the
    // producer still presents its tail, which the DUT must drop, and the
    // following frame must then complete normally.
    for (i = 0; i < 4; i = i + 1) add(0, 16'd21 + i, 16'd3, 8'd240, 1'b0);
    for (i = 0; i < 3; i = i + 1) step;
    expect_cancel(0, 8'd240);
    issue_cancel(0, 8'd240);
    add(0, 16'd26, 16'd3, 8'd240, 1'b1);
    add(0, 16'd7, 16'd7, 8'd241, 1'b1);
    for (i = 0; i < 60; i = i + 1) step;

    // ch0: a frame revoked with items still inside the input queue.
    for (i = 0; i < 4; i = i + 1)
      add(0, 16'd30 + i, 16'd2, 8'd242, i == 3);
    step; step;
    expect_cancel(0, 8'd242);
    issue_cancel(0, 8'd242);
    add(0, 16'd9, 16'd9, 8'd243, 1'b1);
    for (i = 0; i < 60; i = i + 1) step;

    // ch0: a completed frame; its cancel must be ignored and the result
    // must stay readable (it was already read out above).
    begin : gl_confirmed
      integer base;
      base = got_cnt[0];
      add(0, 16'd5, 16'd6, 8'd244, 1'b1);
      for (i = 0; i < 60 && got_cnt[0] == base; i = i + 1) step;
      if (got_cnt[0] == base) begin
        errors = errors + 1;
        $display("GL FAIL confirmed frame 244 never completed");
      end
      canc_ign[0] = 1'b1;
      issue_cancel(0, 8'd244);
      for (i = 0; i < 10; i = i + 1) step;
    end

    checks = checks + 1;
    if (got_ack[0] !== canc_ok[0]) begin
      errors = errors + 1;
      $display("GL FAIL ch0 acks %0d want %0d", got_ack[0], canc_ok[0]);
    end
    checks = checks + 1;
    if (got_ign[0] !== canc_ign[0]) begin
      errors = errors + 1;
      $display("GL FAIL ch0 ignores %0d want %0d", got_ign[0], canc_ign[0]);
    end

    for (ch = 0; ch < NCH; ch = ch + 1) begin
      $display("GL ch%0d: %0d results", ch, got_cnt[ch]);
      if (got_cnt[ch] != exp_tail[ch]) begin
        errors = errors + 1;
        $display("GL FAIL ch%0d results %0d want %0d", ch, got_cnt[ch], exp_tail[ch]);
      end
    end
    checks = checks + 1;
    $display("==========================================");
    if (errors == 0) $display("GL PASS: %0d checks, 0 errors", checks);
    else             $display("GL FAIL: %0d errors", errors);
    $display("==========================================");
    $finish;
  end

  initial begin
    #2000000;
    $display("GL FAIL: timeout");
    $finish;
  end
endmodule
`default_nettype wire
