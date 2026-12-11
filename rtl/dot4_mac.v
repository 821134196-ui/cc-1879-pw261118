// dot4_mac.v
//
// Four independent signed-vector dot-product channels share ONE multiply-
// accumulate unit: one multiplier and one adder.  Each input item is
// {a, b, frame, last}; a frame is the run of items terminated by last=1 and
// its result is sum(a*b) saturated to OUT_W signed bits.
//
//  * Per-channel input queue (Q_DEPTH) and result queue (R_DEPTH).  Every
//    channel produces results independently and its result stays readable in
//    its own result queue until read (out_valid/out_ready).
//  * Round-robin arbitration consumes one item per clock whenever any channel
//    has work.  A channel whose result queue is full, whose output is not
//    read, or that is dropping a revoked frame stalls only itself; the MAC
//    keeps serving the other channels (no global stop).
//  * Cancel (pulse + frame id) revokes an UNCONFIRMED frame (accumulating or
//    still queued): its remaining items are dropped, no result is produced,
//    and cancel_ack pulses once.  A frame whose result is already written is
//    confirmed: the cancel is ignored (cancel_ignored) and the result remains
//    readable.  See d4_chan.v for the exact rules.
//  * Per-channel frame tag and saturation flag on every result, sticky
//    saturation status, and completed/cancelled frame counters.
//
// Protocol invariant (checked by the testbench): frame ids on one channel are
// unique while any of their items are in flight, and a channel presents the
// items of one frame contiguously and in order.
//
// Synthesis: no latches, no initial blocks, static loops, fixed-width
// arithmetic.  OUT_W must satisfy OUT_W >= 2*IN_W + log2(max items/frame).
`timescale 1ns / 1ps
`default_nettype none

module dot4_mac #(
    parameter integer NCH     = 4,
    parameter integer IN_W    = 16,
    parameter integer OUT_W   = 40,   // signed result width (rails included)
    parameter integer FRAME_W = 8,
    parameter integer CNT_W   = 12,   // frame counter width, wraps naturally
    parameter integer Q_DEPTH = 8,    // input items buffered per channel
    parameter integer R_DEPTH = 2     // results buffered per channel
) (
    input  wire clk,
    input  wire rstn,                              // active-low, synchronous
    // per-channel input
    input  wire [NCH-1:0]          in_valid,
    output wire [NCH-1:0]          in_ready,
    input  wire [NCH*IN_W-1:0]     in_a,
    input  wire [NCH*IN_W-1:0]     in_b,
    input  wire [NCH*FRAME_W-1:0]  in_frame,
    input  wire [NCH-1:0]          in_last,
    // per-channel result
    input  wire [NCH-1:0]          out_ready,
    output wire [NCH-1:0]          out_valid,
    output wire [NCH*OUT_W-1:0]    out_data,
    output wire [NCH*FRAME_W-1:0]  out_frame,
    output wire [NCH-1:0]          out_sat,
    // per-channel cancel: one-cycle pulse plus the target frame id
    input  wire [NCH-1:0]          cancel,
    input  wire [NCH*FRAME_W-1:0]  cancel_frame,
    output wire [NCH-1:0]          cancel_ack,
    output wire [NCH-1:0]          cancel_ignored,
    // status
    output wire [NCH*CNT_W-1:0]    completed_cnt,
    output wire [NCH*CNT_W-1:0]    cancelled_cnt,
    output wire [NCH-1:0]          sat_sticky
);

  localparam integer DW  = IN_W*2;                   // exact signed product
  localparam integer AW  = (OUT_W + 2 > DW + 8) ? OUT_W + 2 : DW + 8;
  localparam integer SW  = AW + 1;                   // sum with carry bit
  localparam integer CHW = (NCH > 1) ? $clog2(NCH) : 1;

  // ------------------------------------------------------------------ funcs
  function automatic signed [SW-1:0] sx_prod(input signed [DW-1:0] p);
    begin
      sx_prod = {{(SW-DW){p[DW-1]}}, p};
    end
  endfunction

  function automatic signed [SW-1:0] sx_acc(input signed [AW-1:0] v);
    begin
      sx_acc = {{(SW-AW){v[AW-1]}}, v};
    end
  endfunction

  // One shared pair of rails, used by both the data and the flag path.
  function automatic [OUT_W-1:0] sat_data(input signed [SW-1:0] v);
    reg signed [SW-1:0] vmax, vmin;
    begin
      vmax = {{(SW-OUT_W){1'b0}}, 1'b0, {(OUT_W-1){1'b1}}};
      vmin = {{(SW-OUT_W){1'b1}}, 1'b1, {(OUT_W-1){1'b0}}};
      if (v > vmax)      sat_data = {1'b0, {(OUT_W-1){1'b1}}};
      else if (v < vmin) sat_data = {1'b1, {(OUT_W-1){1'b0}}};
      else               sat_data = v[OUT_W-1:0];
    end
  endfunction

  function automatic sat_hit(input signed [SW-1:0] v);
    reg signed [SW-1:0] vmax, vmin;
    begin
      vmax = {{(SW-OUT_W){1'b0}}, 1'b0, {(OUT_W-1){1'b1}}};
      vmin = {{(SW-OUT_W){1'b1}}, 1'b1, {(OUT_W-1){1'b0}}};
      sat_hit = (v > vmax) || (v < vmin);
    end
  endfunction

  // ----------------------------------------------------- channel interfaces
  wire [NCH*IN_W-1:0]     head_a, head_b;
  wire [NCH*FRAME_W-1:0]  head_frame;
  wire [NCH-1:0]          head_last, head_valid, frame_open, res_full;
  wire [NCH-1:0]          flush_busy, out_valid_i, out_sat_i, sat_sticky_i;
  wire [NCH*OUT_W-1:0]    out_data_i;
  wire [NCH*FRAME_W-1:0]  out_frame_i;
  wire [NCH*CNT_W-1:0]    done_cnt_i, canc_cnt_i;
  wire [NCH-1:0]          take, res_push, res_sat;
  wire [NCH*OUT_W-1:0]    res_data;
  wire [NCH*FRAME_W-1:0]  res_frame;

  genvar gi;
  generate
    for (gi = 0; gi < NCH; gi = gi + 1) begin : ch
      d4_chan #(
        .IN_W(IN_W), .OUT_W(OUT_W), .FRAME_W(FRAME_W), .CNT_W(CNT_W),
        .Q_DEPTH(Q_DEPTH), .R_DEPTH(R_DEPTH)
      ) u_chan (
        .clk(clk), .rstn(rstn),
        .in_valid(in_valid[gi]), .in_ready(in_ready[gi]),
        .in_a(in_a[gi*IN_W +: IN_W]), .in_b(in_b[gi*IN_W +: IN_W]),
        .in_frame(in_frame[gi*FRAME_W +: FRAME_W]), .in_last(in_last[gi]),
        .take(take[gi]),
        .head_valid(head_valid[gi]),
        .head_a(head_a[gi*IN_W +: IN_W]),
        .head_b(head_b[gi*IN_W +: IN_W]),
        .head_frame(head_frame[gi*FRAME_W +: FRAME_W]),
        .head_last(head_last[gi]),
        .frame_open(frame_open[gi]),
        .res_push(res_push[gi]), .res_data(res_data[gi*OUT_W +: OUT_W]),
        .res_frame(res_frame[gi*FRAME_W +: FRAME_W]), .res_sat(res_sat[gi]),
        .out_ready(out_ready[gi]), .out_valid(out_valid_i[gi]),
        .out_data(out_data_i[gi*OUT_W +: OUT_W]),
        .out_frame(out_frame_i[gi*FRAME_W +: FRAME_W]),
        .out_sat(out_sat_i[gi]),
        .res_full(res_full[gi]), .q_full(),
        .cancel(cancel[gi]),
        .cancel_id(cancel_frame[gi*FRAME_W +: FRAME_W]),
        .cancel_ack(cancel_ack[gi]),
        .cancel_ignored(cancel_ignored[gi]),
        .flush_busy(flush_busy[gi]),
        .done_cnt(done_cnt_i[gi*CNT_W +: CNT_W]),
        .canc_cnt(canc_cnt_i[gi*CNT_W +: CNT_W]),
        .sat_sticky(sat_sticky_i[gi])
      );
    end
  endgenerate

  assign out_valid     = out_valid_i;
  assign out_data      = out_data_i;
  assign out_frame     = out_frame_i;
  assign out_sat       = out_sat_i;
  assign completed_cnt = done_cnt_i;
  assign cancelled_cnt = canc_cnt_i;
  assign sat_sticky    = sat_sticky_i;

  // ------------------------------------------------------------ arbitration
  // One item per cycle, round robin.  A channel is eligible when it has a
  // queued item, is not dropping a revoked frame, and either its result FIFO
  // has room or it is mid-frame and the head is not the frame's last item
  // (the last item produces the result, so it waits for room).
  reg  [CHW-1:0] rr_ptr;
  reg  [CHW-1:0] chosen;
  reg  [NCH-1:0] chosen_oh;
  reg            any_work;

  always @* begin : arb
    integer j;
    reg found;
    reg [CHW-1:0] idx;
    begin
      chosen_oh = {NCH{1'b0}};
      chosen    = {CHW{1'b0}};
      found     = 1'b0;
      for (j = 0; j < NCH; j = j + 1) begin
        idx = rr_ptr + j[CHW-1:0];
        if (!found && head_valid[idx] && !flush_busy[idx] &&
            ((res_full[idx] ? (frame_open[idx] & ~head_last[idx]) : 1'b1))) begin
          chosen_oh[idx] = 1'b1;
          chosen         = idx;
          found          = 1'b1;
        end
      end
      any_work = found;
    end
  end

  assign take = any_work ? chosen_oh : {NCH{1'b0}};

  // Selected head / accumulator fields.  Constant part-select indices keep
  // address arithmetic out of the datapath (no extra multipliers).
  reg  [IN_W-1:0]      sel_a;
  reg  [IN_W-1:0]      sel_b;
  reg  [FRAME_W-1:0]   sel_frame;
  reg                  sel_last;
  reg  signed [AW-1:0] sel_acc;

  always @* begin : sel_mux
    integer j;
    begin
      sel_a     = {IN_W{1'b0}};
      sel_b     = {IN_W{1'b0}};
      sel_frame = {FRAME_W{1'b0}};
      sel_last  = 1'b0;
      sel_acc   = {AW{1'b0}};
      for (j = 0; j < NCH; j = j + 1) begin
        if (chosen == j[CHW-1:0]) begin
          sel_a     = head_a[j*IN_W +: IN_W];
          sel_b     = head_b[j*IN_W +: IN_W];
          sel_frame = head_frame[j*FRAME_W +: FRAME_W];
          sel_last  = head_last[j];
          sel_acc   = acc[j*AW +: AW];
        end
      end
    end
  end

  wire signed [IN_W-1:0] mul_a = sel_a;
  wire signed [IN_W-1:0] mul_b = sel_b;
  wire signed [DW-1:0]   prod  = mul_a * mul_b;                 // ONE multiplier
  // A take that starts a frame ignores stale accumulator residue, which may
  // belong to a completed or a revoked frame.
  wire                   acc_clr = ~frame_open[chosen];
  wire signed [SW-1:0]   base_s  = acc_clr ? {SW{1'b0}} : sx_acc(sel_acc);
  wire signed [SW-1:0]   sum_s   = base_s + sx_prod(prod);      // ONE adder
  wire [OUT_W-1:0]       res_val = sat_data(sum_s);
  wire                   res_hit = sat_hit(sum_s);
  wire                   res_we  = any_work & sel_last;

  // Result fan-out to the selected channel (one-hot steer, no address math).
  reg  [NCH-1:0]          res_push_r, res_sat_r;
  reg  [NCH*OUT_W-1:0]    res_data_r;
  reg  [NCH*FRAME_W-1:0]  res_frame_r;

  always @* begin : result_comb
    integer j;
    begin
      res_push_r  = {NCH{1'b0}};
      res_sat_r   = {NCH{1'b0}};
      res_data_r  = {(NCH*OUT_W){1'b0}};
      res_frame_r = {(NCH*FRAME_W){1'b0}};
      for (j = 0; j < NCH; j = j + 1) begin
        if (res_we && (chosen == j[CHW-1:0])) begin
          res_push_r[j]                     = 1'b1;
          res_sat_r[j]                      = res_hit;
          res_data_r[j*OUT_W +: OUT_W]      = res_val;
          res_frame_r[j*FRAME_W +: FRAME_W] = sel_frame;
        end
      end
    end
  end

  assign res_push  = res_push_r;
  assign res_sat   = res_sat_r;
  assign res_data  = res_data_r;
  assign res_frame = res_frame_r;

  // --------------------------------------------------------- accumulator bank
  reg [NCH*AW-1:0] acc;

  genvar ga;
  generate
    for (ga = 0; ga < NCH; ga = ga + 1) begin : acc_bank
      always @(posedge clk) begin
        if (!rstn) acc[ga*AW +: AW] <= {AW{1'b0}};
        else if (any_work && (chosen == ga[CHW-1:0]))
          acc[ga*AW +: AW] <= sum_s[AW-1:0];
      end
    end
  endgenerate

  always @(posedge clk) begin
    if (!rstn) rr_ptr <= {CHW{1'b0}};
    else if (any_work) rr_ptr <= chosen + 1'b1;
  end

endmodule
`default_nettype wire
