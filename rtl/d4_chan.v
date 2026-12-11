// d4_chan.v
//
// One channel slice of dot4_mac: input item FIFO, result FIFO, frame state,
// cancellation engine, counters.  All state is synchronous with an active-low
// synchronous reset.  The shared MAC pops at most one item per cycle (take);
// dropping the queued remainder of a revoked frame happens without the MAC.
//
// Channel protocol
//   * Items of one frame are contiguous and end with in_last=1.  Frame ids on
//     a channel are unique while any of their items are in flight.
//   * An item is accepted when in_valid & in_ready, and is then queued.
//   * Every queued item is eventually either accumulated or dropped by a
//     revoke.  The result of a frame is written to the result FIFO one cycle
//     after its last item is accumulated and stays readable until read out.
//
// Cancellation (cancel + cancel_id)
//   * A frame is unconfirmed while it is accumulating or while any of its
//     items are still queued.  It becomes confirmed the cycle its result is
//     written into the result FIFO.
//   * A cancel for the open frame, or for a frame whose items are queued,
//     revokes it: the accumulator contribution is dropped, all queued items
//     carrying that id are discarded without the MAC, and no result is
//     produced.  cancel_ack pulses for one cycle when the frame's last item
//     has been discarded.
//   * A cancel for a confirmed frame (result already written), for an id not
//     present, or a second cancel while a revoke is still draining is
//     ignored: no ack, no side effect, and any completed result stays
//     readable.
//   * A revoke is not closed early if the id disappears from the head before
//     its last item: the producer must finish the revoked frame.
`timescale 1ns / 1ps
`default_nettype none

module d4_chan #(
    parameter integer IN_W    = 16,
    parameter integer OUT_W   = 32,
    parameter integer FRAME_W = 8,
    parameter integer CNT_W   = 16,
    parameter integer Q_DEPTH = 8,    // must be 8: cancel scans all entries
    parameter integer R_DEPTH = 2
) (
    input  wire                 clk,
    input  wire                 rstn,
    // host input side
    input  wire                 in_valid,
    output wire                 in_ready,
    input  wire [IN_W-1:0]      in_a,
    input  wire [IN_W-1:0]      in_b,
    input  wire [FRAME_W-1:0]   in_frame,
    input  wire                 in_last,
    // shared-MAC consume side
    input  wire                 take,
    output wire                 head_valid,
    output wire [IN_W-1:0]      head_a,
    output wire [IN_W-1:0]      head_b,
    output wire [FRAME_W-1:0]   head_frame,
    output wire                 head_last,
    output wire                 frame_open,
    // result side
    input  wire                 res_push,
    input  wire [OUT_W-1:0]     res_data,
    input  wire [FRAME_W-1:0]   res_frame,
    input  wire                 res_sat,
    input  wire                 out_ready,
    output wire                 out_valid,
    output wire [OUT_W-1:0]     out_data,
    output wire [FRAME_W-1:0]   out_frame,
    output wire                 out_sat,
    output wire                 res_full,
    output wire                 q_full,
    // cancel
    input  wire                 cancel,
    input  wire [FRAME_W-1:0]   cancel_id,
    output wire                 cancel_ack,
    output wire                 cancel_ignored,
    output wire                 flush_busy,
    // status
    output wire [CNT_W-1:0]     done_cnt,
    output wire [CNT_W-1:0]     canc_cnt,
    output wire                 sat_sticky
);

  localparam integer QW = (Q_DEPTH > 1) ? $clog2(Q_DEPTH) : 1;
  localparam integer RW = (R_DEPTH > 1) ? $clog2(R_DEPTH) : 1;
  localparam [QW:0] QDEP = Q_DEPTH;
  localparam [RW:0] RDEP = R_DEPTH;

  reg [IN_W-1:0]    qa [0:Q_DEPTH-1];
  reg [IN_W-1:0]    qb [0:Q_DEPTH-1];
  reg [FRAME_W-1:0] qf [0:Q_DEPTH-1];
  reg               ql [0:Q_DEPTH-1];
  reg [QW-1:0]      q_head, q_tail;
  reg [QW:0]        q_cnt;

  reg [OUT_W-1:0]   rd_data  [0:R_DEPTH-1];
  reg [FRAME_W-1:0] rd_frame [0:R_DEPTH-1];
  reg               rd_sat   [0:R_DEPTH-1];
  reg [RW-1:0]      r_head, r_tail;
  reg [RW:0]        r_cnt;

  reg               frame_open_r;
  reg [FRAME_W-1:0] open_id;
  reg               rev_r;
  reg [FRAME_W-1:0] rev_id;
  reg               ack_r;

  reg [CNT_W-1:0]   done_cnt_r, canc_cnt_r;
  reg               sat_sticky_r;

  wire q_empty  = (q_cnt == 0);
  wire q_full_w = (q_cnt == QDEP);
  wire r_empty  = (r_cnt == 0);
  wire r_full_w = (r_cnt == RDEP);

  assign head_valid = ~q_empty;
  assign frame_open = frame_open_r;
  assign res_full   = r_full_w;
  assign q_full     = q_full_w;
  assign out_valid  = ~r_empty;
  assign cancel_ack = ack_r;
  assign done_cnt   = done_cnt_r;
  assign canc_cnt   = canc_cnt_r;
  assign sat_sticky = sat_sticky_r;

  assign head_a     = qa[q_head];
  assign head_b     = qb[q_head];
  assign head_frame = qf[q_head];
  assign head_last  = ql[q_head];

  assign out_data   = rd_data[r_head];
  assign out_frame  = rd_frame[r_head];
  assign out_sat    = rd_sat[r_head];

  // ----------------------------------------------------- cancel detection
  // Is the id present in the accumulator or anywhere in the queue?  Q_DEPTH
  // is fixed at 8, so the scan is a fixed eight-entry lookup.
  wire open_match = frame_open_r & (cancel_id == open_id);

  // Every queue entry is compared with the cancel id; the entry is live when
  // its distance from the head is below the current occupancy.
  wire [7:0] q_match;
  genvar gq;
  generate
    for (gq = 0; gq < 8; gq = gq + 1) begin : qscan
      wire [QW-1:0] idx = q_head + gq[QW-1:0];
      assign q_match[gq] = (gq[QW:0] < q_cnt) && (qf[idx] == cancel_id);
    end
  endgenerate
  wire q_scan_hit = |q_match;

  // A cancel revokes only an unconfirmed frame: its id is in the accumulator
  // or in the queue.  A frame whose result has already been written is no
  // longer present in either, so its cancel is ignored.  A revoke already
  // draining also makes further cancels ignored.
  wire cancel_hit  = (open_match | q_scan_hit) & ~rev_r;
  wire cancel_now  = cancel & cancel_hit;
  assign cancel_ignored = cancel & ~cancel_now;

  // Head item of the frame being revoked.  A cancel in this cycle takes
  // priority over a take: the item is dropped instead of accumulated, so the
  // result is not written for a frame that was revoked before it completed.
  wire [FRAME_W-1:0] target_id = rev_r ? rev_id : cancel_id;
  wire head_match = head_valid & (head_frame == target_id);
  wire drop_head  = head_match & (rev_r | cancel_now);

  // The MAC must not consume an item that is being revoked.
  assign flush_busy = drop_head;

  wire rev_pop = drop_head;
  wire rev_end = rev_pop & head_last;

  wire take_eff = take & head_valid & ~flush_busy;
  wire q_push   = in_valid & in_ready;
  wire q_pop    = head_valid & (take | rev_pop);
  wire r_pop    = out_valid & out_ready;

  assign in_ready = ~q_full_w | q_pop;

  always @(posedge clk) begin
    if (!rstn) begin
      q_head     <= {QW{1'b0}};
      q_tail     <= {QW{1'b0}};
      q_cnt      <= {(QW+1){1'b0}};
      r_head     <= {RW{1'b0}};
      r_tail     <= {RW{1'b0}};
      r_cnt      <= {(RW+1){1'b0}};
      frame_open_r <= 1'b0;
      open_id    <= {FRAME_W{1'b0}};
      rev_r      <= 1'b0;
      rev_id     <= {FRAME_W{1'b0}};
      ack_r      <= 1'b0;
      done_cnt_r <= {CNT_W{1'b0}};
      canc_cnt_r <= {CNT_W{1'b0}};
      sat_sticky_r <= 1'b0;
    end else begin
      ack_r <= rev_end;

      // input FIFO
      if (q_push) begin
        qa[q_tail] <= in_a;
        qb[q_tail] <= in_b;
        qf[q_tail] <= in_frame;
        ql[q_tail] <= in_last;
      end
      if (q_pop) q_head <= q_head + 1'b1;
      if (q_push) q_tail <= q_tail + 1'b1;
      if (q_push && !q_pop)      q_cnt <= q_cnt + 1'b1;
      else if (q_pop && !q_push) q_cnt <= q_cnt - 1'b1;

      // result FIFO
      if (res_push) begin
        rd_data[r_tail]  <= res_data;
        rd_frame[r_tail] <= res_frame;
        rd_sat[r_tail]   <= res_sat;
      end
      if (r_pop) r_head <= r_head + 1'b1;
      if (res_push) r_tail <= r_tail + 1'b1;
      if (res_push && !r_pop)      r_cnt <= r_cnt + 1'b1;
      else if (r_pop && !res_push) r_cnt <= r_cnt - 1'b1;

      // revoke bookkeeping: open for the frame's lifetime, closed when its
      // last item has been discarded.
      if (cancel_now) begin
        // A revoke can open and close in the same cycle when the only
        // remaining item is the revoked frame's last one.
        rev_r  <= ~rev_end;
        rev_id <= cancel_id;
      end else if (rev_end) begin
        rev_r  <= 1'b0;
      end

      // frame state.  A revoke clears the accumulator context: immediately
      // when it targets the open frame, or when its last item has been
      // dropped (the first item of a queued frame may have been taken in the
      // cancel cycle itself).
      if (cancel_now && open_match) frame_open_r <= 1'b0;
      else if (rev_end && frame_open_r && (open_id == rev_id)) frame_open_r <= 1'b0;
      else if (take_eff) begin
        frame_open_r <= ~head_last;
        open_id      <= head_frame;
      end

      // counters
      if (res_push) begin
        done_cnt_r <= done_cnt_r + 1'b1;
        if (res_sat) sat_sticky_r <= 1'b1;
      end
      if (rev_end) canc_cnt_r <= canc_cnt_r + 1'b1;
    end
  end

endmodule
`default_nettype wire
