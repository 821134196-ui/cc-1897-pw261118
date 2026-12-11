// ===========================================================================
// dual_target_frontend
//
// Master-side front end that broadcasts one request stream to two independent
// targets and merges their responses back into a single result stream.
//
// Behaviour
// ---------
// * Request issue
//     - One master request is presented to target A and target B with the SAME
//       transaction id, so the very same tid may be in flight in both targets
//       at the same time.
//     - The two request handshakes are independent: a request that one target
//       cannot accept yet is held in a one-entry dispatch slot until both
//       targets have taken it.  A slow target only delays the requests it has
//       not accepted; it never alters the other target's transaction.
//     - Each target has its own outstanding-transaction counter, limited to
//       MAX_OUTSTANDING (default 4).  A release and a new issue can happen in
//       the same cycle, so the limit is respected while throughput is kept.
//
// * Response return
//     - Each target has its own capture register; a response is tagged with
//       its originating target (m_rsp_target) and carries that target's own
//       tid, data and error flag.  A late or failed response from one target
//       therefore can never be mistaken for the other target's result, and an
//       error from one target never marks the other target's response.
//     - Responses are returned in each target's own request order (each
//       target's capture register is a single slot refilled only after its
//       content has been consumed).
//     - Only one response is presented to the master per cycle.  When both
//       targets have a response ready, they are served round-robin, so no
//       target can be starved.  A response that cannot be delivered this
//       cycle is held in its capture register (back-pressure, not dropped).
//       The output register holds a response while the master stalls.
//
// * Implementation
//     - Fully synchronous, synthesizable, no latches: every register is
//       written in the single clocked block and has an explicit reset value.
// ===========================================================================
`default_nettype none

module dual_target_frontend #(
    parameter int MAX_OUTSTANDING = 4,   // per target, >= 1
    parameter int TID_W           = 5,
    parameter int DATA_W          = 32
) (
    input  logic                 clk,
    input  logic                 rst_n,

    // master request
    input  logic                 m_req_valid,
    output logic                 m_req_ready,
    input  logic [TID_W-1:0]     m_req_tid,

    // master response
    output logic                 m_rsp_valid,
    input  logic                 m_rsp_ready,
    output logic [TID_W-1:0]     m_rsp_tid,
    output logic [DATA_W-1:0]    m_rsp_data,
    output logic                 m_rsp_error,
    output logic                 m_rsp_target,   // 0 = target A, 1 = target B

    // target A
    output logic                 a_req_valid,
    input  logic                 a_req_ready,
    output logic [TID_W-1:0]     a_req_tid,
    input  logic                 a_rsp_valid,
    output logic                 a_rsp_ready,
    input  logic [TID_W-1:0]     a_rsp_tid,
    input  logic [DATA_W-1:0]    a_rsp_data,
    input  logic                 a_rsp_error,

    // target B
    output logic                 b_req_valid,
    input  logic                 b_req_ready,
    output logic [TID_W-1:0]     b_req_tid,
    input  logic                 b_rsp_valid,
    output logic                 b_rsp_ready,
    input  logic [TID_W-1:0]     b_rsp_tid,
    input  logic [DATA_W-1:0]    b_rsp_data,
    input  logic                 b_rsp_error
);

    // -----------------------------------------------------------------------
    // entry layout: {error, target, tid, data}
    // -----------------------------------------------------------------------
    localparam int CNT_W   = $clog2(MAX_OUTSTANDING + 1);
    localparam int ENTRY_W = DATA_W + TID_W + 2;
    localparam int TGT_LSB = DATA_W + TID_W;
    localparam int ERR_LSB = DATA_W + TID_W + 1;

    localparam logic [CNT_W-1:0] MAX_C = MAX_OUTSTANDING[CNT_W-1:0];

    // -----------------------------------------------------------------------
    // Registers
    // -----------------------------------------------------------------------
    logic               disp_valid;      // a request is owed to a target
    logic [TID_W-1:0]   disp_tid;
    logic               disp_need_a;
    logic               disp_need_b;

    logic [CNT_W-1:0]   a_out;           // A transactions outstanding
    logic [CNT_W-1:0]   b_out;

    logic [ENTRY_W-1:0] a_cap;           // captured A response
    logic               a_cap_v;
    logic [ENTRY_W-1:0] b_cap;           // captured B response
    logic               b_cap_v;
    logic [ENTRY_W-1:0] out_q;           // response presented to master
    logic               out_v;
    logic               rr;              // next target to serve: 0 = A, 1 = B

    // -----------------------------------------------------------------------
    // Combinational helpers: response merge
    // -----------------------------------------------------------------------
    logic out_free, take_a, take_b, fill, free_a, free_b, load_a, load_b;

    assign out_free = ~out_v | m_rsp_ready;
    // round-robin arbitration between the two capture registers
    assign take_a   = out_free & a_cap_v & ((rr == 1'b0) | ~b_cap_v);
    assign take_b   = out_free & ~take_a & b_cap_v;
    assign fill     = take_a | take_b;

    // A capture slot is free when it is empty, or when its content is being
    // moved to the response port this cycle.  These conditions deliberately
    // depend on the register state only (never on a_rsp_valid / b_rsp_valid),
    // so the ready outputs cannot form a combinational loop with the target.
    assign free_a = ~a_cap_v | take_a;
    assign free_b = ~b_cap_v | take_b;

    // A response is accepted from a target whenever its capture slot is free
    // (empty or being forwarded).  Both targets therefore make progress
    // independently and never stall each other; collision on the single port
    // is resolved by the round-robin arbiter, with the loser's entry simply
    // remaining in its capture register (back-pressure, never dropped).
    assign load_a = a_rsp_valid & free_a;
    assign load_b = b_rsp_valid & free_b;

    assign a_rsp_ready = free_a;
    assign b_rsp_ready = free_b;

    assign m_rsp_valid  = out_v;
    assign m_rsp_error  = out_q[ERR_LSB];
    assign m_rsp_target = out_q[TGT_LSB];
    assign m_rsp_tid    = out_q[DATA_W +: TID_W];
    assign m_rsp_data   = out_q[0 +: DATA_W];

    // -----------------------------------------------------------------------
    // Combinational helpers: request dispatch
    // -----------------------------------------------------------------------
    logic              a_room, b_room, a_fire, b_fire, a_src_v, b_src_v;
    logic              accept;

    // a response accepted this cycle frees the corresponding slot for a new
    // request in the same cycle
    assign a_room = (a_out != MAX_C) | load_a;
    assign b_room = (b_out != MAX_C) | load_b;

    // A request is offered to a target only when either a fresh master
    // request is accepted on this cycle (dispatch slot empty) or the dispatch
    // slot still owes it.  m_req_ready depends on the dispatch register only
    // (not on the target handshakes), so there is no combinational path from
    // a_req_ready/b_req_ready back to m_req_ready and no request can be sent
    // to a target before (or twice instead of) the master handshake.
    assign a_src_v = disp_valid ? disp_need_a : accept;
    assign b_src_v = disp_valid ? disp_need_b : accept;

    assign a_req_valid = a_src_v & a_room;
    assign b_req_valid = b_src_v & b_room;
    assign a_req_tid   = disp_valid ? disp_tid : m_req_tid;
    assign b_req_tid   = disp_valid ? disp_tid : m_req_tid;

    assign a_fire = a_req_valid & a_req_ready;
    assign b_fire = b_req_valid & b_req_ready;

    // A new request is accepted as soon as the dispatch slot is empty.  This
    // costs at most one extra cycle when a target has actually back-pressured
    // a request; in the steady state (both targets always ready) the slot is
    // empty every cycle, so one request is accepted per clock.
    assign m_req_ready = ~disp_valid;
    assign accept      = m_req_valid & m_req_ready;

    // -----------------------------------------------------------------------
    // Sequential logic
    // -----------------------------------------------------------------------
    always_ff @(posedge clk) begin
        if (!rst_n) begin
            disp_valid  <= 1'b0;
            disp_tid    <= '0;
            disp_need_a <= 1'b0;
            disp_need_b <= 1'b0;

            a_out <= '0;
            b_out <= '0;

            a_cap_v <= 1'b0;
            a_cap   <= '0;
            b_cap_v <= 1'b0;
            b_cap   <= '0;
            out_v   <= 1'b0;
            out_q   <= '0;
            rr      <= 1'b0;
        end else begin
            // ---------------- response merge ----------------
            out_v <= fill | (out_v & ~m_rsp_ready);
            out_q <= fill ? (take_a ? a_cap : b_cap) : out_q;

            // capture registers self-refresh when not taken, load otherwise
            a_cap_v <= (a_cap_v & ~take_a) | load_a;
            a_cap   <= load_a ? {a_rsp_error, 1'b0, a_rsp_tid, a_rsp_data}
                              : a_cap;
            b_cap_v <= (b_cap_v & ~take_b) | load_b;
            b_cap   <= load_b ? {b_rsp_error, 1'b1, b_rsp_tid, b_rsp_data}
                              : b_cap;

            // round-robin pointer updates whenever a response is forwarded
            if (fill) rr <= take_a ? 1'b1 : 1'b0;

            // ---------------- outstanding counters ----------------
            // a slot may be freed and a new one taken in the same cycle, so
            // both events must be accounted for together
            a_out <= a_out + (a_fire ? 1'b1 : 1'b0) - (load_a ? 1'b1 : 1'b0);
            b_out <= b_out + (b_fire ? 1'b1 : 1'b0) - (load_b ? 1'b1 : 1'b0);

            // ---------------- request dispatch ----------------
            if (disp_valid) begin
                // finish the held request
                disp_need_a <= disp_need_a & ~a_fire;
                disp_need_b <= disp_need_b & ~b_fire;
                disp_valid  <= (disp_need_a & ~a_fire) | (disp_need_b & ~b_fire);
            end else if (accept) begin
                // fresh request: talk to both targets in this same cycle and
                // remember only the targets that did not take it
                disp_need_a <= ~a_fire;
                disp_need_b <= ~b_fire;
                disp_valid  <= ~a_fire | ~b_fire;
                disp_tid    <= m_req_tid;
            end
        end
    end

endmodule
`default_nettype wire
