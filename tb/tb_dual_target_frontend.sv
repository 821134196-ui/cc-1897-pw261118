`timescale 1ns/1ps

// Self-checking testbench for dual_target_frontend.
//
// Targets A and B are cycle-accurate models: they accept requests when
// req_ready is high (optionally gapped), return responses strictly in
// request order after a programmable latency, and can inject errors
// independently.  All checking happens in one clocked monitor process so
// that ordering between reference-model updates and checks is deterministic.

module tb_dual_target_frontend;

    localparam int MAX_OUT = 4;
    localparam int TID_W   = 4;
    localparam int DATA_W  = 16;
    localparam int QDEPTH  = 8;
    localparam int EXPD    = 512;

    logic clk = 0;
    logic rst_n = 0;
    always #5 clk = ~clk;

    logic             m_req_valid, m_req_ready;
    logic [TID_W-1:0] m_req_tid;
    logic             m_rsp_valid, m_rsp_ready;
    logic [TID_W-1:0] m_rsp_tid;
    logic [DATA_W-1:0] m_rsp_data;
    logic             m_rsp_error, m_rsp_target;

    logic             a_req_valid, a_req_ready;
    logic [TID_W-1:0] a_req_tid;
    logic             a_rsp_valid, a_rsp_ready;
    logic [TID_W-1:0] a_rsp_tid;
    logic [DATA_W-1:0] a_rsp_data;
    logic             a_rsp_error;

    logic             b_req_valid, b_req_ready;
    logic [TID_W-1:0] b_req_tid;
    logic             b_rsp_valid, b_rsp_ready;
    logic [TID_W-1:0] b_rsp_tid;
    logic [DATA_W-1:0] b_rsp_data;
    logic             b_rsp_error;

    dual_target_frontend #(
        .MAX_OUTSTANDING(MAX_OUT), .TID_W(TID_W), .DATA_W(DATA_W)
    ) dut (
        .clk(clk), .rst_n(rst_n),
        .m_req_valid(m_req_valid), .m_req_ready(m_req_ready), .m_req_tid(m_req_tid),
        .m_rsp_valid(m_rsp_valid), .m_rsp_ready(m_rsp_ready), .m_rsp_tid(m_rsp_tid),
        .m_rsp_data(m_rsp_data), .m_rsp_error(m_rsp_error), .m_rsp_target(m_rsp_target),
        .a_req_valid(a_req_valid), .a_req_ready(a_req_ready), .a_req_tid(a_req_tid),
        .a_rsp_valid(a_rsp_valid), .a_rsp_ready(a_rsp_ready), .a_rsp_tid(a_rsp_tid),
        .a_rsp_data(a_rsp_data), .a_rsp_error(a_rsp_error),
        .b_req_valid(b_req_valid), .b_req_ready(b_req_ready), .b_req_tid(b_req_tid),
        .b_rsp_valid(b_rsp_valid), .b_rsp_ready(b_rsp_ready), .b_rsp_tid(b_rsp_tid),
        .b_rsp_data(b_rsp_data), .b_rsp_error(b_rsp_error)
    );

    // -----------------------------------------------------------------------
    // Scenario knobs
    // -----------------------------------------------------------------------
    integer lat_a = 2;
    integer lat_b = 2;
    logic   fault_a = 0;
    logic   fault_b = 0;
    integer bp_a = 0;          // target A withholds ready 1 cycle every bp_a
    integer bp_b = 0;

    // -----------------------------------------------------------------------
    // Target A model
    // -----------------------------------------------------------------------
    logic [DATA_W-1:0] aq_dat [0:QDEPTH-1];
    logic              aq_err [0:QDEPTH-1];
    integer            aq_del [0:QDEPTH-1];
    logic [TID_W-1:0]  aq_tid [0:QDEPTH-1];
    integer            aq_w = 0, aq_r = 0, aq_n = 0;
    integer            a_acc = 0;
    integer            a_bp_ph = 0;

    // ready phase updated on the falling edge: sampled cleanly at the rising
    // edge that the DUT and the model both use
    always @(negedge clk) begin
        if (bp_a == 0) a_bp_ph <= 0;
        else           a_bp_ph <= (a_bp_ph + 1) % bp_a;
    end
    assign a_req_ready = (bp_a == 0) ? 1'b1 : (a_bp_ph != 0);
    assign a_rsp_valid = (aq_n != 0) && (aq_del[aq_r] == 0);
    assign a_rsp_tid   = aq_tid[aq_r];
    assign a_rsp_data  = aq_dat[aq_r];
    assign a_rsp_error = aq_err[aq_r];

    always @(posedge clk) begin
        if (!rst_n) begin
            aq_w <= 0; aq_r <= 0; aq_n <= 0; a_acc <= 0;
        end else begin
            // age all pending entries (blocking: the response-decision below
            // in this same cycle sees the aged value)
            for (int j = 0; j < QDEPTH; j++) begin
                if (aq_del[j] > 0) aq_del[j] = aq_del[j] - 1;
            end
            aq_n <= aq_n
                    + ((a_req_valid && a_req_ready) ? 1 : 0)
                    - ((a_rsp_valid && a_rsp_ready) ? 1 : 0);
            if (a_rsp_valid && a_rsp_ready) begin
                aq_r <= (aq_r + 1) % QDEPTH;
            end
            if (a_req_valid && a_req_ready) begin
                aq_tid[aq_w] <= a_req_tid;
                aq_dat[aq_w] <= a_req_tid + 16'h0100;
                aq_err[aq_w] <= fault_a && ((a_acc % 3) == 0);
                aq_del[aq_w] = lat_a;
                aq_w <= (aq_w + 1) % QDEPTH;
                a_acc <= a_acc + 1;
            end
        end
    end

    // -----------------------------------------------------------------------
    // Target B model
    // -----------------------------------------------------------------------
    logic [DATA_W-1:0] bq_dat [0:QDEPTH-1];
    logic              bq_err [0:QDEPTH-1];
    logic [TID_W-1:0]  bq_tid [0:QDEPTH-1];
    integer            bq_del [0:QDEPTH-1];
    integer            bq_w = 0, bq_r = 0, bq_n = 0;
    integer            b_acc = 0;
    integer            b_bp_ph = 0;

    always @(negedge clk) begin
        if (bp_b == 0) b_bp_ph <= 0;
        else           b_bp_ph <= (b_bp_ph + 1) % bp_b;
    end
    assign b_req_ready = (bp_b == 0) ? 1'b1 : (b_bp_ph != 0);
    assign b_rsp_valid = (bq_n != 0) && (bq_del[bq_r] == 0);
    assign b_rsp_tid   = bq_tid[bq_r];
    assign b_rsp_data  = bq_dat[bq_r];
    assign b_rsp_error = bq_err[bq_r];

    always @(posedge clk) begin
        if (!rst_n) begin
            bq_w <= 0; bq_r <= 0; bq_n <= 0; b_acc <= 0;
        end else begin
            for (int j = 0; j < QDEPTH; j++) begin
                if (bq_del[j] > 0) bq_del[j] = bq_del[j] - 1;
            end
            bq_n <= bq_n
                    + ((b_req_valid && b_req_ready) ? 1 : 0)
                    - ((b_rsp_valid && b_rsp_ready) ? 1 : 0);
            if (b_rsp_valid && b_rsp_ready) begin
                bq_r <= (bq_r + 1) % QDEPTH;
            end
            if (b_req_valid && b_req_ready) begin
                bq_tid[bq_w] <= b_req_tid;
                bq_dat[bq_w] <= b_req_tid + 16'h0200;
                bq_err[bq_w] <= fault_b && ((b_acc % 4) == 1);
                bq_del[bq_w] = lat_b;
                bq_w <= (bq_w + 1) % QDEPTH;
                b_acc <= b_acc + 1;
            end
        end
    end

    // -----------------------------------------------------------------------
    // Reference model + checker (single clocked process)
    // -----------------------------------------------------------------------
    logic [TID_W-1:0]  e_tid_a [0:EXPD-1];
    logic [DATA_W-1:0] e_dat_a [0:EXPD-1];
    logic              e_err_a [0:EXPD-1];
    logic [TID_W-1:0]  e_tid_b [0:EXPD-1];
    logic [DATA_W-1:0] e_dat_b [0:EXPD-1];
    logic              e_err_b [0:EXPD-1];
    integer wr_a = 0, rd_a = 0, wr_b = 0, rd_b = 0;
    integer a_iss_idx = 0, b_iss_idx = 0;
    integer a_cur = 0, b_cur = 0;
    integer max_a = 0, max_b = 0;
    integer checks = 0, errors = 0;
    integer last_rsp_cyc = -1;
    integer cyc_cnt = 0;
    always @(negedge clk) cyc_cnt = cyc_cnt + 1;
    integer issue_count = 0;

    always @(posedge clk) begin
        if (rst_n) begin
            // ---- 1. master accept: append reference entries ---------------
            if (m_req_valid && m_req_ready) begin
                e_tid_a[wr_a] = m_req_tid;
                e_dat_a[wr_a] = m_req_tid + 16'h0100;
                e_err_a[wr_a] = fault_a && ((wr_a % 3) == 0);
                wr_a = wr_a + 1;
                e_tid_b[wr_b] = m_req_tid;
                e_dat_b[wr_b] = m_req_tid + 16'h0200;
                e_err_b[wr_b] = fault_b && ((wr_b % 4) == 1);
                wr_b = wr_b + 1;
                issue_count = issue_count + 1;
            end

            // ---- 2. target issue order and outstanding limits ------------
            if (a_req_valid && a_req_ready) begin
                if (a_iss_idx >= wr_a) begin
                    $display("ERROR[%0t] A issued more requests than master", $time);
                    errors = errors + 1;
                end else if (a_req_tid !== e_tid_a[a_iss_idx]) begin
                    $display("ERROR[%0t] A issue tid=%h expected %h",
                             $time, a_req_tid, e_tid_a[a_iss_idx]);
                    errors = errors + 1;
                end
                a_iss_idx = a_iss_idx + 1;
            end
            if (a_rsp_valid && a_rsp_ready) a_cur = a_cur - 1;
            // issue after return so a same-cycle retire/replace pair nets out
            if (a_req_valid && a_req_ready) a_cur = a_cur + 1;
            if (a_cur > max_a) max_a = a_cur;
            if (a_cur > MAX_OUT) begin
                $display("ERROR[%0t] A outstanding %0d > %0d", $time, a_cur, MAX_OUT);
                errors = errors + 1;
            end

            if (b_req_valid && b_req_ready) begin
                if (b_iss_idx >= wr_b) begin
                    $display("ERROR[%0t] B issued more requests than master", $time);
                    errors = errors + 1;
                end else if (b_req_tid !== e_tid_b[b_iss_idx]) begin
                    $display("ERROR[%0t] B issue tid=%h expected %h",
                             $time, b_req_tid, e_tid_b[b_iss_idx]);
                    errors = errors + 1;
                end
                b_iss_idx = b_iss_idx + 1;
            end
            if (b_rsp_valid && b_rsp_ready) b_cur = b_cur - 1;
            if (b_req_valid && b_req_ready) b_cur = b_cur + 1;
            if (b_cur > max_b) max_b = b_cur;
            if (b_cur > MAX_OUT) begin
                $display("ERROR[%0t] B outstanding %0d > %0d", $time, b_cur, MAX_OUT);
                errors = errors + 1;
            end

            // ---- 3. master responses ------------------------------------
            if (m_rsp_valid && m_rsp_ready) begin
                checks = checks + 1;
                if (m_rsp_target === 1'b0) begin
                    if (rd_a >= wr_a) begin
                        $display("ERROR[%0t] unexpected A response tid=%h", $time, m_rsp_tid);
                        errors = errors + 1;
                    end else if (m_rsp_tid !== e_tid_a[rd_a] ||
                                 m_rsp_data !== e_dat_a[rd_a] ||
                                 m_rsp_error !== e_err_a[rd_a]) begin
                        $display("ERROR[%0t] A mismatch got tid=%h dat=%h err=%b ; expect tid=%h dat=%h err=%b",
                                 $time, m_rsp_tid, m_rsp_data, m_rsp_error,
                                 e_tid_a[rd_a], e_dat_a[rd_a], e_err_a[rd_a]);
                        errors = errors + 1;
                    end
                    rd_a = rd_a + 1;
                end else if (m_rsp_target === 1'b1) begin
                    if (rd_b >= wr_b) begin
                        $display("ERROR[%0t] unexpected B response tid=%h", $time, m_rsp_tid);
                        errors = errors + 1;
                    end else if (m_rsp_tid !== e_tid_b[rd_b] ||
                                 m_rsp_data !== e_dat_b[rd_b] ||
                                 m_rsp_error !== e_err_b[rd_b]) begin
                        $display("ERROR[%0t] B mismatch got tid=%h dat=%h err=%b ; expect tid=%h dat=%h err=%b",
                                 $time, m_rsp_tid, m_rsp_data, m_rsp_error,
                                 e_tid_b[rd_b], e_dat_b[rd_b], e_err_b[rd_b]);
                        errors = errors + 1;
                    end
                    rd_b = rd_b + 1;
                end else begin
                    $display("ERROR[%0t] response target is X", $time);
                    errors = errors + 1;
                end
                // one response per cycle is structural (single port), but
                // record the cycle to make accidental double-drive visible
                if (last_rsp_cyc == cyc_cnt) begin
                    $display("ERROR[%0t] two responses in one cycle", $time);
                    errors = errors + 1;
                end
                last_rsp_cyc = cyc_cnt;
            end
        end
    end

    // -----------------------------------------------------------------------
    // Master driver
    // -----------------------------------------------------------------------
    logic [TID_W-1:0] tid_counter = 0;
    logic mrsp_stall_en = 0;
    integer mrsp_stall_cnt = 0;

    // optional master response back-pressure
    always @(negedge clk) begin
        if (rst_n && mrsp_stall_en) begin
            if (mrsp_stall_cnt == 2) begin
                m_rsp_ready <= 0;
                mrsp_stall_cnt <= 0;
            end else begin
                m_rsp_ready <= 1;
                mrsp_stall_cnt <= mrsp_stall_cnt + 1;
            end
        end else begin
            m_rsp_ready <= 1;
        end
    end

    // issue one request and wait for its handshake; tid advances afterwards
    task automatic issue_one;
        begin
            @(negedge clk);
            m_req_valid = 1;
            m_req_tid   = tid_counter;
            @(posedge clk);
            while (!m_req_ready) begin
                @(negedge clk);
                @(posedge clk);
            end
            // accepted at this posedge; keep valid for the next request
            tid_counter <= tid_counter + 1'b1;
        end
    endtask

    task automatic issue(input integer n, input integer gap);
        begin
            repeat (gap) @(negedge clk);
            for (int j = 0; j < n; j++) begin
                issue_one();
                for (int g = 0; g < gap; g++) @(negedge clk);
            end
            @(negedge clk);
            m_req_valid = 0;
        end
    endtask

    task automatic drain(input integer timeout_cycles);
        integer g;
        begin
            m_req_valid = 0;
            g = 0;
            while ((rd_a < wr_a || rd_b < wr_b) && g < timeout_cycles) begin
                @(negedge clk);
                g++;
            end
            if (rd_a < wr_a || rd_b < wr_b) begin
                $display("ERROR: drain timeout rd_a=%0d/%0d rd_b=%0d/%0d",
                         rd_a, wr_a, rd_b, wr_b);
                errors = errors + 1;
            end
            repeat (4) @(negedge clk);
        end
    endtask

    task automatic scenario(input string name, input integer n, input integer gap,
                            input integer la, input integer lb,
                            input logic fa, input logic fb,
                            input integer bpa, input integer bpb);
        begin
            $display("--- %s ---", name);
            lat_a = la; lat_b = lb; fault_a = fa; fault_b = fb;
            bp_a = bpa; bp_b = bpb;
            issue(n, gap);
            drain(600);
            bp_a = 0; bp_b = 0;
        end
    endtask

    // -----------------------------------------------------------------------
    // Main sequence
    // -----------------------------------------------------------------------
    integer same_tid_events = 0;

    initial begin
        m_req_valid = 0; m_req_tid = 0; m_rsp_ready = 1;
        repeat (5) @(negedge clk);
        rst_n = 1;
        repeat (2) @(negedge clk);

        scenario("T1 nominal",              32, 0, 2, 2, 0, 0, 0, 0);
        scenario("T2 A slow / B fast",      24, 0, 8, 1, 0, 0, 0, 0);
        scenario("T3 B errors",             24, 0, 2, 3, 0, 1, 0, 0);
        scenario("T4 A errors",             24, 0, 3, 2, 1, 0, 0, 0);
        scenario("T5 both fault",           32, 0, 4, 5, 1, 1, 0, 0);
        scenario("T6 A req back-pressure",  24, 0, 2, 1, 0, 0, 4, 0);
        scenario("T7 B req back-pressure",  24, 0, 1, 2, 0, 0, 0, 4);
        scenario("T8 saturated slow",       64, 0, 6, 6, 0, 0, 0, 0);
        scenario("T9 gapped",               24, 2, 3, 3, 0, 0, 0, 0);

        $display("--- T10 master back-pressure ---");
        lat_a = 1; lat_b = 1; fault_a = 0; fault_b = 0; bp_a = 0; bp_b = 0;
        mrsp_stall_en = 1;
        issue(24, 0);
        drain(600);
        mrsp_stall_en = 0;
        repeat (2) @(negedge clk);

        // same tid genuinely outstanding in both targets, with both erroring
        // so the A error cannot be confused with the B result either
        $display("--- T11 same tid in both targets ---");
        lat_a = 12; lat_b = 12; fault_a = 1; fault_b = 1;
        issue(1, 0);
        repeat (2) @(negedge clk);
        if (aq_n == 1 && bq_n == 1 && aq_tid[aq_r] === bq_tid[bq_r]) begin
            $display("  confirmed tid %h outstanding in both targets", aq_tid[aq_r]);
            same_tid_events = same_tid_events + 1;
        end else begin
            $display("ERROR: expected same tid in both targets (a_n=%0d/%h b_n=%0d/%h)",
                     aq_n, aq_tid[aq_r], bq_n, bq_tid[bq_r]);
            errors = errors + 1;
        end
        drain(600);

        // ---- T12: steady-state response-port utilisation --------------
        // Both targets answer in 1 cycle and the master issues back-to-back,
        // so the only structural limit is the single response port.  Once the
        // pipeline is primed, the port must be busy every cycle.
        $display("--- T12 steady-state throughput ---");
        lat_a = 1; lat_b = 1; fault_a = 0; fault_b = 0; bp_a = 0; bp_b = 0;
        mrsp_stall_en = 0;
        begin
            integer busy = 0, window = 0, started = 0;
            fork
                issue(64, 0);
                begin
                    // prime, then sample a 40-cycle window mid-stream
                    repeat (12) @(negedge clk);
                    started = 1;
                    for (int w = 0; w < 40; w++) begin
                        @(negedge clk);
                        window++;
                        if (m_rsp_valid && m_rsp_ready) busy++;
                    end
                end
            join
            $display("steady window %0d cycles, response port busy %0d cycles", window, busy);
            if (busy < window) begin
                $display("ERROR: response port not saturated in steady state (%0d/%0d)",
                         busy, window);
                errors++;
            end
        end
        drain(600);

        repeat (10) @(negedge clk);
        $display("==========================================================");
        $display("responses checked=%0d  errors=%0d", checks, errors);
        $display("issued=%0d  A iss=%0d ret=%0d max_out=%0d | B iss=%0d ret=%0d max_out=%0d",
                 issue_count, a_iss_idx, rd_a, max_a,
                 b_iss_idx, rd_b, max_b);
        $display("same-tid observations=%0d", same_tid_events);
        if (errors == 0 && checks == wr_a + wr_b &&
            a_iss_idx == wr_a && b_iss_idx == wr_b &&
            rd_a == wr_a && rd_b == wr_b)
            $display("TEST PASSED");
        else
            $display("TEST FAILED");
        $finish;
    end

    initial begin
        #600000;
        $display("TIMEOUT");
        $finish;
    end

    initial begin
        $dumpfile("tb_dual_target_frontend.vcd");
        $dumpvars(0, tb_dual_target_frontend);
    end

endmodule
