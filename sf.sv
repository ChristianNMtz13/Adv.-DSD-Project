// Top-level for Nexys 4 DDR
//
// Controls:
//   SW[1:0] - select test case (0-3)
//   SW[3:2] - select result element to view (00=C[0][0] … 11=C[1][1])
//   BTNC    - start computation (debounced, rising-edge detected)
//   BTNL    - synchronous reset
//
// Outputs:
//   LED[0]  - busy (computation in progress)
//   LED[1]  - result ready (latched until next start)
//   LED[3:2]- mirrors SW[3:2] (shows which element you're viewing)
//   7-seg   - 8 hex digits of selected C element, or '--------' if no result yet
module top_matmul (
    input  logic        clk,     // E3, 100 MHz
    input  logic        btnC,    // N17, center button: start
    input  logic        btnL,    // P17, left button:   reset
    input  logic [3:0]  sw,      // J15/L16/M13/R15
    output logic [3:0]  led,     // H17/K15/J13/N14
    output logic [7:0]  an,      // 7-seg anodes (active low)
    output logic [6:0]  seg      // 7-seg segments (active low)
);
    localparam N      = 2;
    localparam DATA_W = 8;
    localparam ACC_W  = 32;

    // ── Reset synchronizer (btnL = active-high reset) ──────────────
    logic rst_n;
    logic [2:0] rst_shift;
    always_ff @(posedge clk)
        rst_shift <= {rst_shift[1:0], btnL};
    assign rst_n = ~rst_shift[2];   // active-low, 3-cycle sync delay

    // ── Button debounce + rising-edge detect ───────────────────────
    logic btn_clean, btn_prev, start_pulse;

    debounce #(.CYCLES(500_000)) u_deb (
        .clk       (clk),
        .rst_n     (rst_n),
        .btn_raw   (btnC),
        .btn_clean (btn_clean)
    );

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            btn_prev    <= 1'b0;
            start_pulse <= 1'b0;
        end else begin
            btn_prev    <= btn_clean;
            start_pulse <= btn_clean & ~btn_prev;   // rising edge only
        end
    end

    // ── ROM: test matrix pairs ─────────────────────────────────────
    logic [DATA_W-1:0] A [0:N-1][0:N-1];
    logic [DATA_W-1:0] B [0:N-1][0:N-1];

    rom_matrices #(.DATA_W(DATA_W), .N(N)) u_rom (
        .sel (sw[1:0]),
        .A   (A),
        .B   (B)
    );

    // ── Matrix multiply FSM ────────────────────────────────────────
    logic [ACC_W-1:0] C [0:N-1][0:N-1];
    logic valid, busy;

    matmul_fsm #(.N(N), .DATA_W(DATA_W), .ACC_W(ACC_W)) u_fsm (
        .clk   (clk),
        .rst_n (rst_n),
        .start (start_pulse),
        .A     (A),
        .B     (B),
        .C     (C),
        .valid (valid),
        .busy  (busy)
    );

    // ── Result-ready latch (set on valid, clear on new start) ──────
    logic result_ready;
    always_ff @(posedge clk or negedge rst_n) begin
        if      (!rst_n)      result_ready <= 1'b0;
        else if (valid)       result_ready <= 1'b1;
        else if (start_pulse) result_ready <= 1'b0;
    end

    // ── Element select mux ─────────────────────────────────────────
    // SW[3:2]: 00=C[0][0], 01=C[0][1], 10=C[1][0], 11=C[1][1]
    logic [ACC_W-1:0] disp_val;
    always_comb begin
        case (sw[3:2])
            2'b00: disp_val = C[0][0];
            2'b01: disp_val = C[0][1];
            2'b10: disp_val = C[1][0];
            2'b11: disp_val = C[1][1];
            default: disp_val = '0;
        endcase
    end

    // ── 7-segment display ──────────────────────────────────────────
    seg7_driver u_seg7 (
        .clk   (clk),
        .rst_n (rst_n),
        .show  (result_ready),
        .value (disp_val),
        .an    (an),
        .seg   (seg)
    );

    // ── LED indicators ─────────────────────────────────────────────
    assign led[0]   = busy;
    assign led[1]   = result_ready;
    assign led[3:2] = sw[3:2];   // show active element select

endmodule

// Multiplexed 8-digit 7-segment display driver for Nexys 4 DDR.
//
// Segment mapping (active low, matches Digilent master XDC):
//   seg[0]=CA(a/top)  seg[1]=CB  seg[2]=CC  seg[3]=CD
//   seg[4]=CE         seg[5]=CF  seg[6]=CG(g/middle)
//
// show=0 → all digits display '-' (dash, only middle segment)
// show=1 → 32-bit 'value' displayed as 8 hex digits
module seg7_driver (
    input  logic        clk,
    input  logic        rst_n,
    input  logic        show,       // 0=dashes, 1=show hex value
    input  logic [31:0] value,
    output logic [7:0]  an,         // anodes, active low
    output logic [6:0]  seg         // segments, active low
);
    // ── Clock divider: 100 MHz → ~1 kHz per digit ──────────────────
    localparam CLK_DIV = 100_000;
    logic [16:0] div_cnt;
    logic        tick;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n)                         div_cnt <= '0;
        else if (div_cnt == 17'(CLK_DIV-1)) div_cnt <= '0;
        else                                div_cnt <= div_cnt + 1;
    end
    assign tick = (div_cnt == 17'(CLK_DIV-1));

    // ── Digit counter (cycles 0-7) ──────────────────────────────────
    logic [2:0] digit_sel;
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) digit_sel <= '0;
        else if (tick) digit_sel <= digit_sel + 1;
    end

    // ── Anode decode (active low one-hot) ──────────────────────────
    assign an = ~(8'h01 << digit_sel);

    // ── Nibble select (digit 0 = rightmost = LSB) ──────────────────
    logic [3:0] nibble;
    always_comb begin
        case (digit_sel)
            3'd0: nibble = value[3:0];
            3'd1: nibble = value[7:4];
            3'd2: nibble = value[11:8];
            3'd3: nibble = value[15:12];
            3'd4: nibble = value[19:16];
            3'd5: nibble = value[23:20];
            3'd6: nibble = value[27:24];
            3'd7: nibble = value[31:28];
            default: nibble = 4'h0;
        endcase
    end

    // ── 7-segment decode (active low, {CG,CF,CE,CD,CC,CB,CA}) ──────
    always_comb begin
        if (!show) begin
            seg = 7'h3F;   // dash: only middle segment (CG) ON
        end else begin
            case (nibble)
                4'h0: seg = 7'h40;   // 0
                4'h1: seg = 7'h79;   // 1
                4'h2: seg = 7'h24;   // 2
                4'h3: seg = 7'h30;   // 3
                4'h4: seg = 7'h19;   // 4
                4'h5: seg = 7'h12;   // 5
                4'h6: seg = 7'h02;   // 6
                4'h7: seg = 7'h78;   // 7
                4'h8: seg = 7'h00;   // 8
                4'h9: seg = 7'h10;   // 9
                4'ha: seg = 7'h08;   // A
                4'hb: seg = 7'h03;   // b
                4'hc: seg = 7'h46;   // C
                4'hd: seg = 7'h21;   // d
                4'he: seg = 7'h06;   // E
                4'hf: seg = 7'h0E;   // F
                default: seg = 7'h7F; // blank
            endcase
        end
    end
endmodule

// Iterative 2×2 matrix multiplier.
//
// Architecture: 4-state FSM drives a single mac_unit across 3 nested
// counters (row, col, k). One additional LATCH state per element is
// needed to capture the MAC's registered output before moving on.
//
// Cycle budget for 2×2 (N=2):
//   4 elements × (N=2 COMPUTE cycles + 1 LATCH cycle) + 1 DONE = 13 cycles
//
// State transition diagram:
//   IDLE ──start──▶ COMPUTE ──last_k──▶ LATCH ──more elements──▶ COMPUTE
//                                            └──all done──▶ DONE ──▶ IDLE
module matmul_fsm #(
    parameter N      = 2,
    parameter DATA_W = 8,
    parameter ACC_W  = 32
)(
    input  logic                      clk,
    input  logic                      rst_n,
    input  logic                      start,    // one-cycle pulse
    input  logic [DATA_W-1:0]         A [0:N-1][0:N-1],
    input  logic [DATA_W-1:0]         B [0:N-1][0:N-1],
    output logic [ACC_W-1:0]          C [0:N-1][0:N-1],
    output logic                      valid,    // one-cycle pulse: result ready
    output logic                      busy
);
    // ----------------------------------------------------------------
    // FSM encoding
    // ----------------------------------------------------------------
    typedef enum logic [1:0] {
        S_IDLE    = 2'b00,
        S_COMPUTE = 2'b01,
        S_LATCH   = 2'b10,
        S_DONE    = 2'b11
    } state_t;
    state_t state;

    // ----------------------------------------------------------------
    // Loop counters - 1-bit each for N=2
    // ----------------------------------------------------------------
    localparam CNT_W = $clog2(N);
    logic [CNT_W-1:0] row, col, k;

    logic last_k, last_col, last_row;
    assign last_k   = (k   == CNT_W'(N-1));
    assign last_col = (col == CNT_W'(N-1));
    assign last_row = (row == CNT_W'(N-1));

    // ----------------------------------------------------------------
    // MAC control - clr fires on first k of every dot-product
    // ----------------------------------------------------------------
    logic mac_en, mac_clr;
    logic [ACC_W-1:0] acc;

    assign mac_clr = (state == S_COMPUTE) & (k == '0);
    assign mac_en  = (state == S_COMPUTE);

    mac_unit #(.DATA_W(DATA_W), .ACC_W(ACC_W)) u_mac (
        .clk   (clk),
        .rst_n (rst_n),
        .en    (mac_en),
        .clr   (mac_clr),
        .a     (A[row][k]),
        .b     (B[k][col]),
        .acc   (acc)
    );

    // ----------------------------------------------------------------
    // Sequential: FSM + counter updates
    // ----------------------------------------------------------------
    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state <= S_IDLE;
            row   <= '0;  col <= '0;  k <= '0;
            valid <= 1'b0;
            busy  <= 1'b0;
            foreach (C[i,j]) C[i][j] <= '0;
        end else begin
            valid <= 1'b0;   // default: deasserted every cycle

            case (state)

                // ─── Wait for start pulse ─────────────────────────
                S_IDLE: begin
                    busy <= 1'b0;
                    if (start) begin
                        row   <= '0;
                        col   <= '0;
                        k     <= '0;
                        busy  <= 1'b1;
                        state <= S_COMPUTE;
                    end
                end

                // ─── Accumulate: iterate k from 0 to N-1 ─────────
                // mac_unit is accumulating A[row][k]*B[k][col].
                // When k reaches N-1 we transition to LATCH -
                // the mac_unit's registered output needs one more
                // cycle to be valid before we can write C[row][col].
                S_COMPUTE: begin
                    if (!last_k) begin
                        k <= k + 1'b1;
                    end else begin
                        state <= S_LATCH;   // dot-product complete
                    end
                end

                // ─── Capture: write final acc, advance indices ────
                // At this point acc holds the full dot-product for
                // C[row][col] (all k-cycles have been registered).
                S_LATCH: begin
                    C[row][col] <= acc;   // non-blocking: uses OLD row/col
                    k           <= '0;

                    if (!last_col) begin
                        col   <= col + 1'b1;
                        state <= S_COMPUTE;
                    end else begin
                        col <= '0;
                        if (!last_row) begin
                            row   <= row + 1'b1;
                            state <= S_COMPUTE;
                        end else begin
                            state <= S_DONE;    // all N² elements computed
                        end
                    end
                end

                // ─── Done: pulse valid for one cycle ─────────────
                S_DONE: begin
                    valid <= 1'b1;
                    busy  <= 1'b0;
                    state <= S_IDLE;
                end

                default: state <= S_IDLE;

            endcase
        end
    end
endmodule

// Multiply-Accumulate unit - maps to a single DSP48E1 slice on Artix-7.
//
// Timing:
//   clr=1  → acc = a × b          (seeds the accumulator, first k-cycle)
//   en=1   → acc = acc + (a × b)  (accumulates subsequent k-cycles)
//
// The (* use_dsp = "yes" *) attribute forces DSP inference on Vivado.
module mac_unit #(
    parameter DATA_W = 8,
    parameter ACC_W  = 32
)(
    input  logic                clk,
    input  logic                rst_n,
    input  logic                en,     // accumulate enable
    input  logic                clr,    // synchronous seed (takes priority over en)
    input  logic [DATA_W-1:0]   a, b,
    output logic [ACC_W-1:0]    acc
);
    (* use_dsp = "yes" *)
    always_ff @(posedge clk or negedge rst_n) begin
        if      (!rst_n) acc <= '0;
        else if (clr)    acc <= ACC_W'(a) * ACC_W'(b);    // seed: no add
        else if (en)     acc <= acc + (ACC_W'(a) * ACC_W'(b));
    end
endmodule

// Combinational ROM: 4 predefined 2×2 INT8 test cases
// SW[1:0] selects which pair to compute.
// Expected results are shown in comments for verification.
module rom_matrices #(
    parameter DATA_W = 8,
    parameter N      = 2
)(
    input  logic [1:0]        sel,
    output logic [DATA_W-1:0] A [0:N-1][0:N-1],
    output logic [DATA_W-1:0] B [0:N-1][0:N-1]
);
    always_comb begin
        // Suppress latch warnings - default everything before case
        foreach (A[i,j]) A[i][j] = '0;
        foreach (B[i,j]) B[i][j] = '0;

        case (sel)
            // ── Test 0: Identity × Identity ──────────────────
            // Expected: C = [[1,0],[0,1]]
            2'd0: begin
                A[0][0] = 8'd1;  A[0][1] = 8'd0;
                A[1][0] = 8'd0;  A[1][1] = 8'd1;
                B[0][0] = 8'd1;  B[0][1] = 8'd0;
                B[1][0] = 8'd0;  B[1][1] = 8'd1;
            end

            // ── Test 1: Simple integers ───────────────────────
            // A=[[2,3],[4,5]], B=[[6,7],[8,9]]
            // Expected: C[0][0]=36  C[0][1]=41
            //           C[1][0]=64  C[1][1]=73
            2'd1: begin
                A[0][0] = 8'd2;  A[0][1] = 8'd3;
                A[1][0] = 8'd4;  A[1][1] = 8'd5;
                B[0][0] = 8'd6;  B[0][1] = 8'd7;
                B[1][0] = 8'd8;  B[1][1] = 8'd9;
            end

            // ── Test 2: All-ones ──────────────────────────────
            // Expected: C = [[2,2],[2,2]]
            2'd2: begin
                A[0][0] = 8'd1;  A[0][1] = 8'd1;
                A[1][0] = 8'd1;  A[1][1] = 8'd1;
                B[0][0] = 8'd1;  B[0][1] = 8'd1;
                B[1][0] = 8'd1;  B[1][1] = 8'd1;
            end

            // ── Test 3: Max values (accumulator stress) ───────
            // 255×255 + 255×255 = 130050 = 0x0001_FB82
            // Expected: all elements = 130050
            2'd3: begin
                A[0][0] = 8'd255; A[0][1] = 8'd255;
                A[1][0] = 8'd255; A[1][1] = 8'd255;
                B[0][0] = 8'd255; B[0][1] = 8'd255;
                B[1][0] = 8'd255; B[1][1] = 8'd255;
            end

            default: begin /* already defaulted above */ end
        endcase
    end
endmodule

// 2-flop synchronizer + stable-count debounce
module debounce #(
    parameter CYCLES = 500_000    // ~5 ms @ 100 MHz
)(
    input  logic clk,
    input  logic rst_n,
    input  logic btn_raw,
    output logic btn_clean
);
    // Two-flop synchronizer
    logic [1:0] sync_ff;
    always_ff @(posedge clk or negedge rst_n)
        if (!rst_n) sync_ff <= 2'b00;
        else        sync_ff <= {sync_ff[0], btn_raw};

    logic synced;
    assign synced = sync_ff[1];

    // Stable-count debounce
    localparam CNT_W = $clog2(CYCLES);
    logic [CNT_W-1:0] cnt;

    always_ff @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cnt       <= '0;
            btn_clean <= 1'b0;
        end else if (synced == btn_clean) begin
            cnt <= '0;               // input stable - reset counter
        end else begin
            cnt <= cnt + 1;
            if (cnt == CNT_W'(CYCLES-1))
                btn_clean <= synced; // stable for CYCLES - accept new value
        end
    end
endmodule