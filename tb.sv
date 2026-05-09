// Testbench for matmul_fsm - 6 test cases with golden model checking.
// Run with: vivado -mode batch -source sim.tcl  (or via GUI)
`timescale 1ns/1ps

module tb_matmul;
    localparam N      = 2;
    localparam DATA_W = 8;
    localparam ACC_W  = 32;
    localparam CLK_T  = 10;        // 10 ns = 100 MHz

    // ── DUT ports ──────────────────────────────────────────────────
    logic                  clk = 0;
    logic                  rst_n;
    logic                  start;
    logic [DATA_W-1:0]     A [0:N-1][0:N-1];
    logic [DATA_W-1:0]     B [0:N-1][0:N-1];
    logic [ACC_W-1:0]      C [0:N-1][0:N-1];
    logic                  valid;
    logic                  busy;

    always #(CLK_T/2) clk = ~clk;

    matmul_fsm #(.N(N), .DATA_W(DATA_W), .ACC_W(ACC_W)) dut (.*);

    // ── Golden model ───────────────────────────────────────────────
    logic [ACC_W-1:0] C_exp [0:N-1][0:N-1];

    task automatic compute_expected;
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) begin
                C_exp[i][j] = '0;
                for (int k = 0; k < N; k++)
                    C_exp[i][j] += ACC_W'(A[i][k]) * ACC_W'(B[k][j]);
            end
    endtask

    // ── Test runner ────────────────────────────────────────────────
    int pass_cnt = 0, fail_cnt = 0;

    task automatic run_test(input string name);
        compute_expected();
        @(posedge clk); #1;
        start = 1'b1;
        @(posedge clk); #1;
        start = 1'b0;

        // Wait for completion (timeout after 200 cycles)
        fork
            begin : wait_valid
                @(posedge clk iff valid);
            end
            begin : timeout
                repeat(200) @(posedge clk);
                $error("[TIMEOUT] %s - valid never asserted", name);
                disable wait_valid;
            end
        join_any
        disable fork;

        // Check all four output elements
        $display("── %s ──", name);
        for (int i = 0; i < N; i++)
            for (int j = 0; j < N; j++) begin
                if (C[i][j] !== C_exp[i][j]) begin
                    $error("  FAIL C[%0d][%0d]: got 0x%08h (%0d), expected 0x%08h (%0d)",
                            i, j, C[i][j], C[i][j], C_exp[i][j], C_exp[i][j]);
                    fail_cnt++;
                end else begin
                    $display("  PASS C[%0d][%0d] = 0x%08h  (%0d)",
                             i, j, C[i][j], C[i][j]);
                    pass_cnt++;
                end
            end

        if (busy)
            $error("  FAIL: busy still asserted after valid pulse");

        repeat(3) @(posedge clk);
    endtask

    // ── Test stimulus ──────────────────────────────────────────────
    initial begin
        $display("=== matmul_fsm testbench ===");
        rst_n = 0; start = 0;
        foreach (A[i,j]) A[i][j] = 0;
        foreach (B[i,j]) B[i][j] = 0;
        repeat(4) @(posedge clk);
        rst_n = 1;
        repeat(2) @(posedge clk);

        // Test 1: Identity × Identity → [[1,0],[0,1]]
        A[0][0]=1; A[0][1]=0; A[1][0]=0; A[1][1]=1;
        B[0][0]=1; B[0][1]=0; B[1][0]=0; B[1][1]=1;
        run_test("Identity x Identity");

        // Test 2: Known multiply → C[0][0]=36, C[0][1]=41, C[1][0]=64, C[1][1]=73
        A[0][0]=2; A[0][1]=3; A[1][0]=4; A[1][1]=5;
        B[0][0]=6; B[0][1]=7; B[1][0]=8; B[1][1]=9;
        run_test("Integer multiply [[2,3],[4,5]] x [[6,7],[8,9]]");

        // Test 3: All-ones → [[2,2],[2,2]]
        foreach (A[i,j]) A[i][j] = 1;
        foreach (B[i,j]) B[i][j] = 1;
        run_test("All-ones matrix");

        // Test 4: Max values → all elements = 130050 (0x0001FB82)
        foreach (A[i,j]) A[i][j] = 8'hFF;
        foreach (B[i,j]) B[i][j] = 8'hFF;
        run_test("Max values (255 x 255 x 2 = 130050)");

        // Test 5: Zero A → all zeros
        foreach (A[i,j]) A[i][j] = 8'h00;
        foreach (B[i,j]) B[i][j] = 8'hFF;
        run_test("Zero A (expect all-zero result)");

        // Test 6: Mid-range → verify no accumulated rounding
        A[0][0]=10; A[0][1]=20; A[1][0]=30; A[1][1]=40;
        B[0][0]=1;  B[0][1]=2;  B[1][0]=3;  B[1][1]=4;
        run_test("Mid-range: [[10,20],[30,40]] x [[1,2],[3,4]]");
        // C[0][0]=70, C[0][1]=100, C[1][0]=150, C[1][1]=220

        $display("\n=== Results: %0d passed, %0d failed ===", pass_cnt, fail_cnt);
        if (fail_cnt == 0) $display("ALL TESTS PASSED");
        $finish;
    end

    // Watchdog
    initial begin
        #5_000_000;
        $error("GLOBAL TIMEOUT - simulation likely stuck");
        $finish;
    end
endmodule