`timescale 1ns/1ps

// =============================================================================
// Testbench   : tb_traffic_light_controller
// Description : Self-checking testbench for traffic_light_controller.
//               Tests reset, normal 4-way cycling, latched pedestrian request,
//               emergency override, and mutual-exclusion safety invariant.
// =============================================================================

module tb_traffic_light_controller;

    // Simulation parameters (short durations for readable waveforms)
    localparam integer GREEN_TIME  = 4;
    localparam integer YELLOW_TIME = 2;
    localparam integer PED_TIME    = 3;
    localparam integer TIMER_WIDTH = 4;

    // Light constants matching DUT
    localparam [2:0] LIGHT_RED    = 3'b100,
                     LIGHT_YELLOW = 3'b010,
                     LIGHT_GREEN  = 3'b001;

    // Testbench signals
    reg        clk;
    reg        rst;
    reg        ped_req;
    reg        emergency;
    wire [2:0] ns_light;
    wire [2:0] ew_light;
    wire       ped_walk;
    wire [6:0] seg_tens;
    wire [6:0] seg_ones;

    integer    error_count;

    // 7-segment active-high patterns {a,b,c,d,e,f,g}
    localparam [6:0] SEG_0 = 7'b1111110,
                     SEG_1 = 7'b0110000,
                     SEG_2 = 7'b1101101,
                     SEG_3 = 7'b1111001,
                     SEG_4 = 7'b0110011;

    // Instantiate Device Under Test (DUT)
    traffic_light_controller #(
        .GREEN_TIME  (GREEN_TIME),
        .YELLOW_TIME (YELLOW_TIME),
        .PED_TIME    (PED_TIME),
        .TIMER_WIDTH (TIMER_WIDTH),
        .ACTIVE_LOW  (0)
    ) dut (
        .clk       (clk),
        .rst       (rst),
        .ped_req   (ped_req),
        .emergency (emergency),
        .ns_light  (ns_light),
        .ew_light  (ew_light),
        .ped_walk  (ped_walk),
        .seg_tens  (seg_tens),
        .seg_ones  (seg_ones)
    );

    // 100 MHz clock (10 ns period)
    initial clk = 1'b0;
    always #5 clk = ~clk;

    // Helper task to check expected outputs
    task check_outputs;
        input [2:0] exp_ns;
        input [2:0] exp_ew;
        input       exp_ped;
        input [8*32-1:0] label;
        begin
            if (ns_light !== exp_ns || ew_light !== exp_ew || ped_walk !== exp_ped) begin
                $display("[FAIL] @ %0t ns (%0s): got NS=%b EW=%b PED=%b, expected NS=%b EW=%b PED=%b",
                         $time, label, ns_light, ew_light, ped_walk, exp_ns, exp_ew, exp_ped);
                error_count = error_count + 1;
            end else begin
                $display("[PASS] @ %0t ns (%0s): NS=%b EW=%b PED=%b",
                         $time, label, ns_light, ew_light, ped_walk);
            end
        end
    endtask

    // Helper task to check 7-segment countdown outputs
    task check_7seg;
        input [6:0] exp_tens;
        input [6:0] exp_ones;
        input [8*32-1:0] label;
        begin
            if (seg_tens !== exp_tens || seg_ones !== exp_ones) begin
                $display("[FAIL] @ %0t ns (%0s): 7-seg got %b_%b, expected %b_%b",
                         $time, label, seg_tens, seg_ones, exp_tens, exp_ones);
                error_count = error_count + 1;
            end else begin
                $display("[PASS] @ %0t ns (%0s): 7-seg=%b_%b",
                         $time, label, seg_tens, seg_ones);
            end
        end
    endtask

    // Continuous safety invariant check on every positive clock edge
    always @(posedge clk) begin
        if (!rst) begin
            if (ns_light != LIGHT_RED && ew_light != LIGHT_RED) begin
                $display("[FAIL] @ %0t ns: SAFETY VIOLATION - both NS and EW non-RED!", $time);
                error_count = error_count + 1;
            end
            if (ped_walk && (ns_light != LIGHT_RED || ew_light != LIGHT_RED)) begin
                $display("[FAIL] @ %0t ns: SAFETY VIOLATION - ped_walk active while vehicle light non-RED!", $time);
                error_count = error_count + 1;
            end
        end
    end

    // Main test sequence
    initial begin
        // Dump waveforms for GTKWave
        $dumpfile("sim/traffic_light_controller.vcd");
        $dumpvars(0, tb_traffic_light_controller);

        error_count = 0;
        rst         = 1'b1;
        ped_req     = 1'b0;
        emergency   = 1'b0;

        // ---------------------------------------------------------------------
        // Test 1: Synchronous Reset
        // ---------------------------------------------------------------------
        repeat (2) @(posedge clk);
        #1;
        check_outputs(LIGHT_GREEN, LIGHT_RED, 1'b0, "Reset -> NS_GREEN");
        check_7seg(SEG_0, SEG_4, "Countdown = 04");

        // Release reset just after clock edge
        @(negedge clk);
        rst = 1'b0;

        // Verify countdown decrements after 1 cycle
        @(posedge clk);
        #1;
        check_7seg(SEG_0, SEG_3, "Countdown = 03");

        // ---------------------------------------------------------------------
        // Test 2: Normal Full Cycle (NS_GREEN -> NS_YELLOW -> EW_GREEN -> EW_YELLOW -> NS_GREEN)
        // ---------------------------------------------------------------------
        // Already spent 1 cycle of NS_GREEN after reset release; wait remaining cycles
        repeat (GREEN_TIME - 1) @(posedge clk);
        #1;
        check_outputs(LIGHT_YELLOW, LIGHT_RED, 1'b0, "NS_YELLOW");
        check_7seg(SEG_0, SEG_2, "Countdown = 02");

        repeat (YELLOW_TIME) @(posedge clk);
        #1;
        check_outputs(LIGHT_RED, LIGHT_GREEN, 1'b0, "EW_GREEN");

        repeat (GREEN_TIME) @(posedge clk);
        #1;
        check_outputs(LIGHT_RED, LIGHT_YELLOW, 1'b0, "EW_YELLOW");

        repeat (YELLOW_TIME) @(posedge clk);
        #1;
        check_outputs(LIGHT_GREEN, LIGHT_RED, 1'b0, "Cycle Back -> NS_GREEN");

        // ---------------------------------------------------------------------
        // Test 3: Latched Pedestrian Request
        // ---------------------------------------------------------------------
        // Pulse ped_req for 1 clock cycle during NS_GREEN
        @(negedge clk);
        ped_req = 1'b1;
        @(posedge clk);
        @(negedge clk);
        ped_req = 1'b0;

        // Advance through remaining NS_GREEN (3 more), NS_YELLOW (2), EW_GREEN (4), EW_YELLOW (2)
        repeat (GREEN_TIME - 1 + YELLOW_TIME + GREEN_TIME + YELLOW_TIME) @(posedge clk);
        #1;
        check_outputs(LIGHT_RED, LIGHT_RED, 1'b1, "PED_WALK active");
        check_7seg(SEG_0, SEG_3, "PED Countdown = 03");

        // Hold PED_WALK for PED_TIME cycles, then return to NS_GREEN
        repeat (PED_TIME) @(posedge clk);
        #1;
        check_outputs(LIGHT_GREEN, LIGHT_RED, 1'b0, "After PED_WALK -> NS_GREEN");

        // ---------------------------------------------------------------------
        // Test 4: Emergency Override
        // ---------------------------------------------------------------------
        @(negedge clk);
        emergency = 1'b1;
        @(posedge clk);
        #1;
        check_outputs(LIGHT_RED, LIGHT_RED, 1'b0, "EMERGENCY active");
        check_7seg(SEG_0, SEG_0, "EMERGENCY Countdown = 00");

        // Hold emergency for 3 cycles
        repeat (3) @(posedge clk);
        #1;
        check_outputs(LIGHT_RED, LIGHT_RED, 1'b0, "EMERGENCY held");

        // Clear emergency and verify recovery to NS_GREEN
        @(negedge clk);
        emergency = 1'b0;
        @(posedge clk);
        #1;
        check_outputs(LIGHT_GREEN, LIGHT_RED, 1'b0, "EMERGENCY cleared -> NS_GREEN");

        // ---------------------------------------------------------------------
        // Summary
        // ---------------------------------------------------------------------
        #20;
        $display("==================================================");
        if (error_count == 0) begin
            $display("ALL TESTS PASSED (0 errors)");
        end else begin
            $display("TESTS FAILED (%0d errors)", error_count);
        end
        $display("==================================================");
        $finish;
    end

endmodule
