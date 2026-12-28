// =============================================================================
// Module      : traffic_light_controller
// Description : Parameterized 4-way Traffic Light Controller using a Moore FSM.
//               Controls North-South (NS) and East-West (EW) vehicle lights,
//               a latched pedestrian crossing request, and an emergency override.
//
// Light Encoding (3-bit one-hot): {Red, Yellow, Green}
//   3'b100 = RED
//   3'b010 = YELLOW
//   3'b001 = GREEN
// =============================================================================

module traffic_light_controller #(
    parameter integer GREEN_TIME  = 5,  // Clock cycles for GREEN phase
    parameter integer YELLOW_TIME = 2,  // Clock cycles for YELLOW phase
    parameter integer PED_TIME    = 4,  // Clock cycles for PEDESTRIAN WALK phase
    parameter integer TIMER_WIDTH = 8,  // Bit-width of the phase timer counter
    parameter         ACTIVE_LOW  = 0   // 7-seg polarity: 0=active-high, 1=active-low
) (
    input  wire       clk,        // System clock
    input  wire       rst,        // Synchronous active-high reset
    input  wire       ped_req,    // Pedestrian crossing button (active-high)
    input  wire       emergency,  // Emergency vehicle override (active-high, all RED)
    output reg  [2:0] ns_light,   // North-South light: {R, Y, G}
    output reg  [2:0] ew_light,   // East-West light:   {R, Y, G}
    output reg        ped_walk,   // Pedestrian signal: 1 = WALK, 0 = DON'T WALK
    output wire [6:0] seg_tens,   // 7-segment tens digit {a,b,c,d,e,f,g}
    output wire [6:0] seg_ones    // 7-segment ones digit {a,b,c,d,e,f,g}
);

    // -------------------------------------------------------------------------
    // 1. State Encoding (Localparams)
    // -------------------------------------------------------------------------
    localparam [2:0] S_NS_GREEN  = 3'd0,
                     S_NS_YELLOW = 3'd1,
                     S_EW_GREEN  = 3'd2,
                     S_EW_YELLOW = 3'd3,
                     S_PED_WALK  = 3'd4,
                     S_EMERGENCY = 3'd5;

    // Light color constants: {Red, Yellow, Green}
    localparam [2:0] LIGHT_RED    = 3'b100,
                     LIGHT_YELLOW = 3'b010,
                     LIGHT_GREEN  = 3'b001;

    // -------------------------------------------------------------------------
    // 2. Internal Registers
    // -------------------------------------------------------------------------
    reg [2:0]               current_state;
    reg [2:0]               next_state;
    reg [TIMER_WIDTH-1:0]   timer;
    reg                     ped_pending;  // Latches pedestrian button press
    reg [TIMER_WIDTH-1:0]   remaining_time;
    wire [3:0]              bcd_tens;
    wire [3:0]              bcd_ones;

    // -------------------------------------------------------------------------
    // 3. Sequential Block: State Register, Timer, and Pedestrian Latch
    // -------------------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            current_state <= S_NS_GREEN;
            timer         <= {TIMER_WIDTH{1'b0}};
            ped_pending   <= 1'b0;
        end else begin
            current_state <= next_state;

            // Reset timer on any state transition; otherwise increment
            if (next_state != current_state) begin
                timer <= {TIMER_WIDTH{1'b0}};
            end else begin
                timer <= timer + 1'b1;
            end

            // Latch pedestrian request until serviced in S_PED_WALK
            if (current_state == S_PED_WALK) begin
                ped_pending <= 1'b0;
            end else if (ped_req && !emergency) begin
                ped_pending <= 1'b1;
            end
        end
    end

    // -------------------------------------------------------------------------
    // 4. Combinational Block: Next-State Logic
    // -------------------------------------------------------------------------
    always @(*) begin
        next_state = current_state; // Default: stay in current state

        if (emergency) begin
            next_state = S_EMERGENCY;
        end else begin
            case (current_state)
                S_NS_GREEN: begin
                    if (timer == GREEN_TIME - 1)
                        next_state = S_NS_YELLOW;
                end

                S_NS_YELLOW: begin
                    if (timer == YELLOW_TIME - 1)
                        next_state = S_EW_GREEN;
                end

                S_EW_GREEN: begin
                    if (timer == GREEN_TIME - 1)
                        next_state = S_EW_YELLOW;
                end

                S_EW_YELLOW: begin
                    if (timer == YELLOW_TIME - 1) begin
                        if (ped_pending)
                            next_state = S_PED_WALK;
                        else
                            next_state = S_NS_GREEN;
                    end
                end

                S_PED_WALK: begin
                    if (timer == PED_TIME - 1)
                        next_state = S_NS_GREEN;
                end

                S_EMERGENCY: begin
                    // Emergency cleared (since we are in the else branch):
                    // safely restart cycle at NS_GREEN
                    next_state = S_NS_GREEN;
                end

                default: begin
                    next_state = S_NS_GREEN;
                end
            endcase
        end
    end

    // -------------------------------------------------------------------------
    // 5. Combinational Block: Moore Output Logic (depends only on current_state)
    // -------------------------------------------------------------------------
    always @(*) begin
        // Safe defaults
        ns_light = LIGHT_RED;
        ew_light = LIGHT_RED;
        ped_walk = 1'b0;

        case (current_state)
            S_NS_GREEN: begin
                ns_light = LIGHT_GREEN;
                ew_light = LIGHT_RED;
                ped_walk = 1'b0;
            end

            S_NS_YELLOW: begin
                ns_light = LIGHT_YELLOW;
                ew_light = LIGHT_RED;
                ped_walk = 1'b0;
            end

            S_EW_GREEN: begin
                ns_light = LIGHT_RED;
                ew_light = LIGHT_GREEN;
                ped_walk = 1'b0;
            end

            S_EW_YELLOW: begin
                ns_light = LIGHT_RED;
                ew_light = LIGHT_YELLOW;
                ped_walk = 1'b0;
            end

            S_PED_WALK: begin
                ns_light = LIGHT_RED;
                ew_light = LIGHT_RED;
                ped_walk = 1'b1;
            end

            S_EMERGENCY: begin
                ns_light = LIGHT_RED;
                ew_light = LIGHT_RED;
                ped_walk = 1'b0;
            end

            default: begin
                ns_light = LIGHT_RED;
                ew_light = LIGHT_RED;
                ped_walk = 1'b0;
            end
        endcase
    end

    // -------------------------------------------------------------------------
    // 6. Countdown Calculation & 7-Segment Display Instantiation
    // -------------------------------------------------------------------------
    always @(*) begin
        case (current_state)
            S_NS_GREEN,
            S_EW_GREEN:  remaining_time = GREEN_TIME[TIMER_WIDTH-1:0]  - timer;
            S_NS_YELLOW,
            S_EW_YELLOW: remaining_time = YELLOW_TIME[TIMER_WIDTH-1:0] - timer;
            S_PED_WALK:  remaining_time = PED_TIME[TIMER_WIDTH-1:0]    - timer;
            S_EMERGENCY: remaining_time = {TIMER_WIDTH{1'b0}};
            default:     remaining_time = {TIMER_WIDTH{1'b0}};
        endcase
    end

    assign bcd_tens = (remaining_time / 10) % 10;
    assign bcd_ones = remaining_time % 10;

    seven_seg_decoder #(.ACTIVE_LOW(ACTIVE_LOW)) u_seg_tens (
        .bcd (bcd_tens),
        .seg (seg_tens)
    );

    seven_seg_decoder #(.ACTIVE_LOW(ACTIVE_LOW)) u_seg_ones (
        .bcd (bcd_ones),
        .seg (seg_ones)
    );

endmodule
