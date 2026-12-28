// =============================================================================
// Module      : seven_seg_decoder
// Description : Combinational BCD (0-9) to 7-segment display decoder.
//               Segment order: seg[6:0] = {a, b, c, d, e, f, g}
//
//                   aaa
//                  f   b
//                  f   b
//                   ggg
//                  e   c
//                  e   c
//                   ddd
//
// Parameters  : ACTIVE_LOW = 0 -> 1 turns segment ON  (common-cathode)
//               ACTIVE_LOW = 1 -> 0 turns segment ON  (common-anode FPGAs)
// =============================================================================

module seven_seg_decoder #(
    parameter ACTIVE_LOW = 0
) (
    input  wire [3:0] bcd,
    output wire [6:0] seg
);

    reg [6:0] seg_active_high;

    always @(*) begin
        case (bcd)
            //                         abcdefg
            4'd0:    seg_active_high = 7'b1111110;
            4'd1:    seg_active_high = 7'b0110000;
            4'd2:    seg_active_high = 7'b1101101;
            4'd3:    seg_active_high = 7'b1111001;
            4'd4:    seg_active_high = 7'b0110011;
            4'd5:    seg_active_high = 7'b1011011;
            4'd6:    seg_active_high = 7'b1011111;
            4'd7:    seg_active_high = 7'b1110000;
            4'd8:    seg_active_high = 7'b1111111;
            4'd9:    seg_active_high = 7'b1111011;
            default: seg_active_high = 7'b0000001; // '-' for invalid BCD
        endcase
    end

    assign seg = ACTIVE_LOW ? ~seg_active_high : seg_active_high;

endmodule
