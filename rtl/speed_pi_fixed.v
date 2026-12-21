// Nominal 1-kHz speed PI. Inputs and outputs use signed Q16 (units rad/s, V).
// Gains are Q20: Kp, T*Ki, T*Kaw. One accepted sample at a time.
// A valid/ready handshake advances one model sample (not one FPGA clock).
module speed_pi_fixed (
    input wire clk, rst, valid,
    input wire signed [25:0] reference_speed, measured_speed,
    output wire ready,
    output reg done,
    output reg signed [27:0] voltage,
    output reg signed [27:0] integral
);
    localparam signed [20:0] KP = 21'sd143655;
    localparam signed [20:0] KI_T = 21'sd2860;
    localparam signed [20:0] KAW_T = 21'sd31457;
    localparam signed [31:0] LIMIT = 32'sd786432;  // 12 * 65536
    localparam signed [31:0] STATE_MAX = 32'sd134217727;
    localparam signed [31:0] STATE_MIN = -32'sd134217728;
    reg [2:0] phase;
    localparam IDLE=3'd0, RAW=3'd1, SAT=3'd2, FEEDBACK=3'd3, UPDATE=3'd4;
    wire signed [26:0] error = $signed({reference_speed[25],reference_speed}) -
                               $signed({measured_speed[25],measured_speed});
    reg signed [47:0] p_product, i_product;
    reg signed [52:0] aw_product;
    reg signed [31:0] raw, delta_i, correction;
    function signed [31:0] rounded;
        input signed [52:0] product;
        begin rounded = (product + 53'sd524288) >>> 20; end
    endfunction
    function signed [31:0] saturate;
        input signed [31:0] value;
        begin
            if(value > LIMIT) saturate=LIMIT;
            else if(value < -LIMIT) saturate=-LIMIT;
            else saturate=value;
        end
    endfunction
    wire signed [31:0] bounded = saturate(raw);
    wire signed [31:0] next_integral = $signed(integral) + delta_i + rounded(aw_product);
    assign ready = phase == IDLE && !rst;

    always @(posedge clk) begin
        if(rst) begin
            phase<=IDLE; voltage<=0; integral<=0; done<=0;
            p_product<=0; i_product<=0; aw_product<=0;
            raw<=0; delta_i<=0; correction<=0;
        end else begin
            done<=0;
            case(phase)
                IDLE: if(valid) begin
                    p_product<=error * KP;
                    i_product<=error * KI_T;
                    phase<=RAW;
                end
                RAW: begin
                    raw<=$signed(integral) + rounded(p_product);
                    delta_i<=rounded(i_product);
                    phase<=SAT;
                end
                SAT: begin
                    voltage<=bounded[27:0];
                    correction<=bounded - raw;
                    phase<=FEEDBACK;
                end
                FEEDBACK: begin
                    aw_product<=correction * KAW_T;
                    phase<=UPDATE;
                end
                UPDATE: begin
                    if(next_integral > STATE_MAX) integral<=STATE_MAX[27:0];
                    else if(next_integral < STATE_MIN) integral<=STATE_MIN[27:0];
                    else integral<=next_integral[27:0];
                    done<=1;
                    phase<=IDLE;
                end
                default: phase<=IDLE;
            endcase
        end
    end
endmodule
