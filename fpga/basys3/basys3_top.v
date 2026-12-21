// Accelerated 4096-sample ROM replay. No physical motor, encoder or bridge outputs.
module basys3_top #(parameter ROM_FILE="build/basys3/pi_bist.mem") (
    input wire clk, btnC,
    output wire [15:0] led
);
    (* ASYNC_REG="TRUE" *) reg [1:0] sync=2'b00;
    always @(posedge clk or posedge btnC)
        if(btnC) sync<=2'b00; else sync<={sync[0],1'b1};
    wire rst=!sync[1];
    reg [26:0] heartbeat=0;
    always @(posedge clk) heartbeat<=heartbeat+1'b1;

    reg [109:0] rom [0:4095];
    initial $readmemh(ROM_FILE,rom);
    reg [109:0] word;
    reg [12:0] count;
    reg pass, fail, timeout;
    reg [6:0] watchdog;
    reg [2:0] phase;
    localparam FETCH=3'd0, CHECK=3'd1, CLEAR_PI=3'd2,
               ISSUE=3'd3, WAIT_PI=3'd4, FINISHED=3'd5;
    wire core_reset=rst || phase==CLEAR_PI;
    wire valid=phase==ISSUE && !rst;
    wire ready, done;
    wire signed [27:0] voltage, integral;
    speed_pi_fixed controller(clk,core_reset,valid,word[107:82],word[81:56],
                             ready,done,voltage,integral);
    // Preserve synchronous ROM inference.
    always @(posedge clk) if(!rst && phase==FETCH) word<=rom[count[11:0]];
    always @(posedge clk) begin
        if(rst) begin count<=0; pass<=0; fail<=0; timeout<=0; watchdog<=0; phase<=FETCH; end
        else case(phase)
            FETCH: phase<=CHECK;
            CHECK: begin
                if(word[109] !== 1'b1) begin fail<=1;phase<=FINISHED;end
                else if(word[108]) phase<=CLEAR_PI;
                else phase<=ISSUE;
            end
            CLEAR_PI: phase<=ISSUE;
            ISSUE: begin
                watchdog<=0;
                if(ready) phase<=WAIT_PI;
                else begin
                    fail<=1;phase<=FINISHED;
                end
            end
            WAIT_PI: begin
                watchdog<=watchdog+1'b1;
                if(done) begin
                    if((voltage==word[55:28] && integral==word[27:0])!==1'b1) begin
                        fail<=1;phase<=FINISHED;
                    end else begin
                        count<=count+1'b1;
                        if(count==13'd4095) begin pass<=1;phase<=FINISHED;end
                        else phase<=FETCH;
                    end
                end else if(watchdog==7'd63) begin
                    fail<=1;timeout<=1;phase<=FINISHED;
                end
            end
            FINISHED: phase<=FINISHED;
            default: begin fail<=1;phase<=FINISHED;end
        endcase
    end
    assign led={pass,!rst && phase!=FINISHED,2'b00,heartbeat[26],timeout,fail,count[12],count[7:0]};
endmodule
