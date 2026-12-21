`timescale 1ns/1ps
module basys3_tb;
    reg clk=0,btnC=0;
    always #5 clk=~clk;
    wire [15:0] led;
    basys3_top dut(clk,btnC,led);
    integer cycles;
    reg [109:0] saved_word;
    task automatic reset_board;
        begin
            @(negedge clk);btnC=1;
            repeat(4) @(posedge clk);#1;
            if(led[15:14]!==2'b00 || led[10:0]!==0) $fatal(1,"reset failed");
            @(negedge clk);btnC=0;
        end
    endtask
    task automatic wait_finished;
        begin
            repeat(5) @(posedge clk);#1;
            cycles=0;
            while(led[14]===1'b1 && cycles<70000) begin @(posedge clk);#1;cycles=cycles+1;end
            if(led[14]!==1'b0) $fatal(1,"BIST failed to finish");
        end
    endtask
    task automatic expect_pass;
        begin
            if(led[15:14]!==2'b10 || led[10:0]!==11'h100) $fatal(1,"expected PASS %h",led);
            repeat(5) begin @(posedge clk);#1;
                if(led[15:14]!==2'b10 || led[10:0]!==11'h100) $fatal(1,"non-sticky PASS");
            end
        end
    endtask
    initial begin
        wait_finished();expect_pass();
        reset_board();wait_finished();expect_pass();
        reset_board();
        saved_word=dut.rom[0];dut.rom[0][0]=~dut.rom[0][0];
        wait_finished();
        if(led[15:14]!==2'b00 || led[10:0]!==11'h200) $fatal(1,"mismatch not rejected");
        reset_board();dut.rom[0]=saved_word;
        force dut.done=1'b0;
        wait_finished();
        if(led[15:14]!==2'b00 || led[10:0]!==11'h600) $fatal(1,"timeout not reported");
        reset_board();release dut.done;
        wait_finished();expect_pass();
        reset_board();dut.rom[0]=110'b0;
        wait_finished();
        if(led[15:14]!==2'b00 || led[10:0]!==11'h200) $fatal(1,"unloaded ROM not rejected");
        $display("PASS 4096-vector PI BIST: startup, rerun, mismatch, watchdog, recovery and invalid ROM");
        $finish;
    end
    initial begin #3000000;$fatal(1,"global testbench watchdog");end
endmodule
