`timescale 1ns / 1ps

module imem (
    input  wire [31:0] addr,
    output wire [31:0] instr
);

    // 256 words = 1 KB Instruction Memory
    reg [31:0] rom [0:255];
    integer i;

    initial begin
        for (i = 0; i < 256; i = i + 1)
            rom[i] = 32'h0000_0013; // NOP (ADDI x0, x0, 0)
        $readmemh("sw/firmware/program.hex", rom, 0, 41);
    end

    // Word-aligned access (drop lower 2 byte-offset bits)
    assign instr = rom[addr[9:2]];

endmodule