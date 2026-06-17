// Módulos básicos do datapath (baseados em modules.v, da aula sobre single-cycle RISC-V)

// Registrador Contador de Programa
module pc #(
    parameter W = 32,
    parameter RST_ADDR = 0
    )(
        input  [W-1:0] NextPC,
        input load,
        output reg [W-1:0] PC,
        input clock, reset
    );
    always @(posedge clock or posedge reset) begin
        if (reset)
            PC <= RST_ADDR;
        else if (load)
            PC <= NextPC;
    end
endmodule

// MUX 2:1
module mux21
    #( parameter W = 32)
     ( input  [W-1:0] A, B,
       input  Sel,
       output [W-1:0] Y
     );
    assign Y = Sel ? B : A;
endmodule

// Gerador de Imediatos
module immgen
    #(
        parameter W = 32
    )(
        input  [31:0]  instruction,
        output [W-1:0] immediate
    );
    reg [W-1:0] imm_reg;
    assign immediate = imm_reg;

    always @(*) begin
        case (instruction[6:0])
            // I-type: load, arith-imm, jalr, system
            7'b0000011, 7'b0010011, 7'b1100111, 7'b1110011:
                imm_reg = {{(W-12){instruction[31]}}, instruction[31:20]};

            // S-type: store
            7'b0100011:
                imm_reg = {{(W-12){instruction[31]}}, instruction[31:25], instruction[11:7]};

            // B-type: branch
            7'b1100011:
                imm_reg = {{(W-13){instruction[31]}}, instruction[31], instruction[7], instruction[30:25], instruction[11:8], 1'b0};

            // U-type: lui, auipc
            7'b0110111, 7'b0010111:
                imm_reg = {instruction[31:12], 12'b0};

            // J-type: jal
            7'b1101111:
                imm_reg = {{(W-21){instruction[31]}}, instruction[31], instruction[19:12], instruction[20], instruction[30:21], 1'b0};

            default:
                imm_reg = {W{1'b0}};
        endcase
    end
endmodule

// Banco de Registradores
module registerfile
    #( parameter W = 32)
    (
        input  [4  :0] Read1, Read2, WriteReg,
        input  [W-1:0] WriteData,
        input  RegWrite,
        output [W-1:0] Data1, Data2,
        input clock
    );
    reg [W-1:0] regs [31:0];

    assign Data1 = (Read1 == 5'd0) ? {W{1'b0}} : regs[Read1];
    assign Data2 = (Read2 == 5'd0) ? {W{1'b0}} : regs[Read2];

    always @(posedge clock) begin
        if (RegWrite && WriteReg != 5'd0)
            regs[WriteReg] <= WriteData;
    end
endmodule

// Somador genérico para o PC
module adder
    #( parameter W = 32)
     ( input  [W-1:0] A, B,
       output [W-1:0] Y
     );
    assign Y = A + B;
endmodule

// Unidade Lógica e Aritmética
module alu
    #( parameter W = 32)
     ( input  [3  :0] ALUctl,
       input  [W-1:0] A, B,
       output [W-1:0] ALUout,
       output Zero
     );
    // AluCtl: 0000 AND, 0001 OR, 0010 ADD, 0110 SUB, 0111 SLT, 1100 NOR
    reg [W-1:0] result;
    assign ALUout = result;
    assign Zero   = (result == {W{1'b0}});

    always @(*) begin
        case (ALUctl)
            4'b0000: result = A & B;
            4'b0001: result = A | B;
            4'b0010: result = A + B;
            4'b0110: result = A - B;
            4'b0111: result = ($signed(A) < $signed(B)) ? {{(W-1){1'b0}}, 1'b1} : {W{1'b0}};
            4'b1100: result = ~(A | B);
            default: result = {W{1'b0}};
        endcase
    end
endmodule

// O arquivo de inicialização (.vh) é byte-endereçado (diretivas @addr seguidas
// de bytes em hexa), então a memória interna é um array de bytes; a palavra de
// 32 bits é montada a partir de 4 bytes consecutivos em ordem little-endian.
module rom32
    #(
        parameter D = 10, // número de palavras de 32 bits
        parameter L=$clog2(D),
        parameter IFILE = "rom_hex.vh"
    )(
        input  [L-1:0] adr,
        output [31:0]  data_o
    );
    reg [7:0] mem [0:(D*4)-1];

    initial begin
        $readmemh(IFILE, mem);
    end

    wire [L+1:0] base = {adr, 2'b00};
    assign data_o = {mem[base+3], mem[base+2], mem[base+1], mem[base+0]};
endmodule

module ram
#(
    parameter W = 32,
    parameter D = 10, // número de palavras de 32 bits
    parameter L=$clog2(D),
    parameter IFILE = "ram_hex.vh"
)(
    input  clk, we,
    input  [L-1:0] adr,
    input  [W-1:0] data_i,
    output [W-1:0] data_o
);
    reg [7:0] mem [0:(D*4)-1];

    initial begin
        $readmemh(IFILE, mem);
    end

    wire [L+1:0] base = {adr, 2'b00};
    assign data_o = {mem[base+3], mem[base+2], mem[base+1], mem[base+0]};

    always @(posedge clk) begin
        if (we) begin
            mem[base+0] <= data_i[7:0];
            mem[base+1] <= data_i[15:8];
            mem[base+2] <= data_i[23:16];
            mem[base+3] <= data_i[31:24];
        end
    end
endmodule

module polirv_sc_fd #(
    parameter W = 32, // Largura dos dados em bits
    parameter D = 10, // Profundidade das memórias em bits (2^D palavras)
    parameter imdatafile = "imem_data.vh",
    parameter dmdatafile = "dmem_data.vh"
) (
    input          clk, rst,
    input          branch, mem2reg, dm_we, alu_src, reg_write,
    input  [3:0]   alu_op,
    output [31:0]  instruction,
    output         zero
);
    wire [W-1:0] pc_current, pc_next, pc_plus4, branch_target;
    wire [W-1:0] reg_data1, reg_data2, alu_in_b, alu_result, imm_ext, write_data, dmem_data;
    wire pc_src = branch & zero;

    pc #(.W(W), .RST_ADDR(0)) pc_reg (
        .NextPC(pc_next),
        .load(1'b1),
        .PC(pc_current),
        .clock(clk),
        .reset(rst)
    );

    adder #(.W(W)) pc_adder (.A(pc_current), .B({{(W-3){1'b0}}, 3'd4}), .Y(pc_plus4));
    adder #(.W(W)) branch_adder (.A(pc_current), .B(imm_ext), .Y(branch_target));
    mux21 #(.W(W)) pc_mux (.A(pc_plus4), .B(branch_target), .Sel(pc_src), .Y(pc_next));

    rom32 #(.D(1<<D), .IFILE(imdatafile)) imem (
        .adr(pc_current[D+1:2]),
        .data_o(instruction)
    );

    registerfile #(.W(W)) regfile (
        .Read1(instruction[19:15]),
        .Read2(instruction[24:20]),
        .WriteReg(instruction[11:7]),
        .WriteData(write_data),
        .RegWrite(reg_write),
        .Data1(reg_data1),
        .Data2(reg_data2),
        .clock(clk)
    );

    immgen #(.W(W)) imm_gen (.instruction(instruction), .immediate(imm_ext));

    mux21 #(.W(W)) alu_b_mux (.A(reg_data2), .B(imm_ext), .Sel(alu_src), .Y(alu_in_b));
    alu #(.W(W)) alu_unit (.ALUctl(alu_op), .A(reg_data1), .B(alu_in_b), .ALUout(alu_result), .Zero(zero));

    ram #(.W(W), .D(1<<D), .IFILE(dmdatafile)) dmem (
        .clk(clk), .we(dm_we),
        .adr(alu_result[D+1:2]),
        .data_i(reg_data2),
        .data_o(dmem_data)
    );

    mux21 #(.W(W)) wb_mux (.A(alu_result), .B(dmem_data), .Sel(mem2reg), .Y(write_data));

endmodule

module polirv_sc_uc (
    input         zero,
    input  [31:0] instruction,
    output        branch, mem2reg, dm_we, alu_src, reg_write,
    output [3:0]  alu_op
);
    wire [6:0] opcode = instruction[6:0];
    wire [2:0] funct3 = instruction[14:12];
    wire       funct7_5 = instruction[30];

    localparam OP_RTYPE  = 7'b0110011;
    localparam OP_ITYPE  = 7'b0010011; // ADDI/ANDI/ORI
    localparam OP_LOAD   = 7'b0000011; // LW
    localparam OP_STORE  = 7'b0100011; // SW
    localparam OP_BRANCH = 7'b1100011; // BEQ

    // Codificação de alu_op alinhada ao módulo alu: AND=0000 OR=0001 ADD=0010 SUB=0110
    localparam ALU_AND = 4'b0000;
    localparam ALU_OR  = 4'b0001;
    localparam ALU_ADD = 4'b0010;
    localparam ALU_SUB = 4'b0110;

    wire is_rtype  = (opcode == OP_RTYPE);
    wire is_itype  = (opcode == OP_ITYPE);
    wire is_load   = (opcode == OP_LOAD);
    wire is_store  = (opcode == OP_STORE);
    wire is_branch = (opcode == OP_BRANCH);

    assign branch    = is_branch;
    assign mem2reg   = is_load;
    assign dm_we     = is_store;
    assign alu_src   = is_itype | is_load | is_store;
    assign reg_write = is_rtype | is_itype | is_load;

    assign alu_op =
        is_branch          ? ALU_SUB :
        (is_load | is_store) ? ALU_ADD :
        (is_rtype | is_itype) ?
            ( (funct3 == 3'b111) ? ALU_AND :
              (funct3 == 3'b110) ? ALU_OR  :
              (is_rtype & funct7_5) ? ALU_SUB : ALU_ADD )
            : ALU_ADD;
endmodule


// **********************************
// Não precisa alterar a partir daqui
module polirv_sc #(
    parameter W = 32, // Largura dos dados em bits
    parameter D = 10, // Profundidade das memórias em bits (2^D palavras)
    parameter imdatafile = "imem_data.vh",
    parameter dmdatafile = "dmem_data.vh"
) (
    input          clk, rst
);
    wire [31:0]  instruction;
    wire branch, mem2reg, dm_we, alu_src, reg_write;
    wire [3:0] alu_op;
    wire zero;

    polirv_sc_uc control_unit (
        .zero(zero),
        .instruction(instruction),
        .branch(branch),
        .mem2reg(mem2reg),
        .dm_we(dm_we),
        .alu_src(alu_src),
        .reg_write(reg_write),
        .alu_op(alu_op)
    );

    polirv_sc_fd #(.W(W), .D(D), .imdatafile(imdatafile), .dmdatafile(dmdatafile)) datapath (
        .clk(clk),
        .rst(rst),
        .branch(branch),
        .mem2reg(mem2reg),
        .dm_we(dm_we),
        .alu_src(alu_src),
        .reg_write(reg_write),
        .alu_op(alu_op),
        .instruction(instruction),
        .zero(zero)
    );
endmodule

module polirv_sc_tb;
    reg clk, rst;
    polirv_sc #(
        .W(32), .D(10), 
        .imdatafile("mem_data.vh"), 
        .dmdatafile("mem_data.vh")
    ) polirv_sc_dut (
        .clk(clk),
        .rst(rst)
    );
    initial begin
        $dumpfile("polirv_sc_tb.vcd");
        $dumpvars(0, polirv_sc_tb);
        clk = 0; rst = 1;
        #5 rst = 0;
        #20000 $finish;
    end

    always #5 clk = ~clk;
endmodule   