
// RISCV32I CPU top module
// 5-stage pipeline implementation with RV32I instruction set

module cpu(
  input  wire                 clk_in,			// system clock signal
  input  wire                 rst_in,			// reset signal
	input  wire					        rdy_in,			// ready signal, pause cpu when low

  input  wire [ 7:0]          mem_din,		// data input bus
  output wire [ 7:0]          mem_dout,		// data output bus
  output wire [31:0]          mem_a,			// address bus (only 17:0 is used)
  output wire                 mem_wr,			// write/read signal (1 for write)
		
	input  wire                 io_buffer_full, // 1 if uart buffer is full
		
	output wire [31:0]			dbgreg_dout		// cpu register output (debugging demo)
);

// Pipeline registers
reg [31:0] if_pc;
reg [31:0] id_pc;
reg [31:0] id_instr;
reg [31:0] ex_pc;
reg [31:0] ex_instr;
reg [31:0] ex_rs1_data;
reg [31:0] ex_rs2_data;
reg [31:0] mem_pc;
reg [31:0] mem_instr;
reg [31:0] mem_alu_result;
reg [31:0] mem_rs2_data;
reg        mem_mem_read;
reg        mem_mem_write;
reg [2:0]  mem_mem_size;
reg        mem_reg_write;
reg [4:0]  mem_rd;
reg [31:0] wb_pc;
reg [31:0] wb_instr;
reg [31:0] wb_mem_data;
reg        wb_reg_write;
reg [4:0]  wb_rd;
reg [31:0] wb_write_data;

// Register file
reg [31:0] reg_file [0:31];
reg [4:0]  rs1, rs2, rd;
reg [31:0] rs1_data, rs2_data;
reg [31:0] imm;

// Control signals
reg        reg_write;
reg        mem_read;
reg        mem_write;
reg [2:0]  mem_size;
reg        alu_src_a;
reg        alu_src_b;
reg [3:0]  alu_op;
reg        branch;
reg        jal;
reg        jalr;

// Hazard detection
reg        stall;
reg        flush;

// Clock counter for I/O
reg [31:0] clock_counter;

// Instruction fields
wire [6:0]  opcode = id_instr[6:0];
wire [4:0]  rd3 = id_instr[11:7];
wire [2:0]  funct3 = id_instr[14:12];
wire [4:0]  rs1_ = id_instr[19:15];
wire [4:0]  rs2_ = id_instr[24:20];
wire [6:0]  funct7 = id_instr[31:25];

// Immediate generation
wire [31:0] imm_i = {{20{id_instr[31]}}, id_instr[31:20]};
wire [31:0] imm_s = {{20{id_instr[31]}}, id_instr[31:25], id_instr[11:7]};
wire [31:0] imm_b = {{19{id_instr[31]}}, id_instr[31], id_instr[7], id_instr[30:25], id_instr[11:8], 1'b0};
wire [31:0] imm_u = {id_instr[31:12], 12'b0};
wire [31:0] imm_j = {{11{id_instr[31]}}, id_instr[31], id_instr[19:12], id_instr[20], id_instr[30:21], 1'b0};

// ALU operations
localparam ALU_ADD  = 4'd0;
localparam ALU_SUB  = 4'd1;
localparam ALU_SLL  = 4'd2;
localparam ALU_SRL  = 4'd3;
localparam ALU_SRA  = 4'd4;
localparam ALU_AND  = 4'd5;
localparam ALU_OR   = 4'd6;
localparam ALU_XOR  = 4'd7;
localparam ALU_SLT  = 4'd8;
localparam ALU_SLTU = 4'd9;

// Memory access sizes
localparam SIZE_B = 3'd0;
localparam SIZE_H = 3'd1;
localparam SIZE_W = 3'd2;

// Main control unit
always @(*) begin
    // Default values
    reg_write = 1'b0;
    mem_read = 1'b0;
    mem_write = 1'b0;
    mem_size = SIZE_W;
    alu_src_a = 1'b0;
    alu_src_b = 1'b0;
    alu_op = ALU_ADD;
    branch = 1'b0;
    jal = 1'b0;
    jalr = 1'b0;
    
    case(opcode)
        7'b0110111: begin // LUI
            reg_write = 1'b1;
            alu_src_a = 1'b1;
            alu_src_b = 1'b1;
            alu_op = ALU_ADD;
        end
        7'b0010111: begin // AUIPC
            reg_write = 1'b1;
            alu_src_a = 1'b0;
            alu_src_b = 1'b1;
            alu_op = ALU_ADD;
        end
        7'b1101111: begin // JAL
            reg_write = 1'b1;
            jal = 1'b1;
            alu_src_a = 1'b0;
            alu_src_b = 1'b1;
            alu_op = ALU_ADD;
        end
        7'b1100111: begin // JALR
            reg_write = 1'b1;
            jalr = 1'b1;
            mem_read = 1'b0;
            alu_src_a = 1'b0;
            alu_src_b = 1'b1;
            alu_op = ALU_ADD;
        end
        7'b1100011: begin // Branch
            branch = 1'b1;
            alu_src_a = 1'b0;
            alu_src_b = 1'b0;
            case(funct3)
                3'b000: alu_op = ALU_ADD;  // BEQ
                3'b001: alu_op = ALU_ADD;  // BNE
                3'b100: alu_op = ALU_SLT;  // BLT
                3'b101: alu_op = ALU_SLT;  // BGE
                3'b110: alu_op = ALU_SLTU; // BLTU
                3'b111: alu_op = ALU_SLTU; // BGEU
            endcase
        end
        7'b0000011: begin // Load
            reg_write = 1'b1;
            mem_read = 1'b1;
            alu_src_a = 1'b0;
            alu_src_b = 1'b1;
            alu_op = ALU_ADD;
            case(funct3)
                3'b000: mem_size = SIZE_B;  // LB
                3'b001: mem_size = SIZE_H;  // LH
                3'b010: mem_size = SIZE_W;  // LW
                3'b100: mem_size = SIZE_B;  // LBU
                3'b101: mem_size = SIZE_H;  // LHU
            endcase
        end
        7'b0100011: begin // Store
            mem_write = 1'b1;
            alu_src_a = 1'b0;
            alu_src_b = 1'b1;
            alu_op = ALU_ADD;
            case(funct3)
                3'b000: mem_size = SIZE_B;  // SB
                3'b001: mem_size = SIZE_H;  // SH
                3'b010: mem_size = SIZE_W;  // SW
            endcase
        end
        7'b0010011: begin // Immediate
            reg_write = 1'b1;
            alu_src_a = 1'b0;
            alu_src_b = 1'b1;
            case(funct3)
                3'b000: alu_op = ALU_ADD;  // ADDI
                3'b001: alu_op = ALU_SLL;  // SLLI
                3'b010: alu_op = ALU_SLT;  // SLTI
                3'b011: alu_op = ALU_SLTU; // SLTIU
                3'b100: alu_op = ALU_XOR;  // XORI
                3'b101: begin
                    if (funct7[5] == 1'b0)
                        alu_op = ALU_SRL;  // SRLI
                    else
                        alu_op = ALU_SRA;  // SRAI
                end
                3'b110: alu_op = ALU_OR;   // ORI
                3'b111: alu_op = ALU_AND;  // ANDI
            endcase
        end
        7'b0110011: begin // R-type
            reg_write = 1'b1;
            alu_src_a = 1'b0;
            alu_src_b = 1'b0;
            case(funct3)
                3'b000: begin
                    if (funct7[5] == 1'b0)
                        alu_op = ALU_ADD;  // ADD
                    else
                        alu_op = ALU_SUB;  // SUB
                end
                3'b001: alu_op = ALU_SLL;  // SLL
                3'b010: alu_op = ALU_SLT;  // SLT
                3'b011: alu_op = ALU_SLTU; // SLTU
                3'b100: alu_op = ALU_XOR;  // XOR
                3'b101: begin
                    if (funct7[5] == 1'b0)
                        alu_op = ALU_SRL;  // SRL
                    else
                        alu_op = ALU_SRA;  // SRA
                end
                3'b110: alu_op = ALU_OR;   // OR
                3'b111: alu_op = ALU_AND;  // AND
            endcase
        end
    endcase
end

// Immediate selection
always @(*) begin
    case(opcode)
        7'b0110111: imm = imm_u;    // LUI
        7'b0010111: imm = imm_u;    // AUIPC
        7'b1101111: imm = imm_j;    // JAL
        7'b1100111: imm = imm_i;    // JALR
        7'b1100011: imm = imm_b;    // Branch
        7'b0000011: imm = imm_i;    // Load
        7'b0100011: imm = imm_s;    // Store
        7'b0010011: imm = imm_i;    // Immediate
        default: imm = 32'b0;
    endcase
end

// ALU
reg [31:0] alu_result;
reg [31:0] alu_a, alu_b;
always @(*) begin
    alu_a = alu_src_a ? id_pc : rs1_data;
    alu_b = alu_src_b ? imm : rs2_data;
    
    case(alu_op)
        ALU_ADD:  alu_result = alu_a + alu_b;
        ALU_SUB:  alu_result = alu_a - alu_b;
        ALU_SLL:  alu_result = alu_a << alu_b[4:0];
        ALU_SRL:  alu_result = alu_a >> alu_b[4:0];
        ALU_SRA:  alu_result = $signed(alu_a) >>> alu_b[4:0];
        ALU_AND:  alu_result = alu_a & alu_b;
        ALU_OR:   alu_result = alu_a | alu_b;
        ALU_XOR:  alu_result = alu_a ^ alu_b;
        ALU_SLT:  alu_result = ($signed(alu_a) < $signed(alu_b)) ? 32'd1 : 32'd0;
        ALU_SLTU: alu_result = (alu_a < alu_b) ? 32'd1 : 32'd0;
        default:  alu_result = 32'b0;
    endcase
end

// Branch condition
reg branch_taken;
always @(*) begin
    case(funct3)
        3'b000: branch_taken = (rs1_data == rs2_data);  // BEQ
        3'b001: branch_taken = (rs1_data != rs2_data);  // BNE
        3'b100: branch_taken = ($signed(rs1_data) < $signed(rs2_data));  // BLT
        3'b101: branch_taken = ($signed(rs1_data) >= $signed(rs2_data)); // BGE
        3'b110: branch_taken = (rs1_data < rs2_data);  // BLTU
        3'b111: branch_taken = (rs1_data >= rs2_data); // BGEU
        default: branch_taken = 1'b0;
    endcase
end

// Register file read
always @(*) begin
    rs1 = rs1_;
    rs2 = rs2_;
    rd = rd3;
    rs1_data = (rs1 == 5'b0) ? 32'b0 : reg_file[rs1];
    rs2_data = (rs2 == 5'b0) ? 32'b0 : reg_file[rs2];
end

// Register file write
integer i;
always @(posedge clk_in) begin
    if (rst_in) begin
        for (i = 0; i < 32; i = i + 1) begin
            reg_file[i] <= 32'b0;
        end
    end else if (wb_reg_write && wb_rd != 5'b0) begin
        reg_file[wb_rd] <= wb_write_data;
    end
end

// Pipeline registers and control
always @(posedge clk_in) begin
    if (rst_in) begin
        if_pc <= 32'b0;
        id_pc <= 32'b0;
        id_instr <= 32'b0;
        ex_pc <= 32'b0;
        ex_instr <= 32'b0;
        ex_rs1_data <= 32'b0;
        ex_rs2_data <= 32'b0;
        mem_pc <= 32'b0;
        mem_instr <= 32'b0;
        mem_alu_result <= 32'b0;
        mem_rs2_data <= 32'b0;
        mem_mem_read <= 1'b0;
        mem_mem_write <= 1'b0;
        mem_mem_size <= 3'b0;
        mem_reg_write <= 1'b0;
        mem_rd <= 5'b0;
        wb_pc <= 32'b0;
        wb_instr <= 32'b0;
        wb_mem_data <= 32'b0;
        wb_reg_write <= 1'b0;
        wb_rd <= 5'b0;
        wb_write_data <= 32'b0;
        clock_counter <= 32'b0;
        stall <= 1'b0;
        flush <= 1'b0;
    end else if (!rdy_in) begin
        // Pause CPU when rdy_in is low
    end else begin
        clock_counter <= clock_counter + 1;
        
        // Writeback stage
        wb_pc <= mem_pc;
        wb_instr <= mem_instr;
        wb_mem_data <= mem_din;
        wb_reg_write <= mem_reg_write;
        wb_rd <= mem_rd;
        
        if (mem_reg_write) begin
            if (mem_mem_read) begin
                // Load instruction
                case(mem_mem_size)
                    SIZE_B: begin
                        if (mem_instr[14:12] == 3'b000) // LB
                            wb_write_data <= {{24{mem_din[7]}}, mem_din[7:0]};
                        else // LBU
                            wb_write_data <= {24'b0, mem_din[7:0]};
                    end
                    SIZE_H: begin
                        if (mem_instr[14:12] == 3'b001) // LH
                            wb_write_data <= {{16{mem_din[15]}}, mem_din[15:0]};
                        else // LHU
                            wb_write_data <= {16'b0, mem_din[15:0]};
                    end
                    SIZE_W: wb_write_data <= mem_din;
                endcase
            end else begin
                // R-type, I-type, U-type, J-type
                wb_write_data <= mem_alu_result;
            end
        end else begin
            wb_write_data <= 32'b0;
        end
        
        // Memory stage
        mem_pc <= ex_pc;
        mem_instr <= ex_instr;
        mem_alu_result <= alu_result;
        mem_rs2_data <= ex_rs2_data;
        mem_mem_read <= mem_read;
        mem_mem_write <= mem_write;
        mem_mem_size <= mem_size;
        mem_reg_write <= reg_write;
        mem_rd <= rd;
        
        // Execute stage
        ex_pc <= id_pc;
        ex_instr <= id_instr;
        ex_rs1_data <= rs1_data;
        ex_rs2_data <= rs2_data;
        
        // Instruction fetch and decode
        if (stall) begin
            // Hold current instruction
        end else if (flush) begin
            // Insert bubble
            id_pc <= 32'b0;
            id_instr <= 32'h13; // NOP instruction
        end else begin
            id_pc <= if_pc;
            id_instr <= mem_din;
        end
        
        // PC update
        if (branch && branch_taken) begin
            if_pc <= id_pc + imm;
            flush <= 1'b1;
        end else if (jal) begin
            if_pc <= id_pc + imm;
            flush <= 1'b1;
        end else if (jalr) begin
            if_pc <= (rs1_data + imm) & 32'hfffffffe;
            flush <= 1'b1;
        end else begin
            if_pc <= if_pc + 4;
            flush <= 1'b0;
        end
        
        stall <= 1'b0;
    end
end

// Memory interface
assign mem_a = (mem_mem_write || mem_mem_read) ? mem_alu_result : if_pc;
assign mem_wr = mem_mem_write;
assign mem_dout = (mem_mem_write) ? mem_rs2_data[7:0] : 8'b0;

// Debug register output
assign dbgreg_dout = reg_file[5]; // Output t0 register for debugging

endmodule
