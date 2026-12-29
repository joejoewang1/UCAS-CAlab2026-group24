module mycpu_core(
    input  wire        clk,
    input  wire        resetn,
    // Active-high hardware interrupts; unconnected inputs default inactive.
    input  tri0 [7:0]   hw_int_in,
    output wire        inst_sram_req,
    output wire        inst_sram_wr,
    output wire [ 1:0] inst_sram_size,
    output wire [ 3:0] inst_sram_wstrb,
    output wire [31:0] inst_sram_addr,
    output wire [31:0] inst_sram_wdata,
    output wire        inst_sram_uncache,
    input  wire [31:0] inst_sram_rdata,
    input  wire        inst_sram_addr_ok,
    input  wire        inst_sram_data_ok,
    output wire        data_sram_req,
    output wire        data_sram_wr,
    output wire [ 1:0] data_sram_size,
    output wire [ 3:0] data_sram_wstrb,
    output wire [31:0] data_sram_addr,
    output wire [31:0] data_sram_wdata,
    output wire        data_sram_uncache,
    input  wire [31:0] data_sram_rdata,
    input  wire        data_sram_addr_ok,
    input  wire        data_sram_data_ok,
    output wire [31:0] debug_wb_pc,
    output wire [ 3:0] debug_wb_rf_we,
    output wire [ 4:0] debug_wb_rf_wnum,
    output wire [31:0] debug_wb_rf_wdata
);

reg reset;
always @(posedge clk) reset <= ~resetn;

localparam [2:0] TLB_NONE = 3'd0, TLB_SRCH = 3'd1, TLB_RD = 3'd2,
                 TLB_WR = 3'd3, TLB_FILL = 3'd4, TLB_INV = 3'd5;

// IF and IF/ID pipeline register.
reg [31:0] if_pc;
// A request stalled at addr_ok keeps its original physical address and MAT.
reg        if_req_held;
reg        if_wait_data;
reg        if_discard;
reg [31:0] if_resp_pc;
reg [31:0] if_held_paddr;
reg        if_held_uncache;
reg        if_buf_valid;
reg [31:0] if_buf_pc;
reg [31:0] if_buf_inst;
reg        if_buf_ex;
reg [5:0]  if_buf_ecode;
reg        id_valid;
reg [31:0] id_pc;
reg [31:0] id_inst;
reg        id_fetch_ex;
reg [5:0]  id_fetch_ecode;

// ID/EXE pipeline register.
reg [6:0] exe_md_op;
reg        exe_valid;
reg [31:0] exe_pc;
reg [11:0] exe_alu_op;
reg [31:0] exe_alu_src1;
reg [31:0] exe_alu_src2;
reg [31:0] exe_store_data;
reg [ 4:0] exe_dest;
reg        exe_gr_we;
reg        exe_mem_we;
reg        exe_res_from_mem;
reg [31:0] exe_br_offs;
reg        exe_may_branch;
reg        exe_br_cond_is_ge;
reg [ 2:0] exe_load_type;
reg [ 1:0] exe_store_type;
reg        exe_csr_read;
reg        exe_csr_we;
reg [13:0] exe_csr_num;
reg [31:0] exe_csr_rvalue;
reg [31:0] exe_csr_wvalue;
reg [31:0] exe_csr_wmask;
reg        exe_ex;
reg [ 5:0] exe_ecode;
reg [ 8:0] exe_esubcode;
reg        exe_ertn;
reg [ 2:0] exe_tlb_op;
reg [ 4:0] exe_invtlb_op;

// EXE/MEM pipeline register.
reg        mem_valid;
reg [31:0] mem_pc;
reg [31:0] mem_alu_result;
reg [ 4:0] mem_dest;
reg        mem_gr_we;
reg        mem_res_from_mem;
reg        mem_access;
reg [ 2:0] mem_load_type;
reg        mem_csr_read;
reg        mem_csr_we;
reg [13:0] mem_csr_num;
reg [31:0] mem_csr_rvalue;
reg [31:0] mem_csr_wvalue;
reg [31:0] mem_csr_wmask;
reg        mem_ex;
reg [ 5:0] mem_ecode;
reg [ 8:0] mem_esubcode;
reg        mem_ertn;
reg [ 2:0] mem_tlb_op;
reg [33:0] mem_invtlb_args;
wire [31:0] mem_load_shifted;
wire [31:0] mem_result;

// MEM/WB pipeline register.
reg        wb_valid;
reg [31:0] wb_pc;
reg [31:0] wb_alu_result;
reg [31:0] wb_mem_result;
reg [ 4:0] wb_dest;
reg        wb_gr_we;
reg        wb_res_from_mem;
reg        wb_csr_read;
reg        wb_csr_we;
reg [13:0] wb_csr_num;
reg [31:0] wb_csr_rvalue;
reg [31:0] wb_csr_wvalue;
reg [31:0] wb_csr_wmask;
reg        wb_ex_flag;
reg [ 5:0] wb_ecode;
reg [ 8:0] wb_esubcode;
reg        wb_ertn;
reg [ 2:0] wb_tlb_op;
reg [33:0] wb_invtlb_args; // {op[4:0], ASID[9:0], VPPN[18:0]}

//IF stage
wire        id_br_taken;
wire [31:0] id_br_target;

wire id_ex_will_branch;
wire exe_br_taken;
wire [31:0] exe_br_target;
wire        exe_wait;
wire [31:0] csr_eentry;
wire [31:0] csr_era;
wire        wb_ex;
wire        ertn_flush;
wire        wb_refetch;
wire        pipeline_flush = wb_ex || ertn_flush || wb_refetch;
wire mem_ready_go = !mem_access || data_sram_data_ok;
wire exe_ale;
wire exe_tlb_ex;
wire mem_allowin = !mem_valid || mem_ready_go;
wire exe_mem_access = exe_valid && (exe_mem_we || exe_res_from_mem) &&
                      !exe_ex && !exe_ale && !exe_tlb_ex;
wire data_addr_fire = data_sram_req && data_sram_addr_ok;
wire exe_fire = exe_valid && !exe_wait;
wire mem_fire = mem_valid && mem_ready_go;
wire fetch_redirect = pipeline_flush || exe_br_taken || id_br_taken;
wire [31:0] fetch_target = wb_ex ? csr_eentry : ertn_flush ? csr_era :
                          wb_refetch ? wb_pc + 32'd4 :
                          exe_br_taken ? exe_br_target : id_br_target;
wire inst_addr_fire = inst_sram_req && inst_sram_addr_ok;
wire inst_data_fire = if_wait_data && inst_sram_data_ok;

// ID stage instruction fields and decoded controls.
wire [ 5:0] op_31_26;
wire [ 3:0] op_25_22;
wire [ 1:0] op_21_20;
wire [ 4:0] op_19_15;
wire [ 4:0] rd;
wire [ 4:0] rj;
wire [ 4:0] rk;
wire [11:0] i12;
wire [19:0] i20;
wire [15:0] i16;
wire [25:0] i26;
wire [63:0] op_31_26_d;
wire [15:0] op_25_22_d;
wire [ 3:0] op_21_20_d;
wire [31:0] op_19_15_d;

wire inst_add_w, inst_sub_w, inst_slt, inst_sltu;
wire inst_nor, inst_and, inst_or, inst_xor;
wire inst_slli_w, inst_srli_w, inst_srai_w, inst_addi_w;
wire inst_ld_w, inst_st_w, inst_jirl, inst_b, inst_bl, inst_beq, inst_bne, inst_lu12i_w;
wire inst_slti;
wire inst_sltui;
wire inst_andi;
wire inst_ori;
wire inst_xori;
wire inst_sll_w;
wire inst_srl_w;
wire inst_sra_w;
wire inst_pcaddu12i;
wire inst_csr;
wire inst_csrrd;
wire inst_csrwr;
wire inst_csrxchg;
wire inst_syscall;
wire inst_ertn;
wire inst_tlbsrch, inst_tlbrd, inst_tlbwr, inst_tlbfill, inst_invtlb;
wire [2:0] id_tlb_op = inst_tlbsrch ? TLB_SRCH : inst_tlbrd ? TLB_RD :
                       inst_tlbwr ? TLB_WR : inst_tlbfill ? TLB_FILL :
                       inst_invtlb ? TLB_INV : TLB_NONE;
wire inst_mul_w;
wire inst_mulh_w;
wire inst_mulh_wu;
wire inst_div_w;
wire inst_mod_w;
wire inst_div_wu;
wire inst_mod_wu;
wire [6:0] id_md_op;
wire id_new_imm = inst_slti | inst_sltui | inst_andi | inst_ori | inst_xori;
wire id_new_reg = inst_sll_w | inst_srl_w | inst_sra_w | (|id_md_op);
wire [11:0] id_alu_op;
wire        id_src1_is_pc;
wire        id_src2_is_imm;
wire        id_res_from_mem;
wire        id_dst_is_r1;
wire        id_gr_we;
wire        id_mem_we;
wire        id_src_reg_is_rd;
wire        id_rj_used;
wire        id_rkd_used;
wire [ 4:0] id_dest;
wire [31:0] id_imm;
wire [31:0] id_br_offs;
wire [31:0] id_jirl_offs;
wire        id_csr_read;
wire        id_csr_we;
wire [13:0] id_csr_num;
wire [31:0] id_csr_rvalue;
wire [31:0] id_csr_wvalue;
wire [31:0] id_csr_wmask;
wire        id_syscall;
wire        id_ertn;
wire [31:0] id_rj_value;
wire [31:0] id_rkd_value;

/*
Decoding the instruction
*/
assign op_31_26 = id_inst[31:26];
assign op_25_22 = id_inst[25:22];
assign op_21_20 = id_inst[21:20];
assign op_19_15 = id_inst[19:15];
assign rd        = id_inst[ 4: 0];
assign rj        = id_inst[ 9: 5];
assign rk        = id_inst[14:10];
assign i12       = id_inst[21:10];
assign i20       = id_inst[24: 5];
assign i16       = id_inst[25:10];
assign i26       = {id_inst[9:0], id_inst[25:10]};

decoder_6_64 u_dec0(.in(op_31_26), .out(op_31_26_d));
decoder_4_16 u_dec1(.in(op_25_22), .out(op_25_22_d));
decoder_2_4  u_dec2(.in(op_21_20), .out(op_21_20_d));
decoder_5_32 u_dec3(.in(op_19_15), .out(op_19_15_d));

assign inst_add_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h00];
assign inst_sub_w   = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h02];
assign inst_slt     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h04];
assign inst_sltu    = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h05];
assign inst_nor     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h08];
assign inst_and     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h09];
assign inst_or      = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0a];
assign inst_xor     = op_31_26_d[6'h00] & op_25_22_d[4'h0] & op_21_20_d[2'h1] & op_19_15_d[5'h0b];
assign inst_slli_w  = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h01];
assign inst_srli_w  = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h09];
assign inst_srai_w  = op_31_26_d[6'h00] & op_25_22_d[4'h1] & op_21_20_d[2'h0] & op_19_15_d[5'h11];
assign inst_addi_w  = op_31_26_d[6'h00] & op_25_22_d[4'ha];
assign inst_ld_w    = op_31_26_d[6'h0a] & op_25_22_d[4'h2];
assign inst_st_w    = op_31_26_d[6'h0a] & op_25_22_d[4'h6];
assign inst_jirl    = op_31_26_d[6'h13];
assign inst_b       = op_31_26_d[6'h14];
assign inst_bl      = op_31_26_d[6'h15];
assign inst_beq     = op_31_26_d[6'h16];
assign inst_bne     = op_31_26_d[6'h17];
assign inst_lu12i_w = op_31_26_d[6'h05] & ~id_inst[25];

assign inst_slti = op_31_26_d[0] & op_25_22_d[8];
assign inst_sltui = op_31_26_d[0] & op_25_22_d[9];
assign inst_andi = op_31_26_d[0] & op_25_22_d[13];
assign inst_ori = op_31_26_d[0] & op_25_22_d[14];
assign inst_xori = op_31_26_d[0] & op_25_22_d[15];
assign inst_sll_w = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[1] & op_19_15_d[14];
assign inst_srl_w = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[1] & op_19_15_d[15];
assign inst_sra_w = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[1] & op_19_15_d[16];
assign inst_mul_w = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[1] & op_19_15_d[24];
assign inst_mulh_w = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[1] & op_19_15_d[25];
assign inst_mulh_wu = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[1] & op_19_15_d[26];
assign inst_div_w = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[2] & op_19_15_d[0];
assign inst_mod_w = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[2] & op_19_15_d[1];
assign inst_div_wu = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[2] & op_19_15_d[2];
assign inst_mod_wu = op_31_26_d[0] & op_25_22_d[0] & op_21_20_d[2] & op_19_15_d[3];
assign inst_pcaddu12i = op_31_26_d[7] & ~id_inst[25];
assign inst_csr     = id_inst[31:24] == 8'h04;
assign inst_csrrd   = inst_csr && (rj == 5'd0);
assign inst_csrwr   = inst_csr && (rj == 5'd1);
assign inst_csrxchg = inst_csr && (rj != 5'd0) && (rj != 5'd1);
assign inst_syscall = (id_inst & 32'hffff8000) == 32'h002b0000;
assign inst_ertn    = id_inst == 32'h06483800;
assign inst_tlbsrch = id_inst == 32'h06482800;
assign inst_tlbrd   = id_inst == 32'h06482c00;
assign inst_tlbwr   = id_inst == 32'h06483000;
assign inst_tlbfill = id_inst == 32'h06483400;
assign inst_invtlb  = (id_inst[31:15] == (32'h06498000 >> 15)) && (rd <= 5'd6);
assign id_md_op = {inst_mod_wu, inst_div_wu, inst_mod_w, inst_div_w, inst_mulh_wu, inst_mulh_w, inst_mul_w};

/*
exp11: blt、bge、bltu、bgeu
       ld.b、ld.h、ld.bu、ld.hu、st.b、st.h
*/
wire inst_blt, inst_bge, inst_bltu, inst_bgeu;
wire inst_ld_b, inst_ld_h, inst_ld_bu, inst_ld_hu, inst_st_b, inst_st_h;
assign inst_blt = op_31_26_d[6'h18];
assign inst_bge = op_31_26_d[6'h19];
assign inst_bltu = op_31_26_d[6'h1a];
assign inst_bgeu = op_31_26_d[6'h1b];
assign inst_ld_b = op_31_26_d[6'h0a] & op_25_22_d[4'h0];
assign inst_ld_h = op_31_26_d[6'h0a] & op_25_22_d[4'h1];
assign inst_ld_bu = op_31_26_d[6'h0a] & op_25_22_d[4'h8];
assign inst_ld_hu = op_31_26_d[6'h0a] & op_25_22_d[4'h9];
assign inst_st_b = op_31_26_d[6'h0a] & op_25_22_d[4'h4];
assign inst_st_h = op_31_26_d[6'h0a] & op_25_22_d[4'h5];

wire [31:0] exe_alu_result;
wire inst_is_ld, inst_is_st;
wire inst_break = (id_inst & 32'hffff8000) == 32'h002a0000;
wire inst_cntlo = (id_inst & 32'hffffffe0) == 32'h00006000;
wire inst_cntid = (id_inst & 32'hfffffc1f) == 32'h00006000;
wire inst_cnthi = (id_inst & 32'hffffffe0) == 32'h00006400;
reg [63:0] stable_counter;
always @(posedge clk)
    if (reset) stable_counter <= 0;
    else stable_counter <= stable_counter + 1'b1;
wire has_int;
wire id_known = id_gr_we | inst_is_st | inst_b | inst_beq | inst_bne |
                inst_blt | inst_bge | inst_bltu | inst_bgeu |
                inst_syscall | inst_break | inst_ertn | (id_tlb_op != TLB_NONE);
wire id_exception = has_int | id_fetch_ex | (|id_pc[1:0]) | inst_syscall | inst_break | !id_known;
wire [5:0] id_ecode = has_int ? 6'h00 : id_fetch_ex ? id_fetch_ecode : (|id_pc[1:0]) ? 6'h08 :
                     inst_syscall ? 6'h0b : inst_break ? 6'h0c : 6'h0d;
assign exe_ale = exe_valid && (exe_mem_we || exe_res_from_mem) &&
    ((exe_res_from_mem ? exe_load_type[1] : exe_store_type[1]) ?
       (|exe_alu_result[1:0]) :
     (exe_res_from_mem ? exe_load_type[0] : exe_store_type[0]) && exe_alu_result[0]);
reg [31:0] mem_badv, wb_badv;
always @(posedge clk) begin
    if (exe_fire) mem_badv <= exe_ex ? exe_pc : exe_alu_result;
    if (mem_fire) wb_badv <= mem_badv;
end

assign inst_is_ld = inst_ld_w | inst_ld_b | inst_ld_h | inst_ld_bu | inst_ld_hu;
assign inst_is_st = inst_st_w | inst_st_b | inst_st_h;

//when loading byte/halfword, loading type must be passed down
wire [2:0] id_load_type;
wire [1:0] id_store_type;
assign id_load_type = {op_25_22[3], op_25_22[1:0]};
assign id_store_type = op_25_22[1:0];

assign id_alu_op[ 0] = inst_add_w | inst_addi_w | inst_is_ld | inst_is_st | inst_jirl | inst_bl | inst_pcaddu12i;
assign id_alu_op[ 1] = inst_sub_w;
assign id_alu_op[ 2] = inst_slt | inst_slti | inst_blt | inst_bge;
assign id_alu_op[ 3] = inst_sltu | inst_sltui | inst_bltu | inst_bgeu;
assign id_alu_op[ 4] = inst_and | inst_andi;
assign id_alu_op[ 5] = inst_nor;
assign id_alu_op[ 6] = inst_or | inst_ori;
assign id_alu_op[ 7] = inst_xor | inst_xori;
assign id_alu_op[ 8] = inst_slli_w | inst_sll_w;
assign id_alu_op[ 9] = inst_srli_w | inst_srl_w;
assign id_alu_op[10] = inst_srai_w | inst_sra_w;
assign id_alu_op[11] = inst_lu12i_w;

assign id_imm = (inst_jirl | inst_bl) ? 32'h4 :
                (inst_lu12i_w | inst_pcaddu12i) ? {i20, 12'b0} :
                (inst_andi | inst_ori | inst_xori) ? {20'b0, i12} :
                                      {{20{i12[11]}}, i12};
assign id_br_offs = (inst_b | inst_bl) ? {{4{i26[25]}}, i26, 2'b0} :
                                          {{14{i16[15]}}, i16, 2'b0};
assign id_jirl_offs = {{14{i16[15]}}, i16, 2'b0};
assign id_src1_is_pc    = inst_jirl | inst_bl | inst_pcaddu12i;
assign id_src2_is_imm   = id_new_imm | inst_pcaddu12i | inst_slli_w | inst_srli_w | inst_srai_w |
                          inst_addi_w | inst_is_ld | inst_is_st | inst_lu12i_w |
                          inst_jirl | inst_bl;
assign id_res_from_mem  = inst_is_ld;
assign id_dst_is_r1     = inst_bl;
assign id_gr_we         = inst_cntlo | inst_cntid | inst_cnthi | id_new_imm | id_new_reg | inst_pcaddu12i | inst_add_w | inst_sub_w | inst_slt | inst_sltu |
                          inst_nor | inst_and | inst_or | inst_xor |
                          inst_slli_w | inst_srli_w | inst_srai_w | inst_addi_w |
                          inst_is_ld | inst_jirl | inst_bl | inst_lu12i_w |
                          inst_csrrd | inst_csrwr | inst_csrxchg;
assign id_mem_we        = inst_is_st;
assign id_dest          = id_dst_is_r1 ? 5'd1 : inst_cntid ? rj : rd;
assign id_rj_used       = id_new_imm | id_new_reg | inst_add_w | inst_sub_w | inst_slt | inst_sltu |
                          inst_nor | inst_and | inst_or | inst_xor |
                          inst_slli_w | inst_srli_w | inst_srai_w | inst_addi_w |
                          inst_is_ld | inst_is_st | inst_jirl | inst_beq | inst_bne |
                          inst_blt | inst_bge | inst_bltu | inst_bgeu | inst_csrxchg | inst_invtlb;
assign id_rkd_used      = id_new_reg | inst_add_w | inst_sub_w | inst_slt | inst_sltu |
                          inst_nor | inst_and | inst_or | inst_xor |
                          inst_is_st | inst_beq | inst_bne |
                          inst_blt | inst_bge | inst_bltu | inst_bgeu |
                          inst_csrwr | inst_csrxchg | inst_invtlb;

assign id_src_reg_is_rd = inst_beq | inst_bne | inst_blt | inst_bge | inst_bltu | inst_bgeu |
                          inst_is_st | inst_csrwr | inst_csrxchg;
assign id_csr_read      = inst_cntlo | inst_cntid | inst_cnthi | inst_csrrd | inst_csrwr | inst_csrxchg;
assign id_csr_we        = inst_csrwr | inst_csrxchg;
assign id_csr_num       = inst_cntid ? 14'h40 : id_inst[23:10];
assign id_csr_wvalue    = id_csr_we ? id_rkd_value : 32'b0;
assign id_csr_wmask     = inst_csrwr ? 32'hffffffff :
                          inst_csrxchg ? id_rj_value : 32'b0;
assign id_syscall       = inst_syscall;
assign id_ertn           = inst_ertn;

/*
Instantiate register file
*/
// The register file is read in ID and written only by WB.
wire [ 4:0] rf_raddr1;
wire [31:0] rf_rdata1;
wire [ 4:0] rf_raddr2;
wire [31:0] rf_rdata2;
wire        rf_we;
wire [ 4:0] rf_waddr;
wire [31:0] rf_wdata;
wire        id_rj_eq_rkd;

wire [31:0] exe_final_result;
wire [31:0] wb_final_result;
wire [31:0] csr_rvalue;
wire        csr_we;
assign wb_ex      = wb_valid && wb_ex_flag;
assign ertn_flush = wb_valid && wb_ertn && !wb_ex;
assign csr_we     = wb_valid && wb_csr_we && !wb_ex;
// Serializing TLB operations avoids CSR/TLB forwarding. Flush prefetched
// instructions after changing the TLB or ASID, then resume at the next PC.
wire wb_tlb_valid = wb_valid && !wb_ex && !reset;
wire wb_tlbsrch = wb_tlb_valid && wb_tlb_op == TLB_SRCH;
wire wb_tlbrd   = wb_tlb_valid && wb_tlb_op == TLB_RD;
wire wb_tlbwr   = wb_tlb_valid && wb_tlb_op == TLB_WR;
wire wb_tlbfill = wb_tlb_valid && wb_tlb_op == TLB_FILL;
wire wb_invtlb  = wb_tlb_valid && wb_tlb_op == TLB_INV;
assign wb_refetch = wb_valid && !wb_ex &&
                    ((wb_tlb_op >= TLB_RD) ||
                     (wb_csr_we && (wb_csr_num == 14'h0018 ||
                                    wb_csr_num == 14'h0000 ||
                                    wb_csr_num == 14'h0180 ||
                                    wb_csr_num == 14'h0181)));
assign id_csr_rvalue = inst_cntlo && !inst_cntid ? stable_counter[31:0] : inst_cnthi ? stable_counter[63:32] : csr_rvalue;
assign rf_raddr1 = rj;
assign rf_raddr2 = id_src_reg_is_rd ? rd : rk;
regfile u_regfile(
    .clk(clk), .raddr1(rf_raddr1), .rdata1(rf_rdata1),
    .raddr2(rf_raddr2), .rdata2(rf_rdata2),
    .we(rf_we), .waddr(rf_waddr), .wdata(rf_wdata)
);

wire [31:0] csr_tlbidx, csr_tlbehi, csr_tlbelo0, csr_tlbelo1;
wire [9:0] csr_asid;
wire crmd_da, crmd_pg;
wire [1:0] crmd_plv;
wire [1:0] crmd_datf, crmd_datm, if_tlb_mat, data_tlb_mat;
wire [31:0] dmw0, dmw1;
wire if_tlb_found, if_tlb_v, data_tlb_v, data_tlb_d;
wire [19:0] if_tlb_ppn, data_tlb_ppn;
wire [5:0] if_tlb_ps, data_tlb_ps;
wire [1:0] if_tlb_plv, data_tlb_plv;
wire tlb_w_e, tlb_found, tlb_r_e, tlb_r_g;
wire [3:0] tlb_index;
wire [5:0] tlb_r_ps;
wire [18:0] tlb_r_vppn;
wire [9:0] tlb_r_asid;
wire [19:0] tlb_r_ppn0, tlb_r_ppn1;
wire [1:0] tlb_r_plv0, tlb_r_plv1, tlb_r_mat0, tlb_r_mat1;
wire tlb_r_d0, tlb_r_d1, tlb_r_v0, tlb_r_v1;
wire [31:0] tlb_r_elo0 = {4'b0, tlb_r_ppn0, 1'b0, tlb_r_g,
                          tlb_r_mat0, tlb_r_plv0, tlb_r_d0, tlb_r_v0};
wire [31:0] tlb_r_elo1 = {4'b0, tlb_r_ppn1, 1'b0, tlb_r_g,
                          tlb_r_mat1, tlb_r_plv1, tlb_r_d1, tlb_r_v1};
reg [3:0] tlb_fill_index;
always @(posedge clk)
    if (reset) tlb_fill_index <= 4'b0;
    else if (wb_tlbfill) tlb_fill_index <= tlb_fill_index + 1'b1;

csr u_csr(
    .clk(clk),
    .reset(reset),
    .hw_int_in(hw_int_in),
    .csr_num(id_csr_num),
    .csr_rvalue(csr_rvalue),
    .csr_we(csr_we),
    .csr_w_num(wb_csr_num),
    .csr_wmask(wb_csr_wmask),
    .csr_wvalue(wb_csr_wvalue),
    .wb_ex(wb_ex),
    .wb_ex_pc(wb_pc), .wb_badv(wb_badv), .has_int(has_int),
    .wb_ecode(wb_ecode),
    .wb_esubcode(wb_esubcode),
    .ertn_flush(ertn_flush),
    .ex_entry(csr_eentry),
    .era_value(csr_era),
    .tlbsrch_en(wb_tlbsrch), .tlbsrch_found(tlb_found), .tlbsrch_index(tlb_index),
    .tlbrd_en(wb_tlbrd), .tlbrd_e(tlb_r_e), .tlbrd_ps(tlb_r_ps),
    .tlbrd_vppn(tlb_r_vppn), .tlbrd_asid(tlb_r_asid),
    .tlbrd_elo0(tlb_r_elo0), .tlbrd_elo1(tlb_r_elo1),
    .tlbidx_value(csr_tlbidx), .tlbehi_value(csr_tlbehi),
    .tlbelo0_value(csr_tlbelo0), .tlbelo1_value(csr_tlbelo1),
    .asid(csr_asid), .tlb_w_e(tlb_w_e),
    .crmd_da_value(crmd_da), .crmd_pg_value(crmd_pg),
    .crmd_datf_value(crmd_datf), .crmd_datm_value(crmd_datm),
    .crmd_plv_value(crmd_plv), .dmw0_value(dmw0), .dmw1_value(dmw1)
);

// Port 1 is shared by data translation, TLBSRCH and INVTLB. Serialized
// TLB instructions cannot overlap a younger data access. Use INVTLB(0) to clear E
// during reset; the standalone TLB interface needs no extra reset port.
tlb #(.TLBNUM(16)) u_tlb(
    .clk(clk),
    .s0_vppn(if_pc[31:13]), .s0_va_bit12(if_pc[12]), .s0_asid(csr_asid),
    .s0_found(if_tlb_found), .s0_index(), .s0_ppn(if_tlb_ppn),
    .s0_ps(if_tlb_ps), .s0_plv(if_tlb_plv), .s0_mat(if_tlb_mat), .s0_d(), .s0_v(if_tlb_v),
    .s1_vppn(wb_invtlb ? wb_invtlb_args[18:0] :
             wb_tlbsrch ? csr_tlbehi[31:13] : exe_alu_result[31:13]),
    .s1_va_bit12(exe_alu_result[12]), .s1_asid(wb_invtlb ? wb_invtlb_args[28:19] : csr_asid),
    .s1_found(tlb_found), .s1_index(tlb_index),
    .s1_ppn(data_tlb_ppn), .s1_ps(data_tlb_ps), .s1_plv(data_tlb_plv),
    .s1_mat(data_tlb_mat), .s1_d(data_tlb_d), .s1_v(data_tlb_v),
    .invtlb_valid(reset || wb_invtlb), .invtlb_op(reset ? 5'd0 : wb_invtlb_args[33:29]),
    .we(wb_tlbwr || wb_tlbfill), .w_index(wb_tlbfill ? tlb_fill_index : csr_tlbidx[3:0]),
    .w_e(tlb_w_e), .w_vppn(csr_tlbehi[31:13]), .w_ps(csr_tlbidx[29:24]),
    .w_asid(csr_asid), .w_g(csr_tlbelo0[6] && csr_tlbelo1[6]),
    .w_ppn0(csr_tlbelo0[27:8]), .w_plv0(csr_tlbelo0[3:2]),
    .w_mat0(csr_tlbelo0[5:4]), .w_d0(csr_tlbelo0[1]), .w_v0(csr_tlbelo0[0]),
    .w_ppn1(csr_tlbelo1[27:8]), .w_plv1(csr_tlbelo1[3:2]),
    .w_mat1(csr_tlbelo1[5:4]), .w_d1(csr_tlbelo1[1]), .w_v1(csr_tlbelo1[0]),
    .r_index(csr_tlbidx[3:0]), .r_e(tlb_r_e), .r_vppn(tlb_r_vppn),
    .r_ps(tlb_r_ps), .r_asid(tlb_r_asid), .r_g(tlb_r_g),
    .r_ppn0(tlb_r_ppn0), .r_plv0(tlb_r_plv0), .r_mat0(tlb_r_mat0),
    .r_d0(tlb_r_d0), .r_v0(tlb_r_v0),
    .r_ppn1(tlb_r_ppn1), .r_plv1(tlb_r_plv1), .r_mat1(tlb_r_mat1),
    .r_d1(tlb_r_d1), .r_v1(tlb_r_v1)
);

// LA32 address translation: direct addressing, then direct-mapped windows,
// then a paired-page TLB entry. The large-page offset is VA[20:0] (PS=21).
wire paging = !crmd_da && crmd_pg;
wire dmw0_enable = (crmd_plv == 2'd0 && dmw0[0]) ||
                   (crmd_plv == 2'd3 && dmw0[3]);
wire dmw1_enable = (crmd_plv == 2'd0 && dmw1[0]) ||
                   (crmd_plv == 2'd3 && dmw1[3]);
wire if_dmw0 = dmw0_enable && if_pc[31:29] == dmw0[31:29];
wire if_dmw1 = dmw1_enable && if_pc[31:29] == dmw1[31:29];
wire data_dmw0 = dmw0_enable && exe_alu_result[31:29] == dmw0[31:29];
wire data_dmw1 = dmw1_enable && exe_alu_result[31:29] == dmw1[31:29];
wire if_use_tlb = paging && !if_dmw0 && !if_dmw1;
wire data_use_tlb = paging && !data_dmw0 && !data_dmw1;
wire [1:0] if_mat = !paging ? crmd_datf :
                     if_dmw0 ? dmw0[5:4] : if_dmw1 ? dmw1[5:4] : if_tlb_mat;
wire [1:0] data_mat = !paging ? crmd_datm :
                       data_dmw0 ? dmw0[5:4] : data_dmw1 ? dmw1[5:4] : data_tlb_mat;
assign inst_sram_uncache = if_req_held ? if_held_uncache : (if_mat != 2'b01);
assign data_sram_uncache = data_mat != 2'b01;
wire [31:0] if_paddr = !paging ? if_pc :
                       if_dmw0 ? {dmw0[27:25], if_pc[28:0]} :
                       if_dmw1 ? {dmw1[27:25], if_pc[28:0]} :
                       if_tlb_ps == 6'd21 ? {if_tlb_ppn[19:9], if_pc[20:0]} :
                                           {if_tlb_ppn, if_pc[11:0]};
wire [31:0] data_paddr = !paging ? exe_alu_result :
                         data_dmw0 ? {dmw0[27:25], exe_alu_result[28:0]} :
                         data_dmw1 ? {dmw1[27:25], exe_alu_result[28:0]} :
                         data_tlb_ps == 6'd21 ? {data_tlb_ppn[19:9], exe_alu_result[20:0]} :
                                               {data_tlb_ppn, exe_alu_result[11:0]};
wire if_fetch_ex = (|if_pc[1:0]) ||
                   (if_use_tlb && (!if_tlb_found || !if_tlb_v || crmd_plv > if_tlb_plv));
wire [5:0] if_fetch_ecode = (|if_pc[1:0]) ? 6'h08 :
                            !if_tlb_found ? 6'h3f : !if_tlb_v ? 6'h03 : 6'h07;
assign exe_tlb_ex = exe_valid && (exe_mem_we || exe_res_from_mem) && data_use_tlb &&
                    (!tlb_found || !data_tlb_v || crmd_plv > data_tlb_plv ||
                     (exe_mem_we && !data_tlb_d));
wire [5:0] data_tlb_ecode = !tlb_found ? 6'h3f :
                           !data_tlb_v ? (exe_mem_we ? 6'h02 : 6'h01) :
                           crmd_plv > data_tlb_plv ? 6'h07 : 6'h04;

/*
Forwarding unit
*/
// Forward completed results back to the decode stage.  The newest producer
// has priority: EXE, then MEM, then WB, and finally the register file.
wire [31:0] exe_forward_value;
wire [31:0] mem_forward_value;
wire [31:0] wb_forward_value;
assign exe_forward_value = exe_final_result;
assign mem_forward_value = mem_csr_read ? mem_csr_rvalue :
                           mem_res_from_mem ? mem_result : mem_alu_result;
assign wb_forward_value  = wb_final_result;

assign id_rj_value =
    (exe_valid && exe_gr_we && !exe_res_from_mem && (exe_dest != 5'd0) &&
     id_rj_used && (rj == exe_dest)) ? exe_forward_value :
    (mem_valid && mem_gr_we && (mem_dest != 5'd0) &&
     id_rj_used && (rj == mem_dest)) ? mem_forward_value :
    (wb_valid && wb_gr_we && (wb_dest != 5'd0) &&
     id_rj_used && (rj == wb_dest)) ? wb_forward_value :
    rf_rdata1;

assign id_rkd_value =
    (exe_valid && exe_gr_we && !exe_res_from_mem && (exe_dest != 5'd0) &&
     id_rkd_used && (rf_raddr2 == exe_dest)) ? exe_forward_value :
    (mem_valid && mem_gr_we && (mem_dest != 5'd0) &&
     id_rkd_used && (rf_raddr2 == mem_dest)) ? mem_forward_value :
    (wb_valid && wb_gr_we && (wb_dest != 5'd0) &&
     id_rkd_used && (rf_raddr2 == wb_dest)) ? wb_forward_value :
    rf_rdata2;

assign id_rj_eq_rkd = (id_rj_value == id_rkd_value);

/*
Stalling unit: load-use bubble and multi-cycle division backpressure
*/
wire exe_load_use_hazard;
wire id_csr_hazard;
wire id_ertn_hazard;
wire id_stall;
assign exe_load_use_hazard = exe_valid && exe_gr_we && exe_res_from_mem &&
                             (exe_dest != 5'd0) &&
                             ((id_rj_used  && (rj        == exe_dest)) ||
                              (id_rkd_used && (rf_raddr2 == exe_dest)));
assign id_csr_hazard = id_valid && id_csr_read &&
                       ((exe_valid && exe_csr_we && (exe_csr_num == id_csr_num)) ||
                        (mem_valid && mem_csr_we && (mem_csr_num == id_csr_num)) ||
                        (wb_valid  && wb_csr_we  && (wb_csr_num  == id_csr_num)));
assign id_ertn_hazard = id_valid && id_ertn &&
                       ((exe_valid && exe_csr_we &&
                         ((exe_csr_num == 14'h0001) || (exe_csr_num == 14'h0006))) ||
                        (mem_valid && mem_csr_we &&
                         ((mem_csr_num == 14'h0001) || (mem_csr_num == 14'h0006))) ||
                        (wb_valid  && wb_csr_we  &&
                         ((wb_csr_num == 14'h0001) || (wb_csr_num == 14'h0006))));
wire mem_load_use_hazard = mem_valid && mem_res_from_mem && !mem_ready_go &&
                           (mem_dest != 5'd0) &&
                           ((id_rj_used && rj == mem_dest) ||
                            (id_rkd_used && rf_raddr2 == mem_dest));
assign id_stall = (exe_valid && (exe_csr_we || exe_tlb_op != TLB_NONE)) ||
                   (mem_valid && (mem_csr_we || mem_tlb_op != TLB_NONE)) ||
                   (wb_valid && (wb_csr_we || wb_tlb_op != TLB_NONE)) ||
                   exe_wait || (id_valid && (exe_load_use_hazard || mem_load_use_hazard)) ||
                   id_csr_hazard || id_ertn_hazard;

assign id_br_taken  = id_valid && !id_exception && !id_stall && !exe_br_taken && ((inst_beq && id_rj_eq_rkd) ||
                                   (inst_bne && !id_rj_eq_rkd) ||
                                    inst_jirl || inst_bl || inst_b);
assign id_br_target = (inst_beq || inst_bne || inst_bl || inst_b) ?
                      (id_pc + id_br_offs) : (id_rj_value + id_jirl_offs);

// One signed 33x33 multiplier supports both signed and unsigned high words.
wire signed [32:0] mul_a = {exe_md_op[1] & exe_alu_src1[31], exe_alu_src1};
wire signed [32:0] mul_b = {exe_md_op[1] & exe_alu_src2[31], exe_alu_src2};
wire signed [65:0] mul_product = mul_a * mul_b;

/*
Divider module
*/
wire exe_is_div = |exe_md_op[6:3];
wire exe_div_signed = exe_md_op[3] | exe_md_op[4];
reg div_busy, div_done;
reg [5:0] div_count;
reg [31:0] div_quot, div_rem, div_den;
reg div_neg_quot, div_neg_rem;
wire [32:0] div_shift = {div_rem, div_quot[31]};
wire [32:0] div_diff = div_shift - {1'b0, div_den};
wire [31:0] div_next_rem = div_diff[32] ? div_shift[31:0] : div_diff[31:0];
wire [31:0] div_next_quot = {div_quot[30:0], !div_diff[32]};
wire [31:0] div_result = (exe_md_op[4] | exe_md_op[6]) ? div_rem : div_quot;
assign exe_wait = exe_valid &&
                  ((exe_is_div && !div_done) || !mem_allowin ||
                   (exe_mem_access && !data_addr_fire));
assign exe_final_result =
    exe_csr_read ? exe_csr_rvalue :
    exe_md_op[0] ? mul_product[31:0] :
    (exe_md_op[1] | exe_md_op[2]) ? mul_product[63:32] :
    exe_is_div ? div_result : exe_alu_result;

// Restoring division: 32 iterations on magnitudes, followed by sign correction.
// Hold IF/ID/EXE while busy; older MEM/WB instructions continue to retire.
always @(posedge clk) begin
    if (reset || pipeline_flush) begin
        div_busy <= 1'b0;
        div_done <= 1'b0;
        div_count <= 6'b0;
        div_quot <= 32'b0;
        div_rem <= 32'b0;
        div_den <= 32'b0;
        div_neg_quot <= 1'b0;
        div_neg_rem <= 1'b0;
    end else if (div_busy) begin
        div_count <= div_count + 1'b1;
        if (div_count == 6'd31) begin
            div_quot <= div_neg_quot ? (~div_next_quot + 32'd1) : div_next_quot;
            div_rem <= div_neg_rem ? (~div_next_rem + 32'd1) : div_next_rem;
            div_busy <= 1'b0;
            div_done <= 1'b1;
        end else begin
            div_quot <= div_next_quot;
            div_rem <= div_next_rem;
        end
    end else begin
        if (exe_fire) div_done <= 1'b0;
        if (exe_valid && exe_is_div && !div_done) begin
            div_busy <= 1'b1;
            div_count <= 6'b0;
            div_rem <= 32'b0;
            div_quot <= (exe_div_signed && exe_alu_src1[31]) ?
                        (~exe_alu_src1 + 32'd1) : exe_alu_src1;
            div_den <= (exe_div_signed && exe_alu_src2[31]) ?
                       (~exe_alu_src2 + 32'd1) : exe_alu_src2;
            div_neg_quot <= exe_div_signed && (exe_alu_src1[31] ^ exe_alu_src2[31]);
            div_neg_rem <= exe_div_signed && exe_alu_src1[31];
        end
    end
end

// EXE stage and its SRAM request.
alu u_alu(
    .alu_op(exe_alu_op), .alu_src1(exe_alu_src1),
    .alu_src2(exe_alu_src2), .alu_result(exe_alu_result)
);
// Reserve one response slot per request. A hit passed straight to ID frees
// that slot in time for the cache to accept the next PC on the same edge.
wire if_can_issue = resetn && !reset && !if_req_held && !fetch_redirect &&
                    (!if_buf_valid || !id_stall) &&
                    (!if_wait_data || (inst_sram_data_ok && !id_stall));
wire if_new_req = if_can_issue && !if_fetch_ex;
wire if_local_fault = if_can_issue && if_fetch_ex && !if_wait_data;
wire if_live_data = inst_data_fire && !if_discard;
assign inst_sram_req   = resetn && !reset && (if_req_held || if_new_req);
assign inst_sram_wr    = 1'b0;
assign inst_sram_size  = 2'd2;
assign inst_sram_wstrb = 4'b0000;
assign inst_sram_addr  = if_req_held ? if_held_paddr : if_paddr;
assign inst_sram_wdata = 32'b0;
// Do not overlap data transactions. Older exceptions/ERTN must resolve before
// a younger load/store can cause an externally visible side effect.
assign data_sram_req   = resetn && !reset && exe_mem_access && mem_allowin &&
                        !(mem_valid && (mem_access || mem_ex || mem_ertn)) &&
                        !pipeline_flush;
assign data_sram_wr    = exe_mem_we;
assign data_sram_size  = exe_res_from_mem ? exe_load_type[1:0] : exe_store_type;
assign data_sram_wstrb = exe_mem_we ?
                         (exe_store_type[1] ? 4'b1111 :
                          exe_store_type[0] ? 4'b0011 << exe_alu_result[1:0] :
                                              4'b0001 << exe_alu_result[1:0])
                         : 4'b0000;
assign data_sram_addr  = data_paddr;
assign data_sram_wdata = exe_store_data << {exe_alu_result[1:0], 3'b000};

assign mem_load_shifted = data_sram_rdata >> {mem_alu_result[1:0], 3'b000};
assign mem_result = mem_load_type[1] ? data_sram_rdata :
                    mem_load_type[0] ? {{16{mem_load_shifted[15] & ~mem_load_type[2]}}, mem_load_shifted[15:0]} :
                                       {{24{mem_load_shifted[ 7] & ~mem_load_type[2]}}, mem_load_shifted[ 7:0]};

/*
Control hazard: result comes from EX stage, thus stall pipeline until the result is valid
*/
assign id_ex_will_branch = id_valid && 
                           (inst_blt | inst_bge | inst_bltu | inst_bgeu);
assign exe_br_taken  = exe_fire && !exe_ex && exe_may_branch && !pipeline_flush &&
                      (exe_br_cond_is_ge ^ exe_alu_result[0]);
assign exe_br_target = exe_pc + exe_br_offs;

// if_pc names the next fetch. if_resp_pc follows the presented request
// through both handshakes, even when a redirect changes if_pc in between.
always @(posedge clk) begin
    if (reset) begin
        if_pc <= 32'h1c000000;
        if_req_held <= 1'b0;
        if_wait_data <= 1'b0;
        if_discard <= 1'b0;
        if_buf_valid <= 1'b0;
        if_buf_ex <= 1'b0;
        if_buf_ecode <= 6'b0;
        if_resp_pc <= 32'b0;
    end else begin
        if_req_held <= inst_sram_req && !inst_sram_addr_ok;
        if_wait_data <= inst_addr_fire || (if_wait_data && !inst_data_fire);
        if (if_new_req) begin
            if_resp_pc <= if_pc;
            if (!inst_sram_addr_ok) begin
                if_held_paddr <= if_paddr;
                if_held_uncache <= if_mat != 2'b01;
            end
        end
        if (fetch_redirect)
            if_pc <= fetch_target;
        else if (if_new_req || if_local_fault)
            if_pc <= if_pc + 32'd4;

        if (fetch_redirect)
            if_discard <= if_req_held || (if_wait_data && !inst_data_fire);
        else if (inst_data_fire)
            if_discard <= 1'b0;

        if (fetch_redirect) begin
            if_buf_valid <= 1'b0;
        end else if (if_local_fault || (if_live_data && id_stall)) begin
            if_buf_valid <= 1'b1;
            if_buf_pc <= if_local_fault ? if_pc : if_resp_pc;
            if_buf_inst <= if_local_fault ? 32'b0 : inst_sram_rdata;
            if_buf_ex <= if_local_fault;
            if_buf_ecode <= if_local_fault ? if_fetch_ecode : 6'b0;
        end else if (!id_stall) begin
            if_buf_valid <= 1'b0;
        end
    end
end
/*
CPU pipeline: IF->ID->EX->MEM->WB
*/
// EXE waits for division, MEM capacity, or an address handshake.
// MEM holds each load/store until data_ok; WB retires each result once.
always @(posedge clk) begin
    if (reset) begin
        id_valid  <= 1'b0;
        id_fetch_ex <= 1'b0;
        id_fetch_ecode <= 6'b0;
        exe_valid <= 1'b0;
        exe_md_op <= 7'b0;
        mem_valid <= 1'b0;
        mem_access <= 1'b0;
        wb_valid  <= 1'b0;
        exe_csr_read <= 1'b0;
        exe_csr_we <= 1'b0;
        exe_csr_num <= 14'b0;
        exe_csr_rvalue <= 32'b0;
        exe_csr_wvalue <= 32'b0;
        exe_csr_wmask <= 32'b0;
        exe_ex <= 1'b0;
        exe_ecode <= 6'b0;
        exe_esubcode <= 9'b0;
        exe_ertn <= 1'b0;
        mem_csr_read <= 1'b0;
        mem_csr_we <= 1'b0;
        mem_csr_num <= 14'b0;
        mem_csr_rvalue <= 32'b0;
        mem_csr_wvalue <= 32'b0;
        mem_csr_wmask <= 32'b0;
        mem_ex <= 1'b0;
        mem_ecode <= 6'b0;
        mem_esubcode <= 9'b0;
        mem_ertn <= 1'b0;
        wb_csr_read <= 1'b0;
        wb_csr_we <= 1'b0;
        wb_csr_num <= 14'b0;
        wb_csr_rvalue <= 32'b0;
        wb_csr_wvalue <= 32'b0;
        wb_csr_wmask <= 32'b0;
        wb_ex_flag <= 1'b0;
        wb_ecode <= 6'b0;
        wb_esubcode <= 9'b0;
        wb_ertn <= 1'b0;
        exe_tlb_op <= TLB_NONE;
        mem_tlb_op <= TLB_NONE;
        wb_tlb_op <= TLB_NONE;
    end
    else if (pipeline_flush) begin
        // Exceptions, ERTN and TLB/ASID changes discard all younger stages.
        id_valid      <= 1'b0;
        exe_valid     <= 1'b0;
        mem_valid     <= 1'b0;
        mem_access    <= 1'b0;
        wb_valid      <= 1'b0;
        exe_csr_read  <= 1'b0;
        exe_csr_we    <= 1'b0;
        exe_ex        <= 1'b0;
        exe_ertn      <= 1'b0;
        mem_csr_read  <= 1'b0;
        mem_csr_we    <= 1'b0;
        mem_ex        <= 1'b0;
        mem_ertn      <= 1'b0;
        wb_csr_read   <= 1'b0;
        wb_csr_we     <= 1'b0;
        wb_ex_flag    <= 1'b0;
        wb_ertn       <= 1'b0;
        exe_tlb_op    <= TLB_NONE;
        mem_tlb_op    <= TLB_NONE;
        wb_tlb_op     <= TLB_NONE;
    end
    else begin
        if (exe_br_taken || id_br_taken) begin
            id_valid <= 1'b0;
        end else if (!id_stall) begin
            id_valid <= if_buf_valid || if_live_data;
            if (if_buf_valid || if_live_data) begin
                id_pc <= if_buf_valid ? if_buf_pc : if_resp_pc;
                id_inst <= if_buf_valid ? if_buf_inst : inst_sram_rdata;
                id_fetch_ex <= if_buf_valid && if_buf_ex;
                id_fetch_ecode <= if_buf_ecode;
            end
        end

        if (!exe_wait) begin
            if (id_stall || exe_br_taken) begin
                exe_md_op        <= 7'b0;
                exe_valid        <= 1'b0;
                exe_pc           <= 32'b0;
                exe_alu_op       <= 12'b0;
                exe_alu_src1     <= 32'b0;
                exe_alu_src2     <= 32'b0;
                exe_store_data   <= 32'b0;
                exe_dest         <= 5'b0;
                exe_gr_we        <= 1'b0;
                exe_mem_we       <= 1'b0;
                exe_res_from_mem <= 1'b0;
                exe_br_offs      <= 32'b0;
                exe_may_branch   <= 1'b0;
                exe_br_cond_is_ge <= 1'b0;
                exe_csr_read     <= 1'b0;
                exe_csr_we       <= 1'b0;
                exe_csr_num      <= 14'b0;
                exe_csr_rvalue   <= 32'b0;
                exe_csr_wvalue   <= 32'b0;
                exe_csr_wmask    <= 32'b0;
                exe_ex           <= 1'b0;
                exe_ecode        <= 6'b0;
                exe_esubcode     <= 9'b0;
                exe_ertn         <= 1'b0;
                exe_tlb_op       <= TLB_NONE;
            end
            else begin
                exe_md_op        <= id_md_op;
                exe_valid        <= id_valid;
                exe_pc           <= id_pc;
                exe_alu_op       <= id_alu_op;
                exe_alu_src1     <= id_src1_is_pc ? id_pc : id_rj_value;
                exe_alu_src2     <= id_src2_is_imm ? id_imm : id_rkd_value;
                exe_store_data   <= id_rkd_value;
                exe_dest         <= id_dest;
                exe_gr_we        <= id_gr_we;
                exe_mem_we       <= id_mem_we;
                exe_res_from_mem <= id_res_from_mem;
                exe_br_offs      <= id_br_offs;
                exe_may_branch   <= id_ex_will_branch;
                exe_br_cond_is_ge <= inst_bge | inst_bgeu;
                exe_load_type    <= id_load_type;
                exe_store_type   <= id_store_type;
                exe_csr_read     <= id_valid && id_csr_read;
                exe_csr_we       <= id_valid && id_csr_we;
                exe_csr_num      <= id_valid ? id_csr_num : 14'b0;
                exe_csr_rvalue   <= id_valid ? id_csr_rvalue : 32'b0;
                exe_csr_wvalue   <= id_valid ? id_csr_wvalue : 32'b0;
                exe_csr_wmask    <= id_valid ? id_csr_wmask : 32'b0;
                exe_ex           <= id_valid && id_exception;
                exe_ecode        <= id_ecode;
                exe_esubcode     <= 9'b0;
                exe_ertn         <= id_valid && id_ertn;
                exe_tlb_op       <= id_valid ? id_tlb_op : TLB_NONE;
                exe_invtlb_op    <= rd;
            end

        end // !exe_wait

        if (mem_allowin) begin
            mem_valid        <= exe_fire;
            mem_access       <= data_addr_fire;
            mem_pc           <= exe_pc;
            mem_alu_result   <= exe_final_result;
            mem_dest         <= exe_dest;
            mem_gr_we        <= exe_gr_we;
            mem_res_from_mem <= exe_res_from_mem;
            mem_load_type    <= exe_load_type;
            mem_csr_read     <= exe_csr_read;
            mem_csr_we       <= exe_csr_we;
            mem_csr_num      <= exe_csr_num;
            mem_csr_rvalue   <= exe_csr_rvalue;
            mem_csr_wvalue   <= exe_csr_wvalue;
            mem_csr_wmask    <= exe_csr_wmask;
            mem_ex           <= exe_valid && (exe_ex || exe_ale || exe_tlb_ex);
            mem_ecode        <= exe_ex ? exe_ecode : exe_ale ? 6'h09 :
                                exe_tlb_ex ? data_tlb_ecode : 6'b0;
            mem_esubcode     <= exe_esubcode;
            mem_ertn         <= exe_ertn;
            mem_tlb_op       <= exe_tlb_op;
            mem_invtlb_args  <= {exe_invtlb_op, exe_alu_src1[9:0], exe_store_data[31:13]};
        end

        wb_valid        <= mem_fire;
        wb_pc           <= mem_pc;
        wb_alu_result   <= mem_alu_result;
        wb_mem_result   <= mem_result;
        wb_dest         <= mem_dest;
        wb_gr_we        <= mem_gr_we;
        wb_res_from_mem <= mem_res_from_mem;
        wb_csr_read     <= mem_csr_read;
        wb_csr_we       <= mem_csr_we;
        wb_csr_num      <= mem_csr_num;
        wb_csr_rvalue   <= mem_csr_rvalue;
        wb_csr_wvalue   <= mem_csr_wvalue;
        wb_csr_wmask    <= mem_csr_wmask;
        wb_ex_flag      <= mem_ex;
        wb_ecode        <= mem_ecode;
        wb_esubcode     <= mem_esubcode;
        wb_ertn         <= mem_ertn;
        wb_tlb_op       <= mem_tlb_op;
        wb_invtlb_args  <= mem_invtlb_args;
    end
end

// WB stage
assign wb_final_result   = wb_csr_read ? wb_csr_rvalue :
                           wb_res_from_mem ? wb_mem_result : wb_alu_result;
assign rf_we             = wb_valid && wb_gr_we && !wb_ex;
assign rf_waddr          = wb_dest;
assign rf_wdata          = wb_final_result;
assign debug_wb_pc       = wb_pc;
assign debug_wb_rf_we    = {4{rf_we}};
assign debug_wb_rf_wnum  = wb_dest;
assign debug_wb_rf_wdata = wb_final_result;

endmodule
