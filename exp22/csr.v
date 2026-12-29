module csr(
    input  wire        clk,
    input  wire        reset,
    input  wire [7:0]  hw_int_in,

    input  wire [13:0] csr_num,
    output wire [31:0] csr_rvalue,
    input  wire        csr_we,
    input  wire [13:0] csr_w_num,
    input  wire [31:0] csr_wmask,
    input  wire [31:0] csr_wvalue,

    input wire [31:0] wb_badv, output wire has_int,
    input  wire        wb_ex,
    input  wire [31:0] wb_ex_pc,
    input  wire [ 5:0] wb_ecode,
    input  wire [ 8:0] wb_esubcode,
    input  wire        ertn_flush,

    output wire [31:0] ex_entry,
    output wire [31:0] era_value,

    // TLB instructions commit at WB, alongside ordinary CSR writes.
    input  wire        tlbsrch_en,
    input  wire        tlbsrch_found,
    input  wire [ 3:0] tlbsrch_index,
    input  wire        tlbrd_en,
    input  wire        tlbrd_e,
    input  wire [ 5:0] tlbrd_ps,
    input  wire [18:0] tlbrd_vppn,
    input  wire [ 9:0] tlbrd_asid,
    input  wire [31:0] tlbrd_elo0,
    input  wire [31:0] tlbrd_elo1,
    output reg  [31:0] tlbidx_value,
    output reg  [31:0] tlbehi_value,
    output reg  [31:0] tlbelo0_value,
    output reg  [31:0] tlbelo1_value,
    output reg  [ 9:0] asid,
    output wire        tlb_w_e,
    
    //Direct CSR output for virtual address translation
    output wire        crmd_da_value,
    output wire        crmd_pg_value,
    output wire [ 1:0] crmd_datf_value,
    output wire [ 1:0] crmd_datm_value,
    output wire [ 1:0] crmd_plv_value,
    output wire [31:0] dmw0_value,
    output wire [31:0] dmw1_value
);

localparam [13:0] CSR_CRMD   = 14'h0000;
localparam [13:0] CSR_PRMD   = 14'h0001;
localparam [13:0] CSR_ESTAT  = 14'h0005;
localparam [13:0] CSR_ERA    = 14'h0006;
localparam [13:0] CSR_EENTRY = 14'h000c;
localparam [13:0] CSR_TLBIDX = 14'h0010;
localparam [13:0] CSR_TLBEHI = 14'h0011;
localparam [13:0] CSR_TLBELO0= 14'h0012;
localparam [13:0] CSR_TLBELO1= 14'h0013;
localparam [13:0] CSR_ASID   = 14'h0018;
localparam [13:0] CSR_TLBRENTRY = 14'h0088;
localparam [13:0] CSR_SAVE0  = 14'h0030;
localparam [13:0] CSR_SAVE1  = 14'h0031;
localparam [13:0] CSR_SAVE2  = 14'h0032;
localparam [13:0] CSR_SAVE3  = 14'h0033;
localparam [13:0] CSR_DMW0   = 14'h0180;
localparam [13:0] CSR_DMW1   = 14'h0181;

reg [1:0]  crmd_plv;
reg        crmd_ie;
reg        crmd_da;
reg        crmd_pg;
reg [1:0]  crmd_datf, crmd_datm;
reg [1:0]  prmd_pplv;
reg        prmd_pie;
reg [12:0] estat_is;
reg [5:0]  estat_ecode;
reg [8:0]  estat_esubcode;
reg [31:0] era_pc;
reg [25:0] eentry_va;
reg [31:0] save0_data;
reg [31:0] save1_data;
reg [31:0] save2_data;
reg [31:0] save3_data;
reg [25:0] tlbrentry_pa;
reg [31:0] dmw0;
reg [31:0] dmw1;

wire [31:0] crmd_value = {23'b0, crmd_datm, crmd_datf, crmd_pg, crmd_da,
                           crmd_ie, crmd_plv};
wire [31:0] prmd_value = {29'b0, prmd_pie, prmd_pplv};
wire [31:0] estat_value = {1'b0, estat_esubcode, estat_ecode,
                            3'b0, estat_is};
wire [31:0] eentry_value = {eentry_va, 6'b0};

assign crmd_da_value  = crmd_da;
assign crmd_pg_value  = crmd_pg;
assign crmd_datf_value = crmd_datf;
assign crmd_datm_value = crmd_datm;
assign crmd_plv_value = crmd_plv;
assign dmw0_value     = {dmw0[31:29], 1'b0, dmw0[27:25], 19'b0,
                         dmw0[5:3], 2'b0, dmw0[0]};
assign dmw1_value     = {dmw1[31:29], 1'b0, dmw1[27:25], 19'b0,
                         dmw1[5:3], 2'b0, dmw1[0]};
assign tlb_w_e = (estat_ecode == 6'h3f) || !tlbidx_value[31];
wire tlb_exception = wb_ecode == 6'h3f ||
                     (wb_ecode >= 6'h01 && wb_ecode <= 6'h04) ||
                     wb_ecode == 6'h07;

// Store only implemented fields; reserved bits always read as zero.
always @(posedge clk) begin
    if (reset) begin
        tlbidx_value  <= 32'b0;
        tlbehi_value  <= 32'b0;
        tlbelo0_value <= 32'b0;
        tlbelo1_value <= 32'b0;
        asid          <= 10'b0;
        tlbrentry_pa  <= 26'b0;
    end else begin
        if (tlbsrch_en) begin
            tlbidx_value[31] <= !tlbsrch_found;
            if (tlbsrch_found) tlbidx_value[3:0] <= tlbsrch_index;
        end else if (tlbrd_en) begin
            tlbidx_value <= {~tlbrd_e, 1'b0, tlbrd_e ? tlbrd_ps : 6'b0,
                             20'b0, tlbidx_value[3:0]};
        end else if (csr_we && csr_w_num == CSR_TLBIDX)
            tlbidx_value <= ((tlbidx_value & ~csr_wmask) |
                            (csr_wvalue & csr_wmask)) & 32'hbf00000f;

        if (wb_ex && tlb_exception)
            tlbehi_value <= {wb_badv[31:13], 13'b0};
        else if (tlbrd_en)
            tlbehi_value <= tlbrd_e ? {tlbrd_vppn, 13'b0} : 32'b0;
        else if (csr_we && csr_w_num == CSR_TLBEHI)
            tlbehi_value <= ((tlbehi_value & ~csr_wmask) |
                            (csr_wvalue & csr_wmask)) & 32'hffffe000;

        if (tlbrd_en) begin
            tlbelo0_value <= tlbrd_e ? tlbrd_elo0 : 32'b0;
            tlbelo1_value <= tlbrd_e ? tlbrd_elo1 : 32'b0;
            asid          <= tlbrd_e ? tlbrd_asid : 10'b0;
        end else if (csr_we) begin
            case (csr_w_num)
                CSR_TLBELO0:
                    tlbelo0_value <= ((tlbelo0_value & ~csr_wmask) |
                                     (csr_wvalue & csr_wmask)) & 32'h0fffff7f;
                CSR_TLBELO1:
                    tlbelo1_value <= ((tlbelo1_value & ~csr_wmask) |
                                     (csr_wvalue & csr_wmask)) & 32'h0fffff7f;
                CSR_ASID:
                    asid <= (asid & ~csr_wmask[9:0]) |
                            (csr_wvalue[9:0] & csr_wmask[9:0]);
            endcase
        end
        if (csr_we && csr_w_num == CSR_TLBRENTRY)
            tlbrentry_pa <= (tlbrentry_pa & ~csr_wmask[31:6]) |
                            (csr_wvalue[31:6] & csr_wmask[31:6]);
    end
end

reg [12:0] ecfg;
reg [31:0] badv, tid, tcfg, tval;
reg timer_en;
wire [31:0] tcfg_next = (tcfg & ~csr_wmask) | (csr_wvalue & csr_wmask);
// Hardware pending bits follow the input levels on every clock, including
// during exception entry, ERTN and CSR writes. Software cannot write them.
always @(posedge clk) begin
    if (reset) estat_is[9:2] <= 8'b0;
    else       estat_is[9:2] <= hw_int_in;
end
assign has_int = crmd_ie && (|(estat_is & ecfg));
always @(posedge clk) begin
    if (reset) begin
        ecfg <= 0; badv <= 0; tid <= 0; tcfg <= 0;
        tval <= 32'hffffffff; timer_en <= 0;
    end else begin
        if (wb_ex && (wb_ecode == 6'h08 || wb_ecode == 6'h09 || tlb_exception))
            badv <= wb_badv;
        if (csr_we && csr_w_num == 14'h04)
            ecfg <= ((ecfg & ~csr_wmask[12:0]) | (csr_wvalue[12:0] & csr_wmask[12:0])) & 13'h1bff;
        if (csr_we && csr_w_num == 14'h40)
            tid <= (tid & ~csr_wmask) | (csr_wvalue & csr_wmask);
        if (csr_we && csr_w_num == 14'h41) begin
            tcfg <= tcfg_next;
            timer_en <= tcfg_next[0];
            if (tcfg_next[0]) tval <= {tcfg_next[31:2],2'b0};
        end else if (timer_en) begin
            if (tval == 0) begin
                tval <= tcfg[1] ? {tcfg[31:2],2'b0} : 32'hffffffff;
                timer_en <= tcfg[1];
            end else tval <= tval - 1'b1;
        end
    end
end
always @(posedge clk) begin
    if (reset) estat_is[11] <= 0;
    else if (timer_en && tval == 0) estat_is[11] <= 1;
    else if (csr_we && csr_w_num == 14'h44 && csr_wmask[0] && csr_wvalue[0])
        estat_is[11] <= 0;
end
assign csr_rvalue =
    ({32{csr_num == 14'h04}} & {19'b0,ecfg}) |
    ({32{csr_num == 14'h07}} & badv) |
    ({32{csr_num == 14'h40}} & tid) |
    ({32{csr_num == 14'h41}} & tcfg) |
    ({32{csr_num == 14'h42}} & tval) |
    ({32{csr_num == CSR_CRMD}}   & crmd_value) |
    ({32{csr_num == CSR_PRMD}}   & prmd_value) |
    ({32{csr_num == CSR_ESTAT}}  & estat_value) |
    ({32{csr_num == CSR_ERA}}    & era_pc) |
    ({32{csr_num == CSR_EENTRY}} & eentry_value) |
    ({32{csr_num == CSR_TLBIDX}} & tlbidx_value) |
    ({32{csr_num == CSR_TLBEHI}} & tlbehi_value) |
    ({32{csr_num == CSR_TLBELO0}} & tlbelo0_value) |
    ({32{csr_num == CSR_TLBELO1}} & tlbelo1_value) |
    ({32{csr_num == CSR_ASID}} & {8'b0, 8'd10, 6'b0, asid}) |
    ({32{csr_num == CSR_TLBRENTRY}} & {tlbrentry_pa, 6'b0}) |
    ({32{csr_num == CSR_SAVE0}}  & save0_data) |
    ({32{csr_num == CSR_SAVE1}}  & save1_data) |
    ({32{csr_num == CSR_SAVE2}}  & save2_data) |
    ({32{csr_num == CSR_SAVE3}}  & save3_data) |
    ({32{csr_num == CSR_DMW0}}   & dmw0_value) |
    ({32{csr_num == CSR_DMW1}}   & dmw1_value);

assign ex_entry  = wb_ecode == 6'h3f ? {tlbrentry_pa, 6'b0} : eentry_value;
assign era_value = era_pc;

always @(posedge clk) begin
    if (reset) begin
        crmd_plv      <= 2'b00;
        crmd_ie       <= 1'b0;
        crmd_da       <= 1'b1;
        crmd_pg       <= 1'b0;
        crmd_datf     <= 2'b0;
        crmd_datm     <= 2'b0;
        prmd_pplv     <= 2'b00;
        prmd_pie      <= 1'b0;
        estat_is[1:0] <= 0; estat_is[10] <= 0; estat_is[12] <= 0;
        estat_ecode   <= 6'b0;
        estat_esubcode<= 9'b0;
        era_pc        <= 32'b0;
        eentry_va     <= 26'b0;
        save0_data    <= 32'b0;
        save1_data    <= 32'b0;
        save2_data    <= 32'b0;
        save3_data    <= 32'b0;
        dmw0          <= 32'b0;
        dmw1          <= 32'b0;
    end
    else if (wb_ex) begin
        // Exception entry saves the old execution mode before entering PLV0.
        prmd_pplv      <= crmd_plv;
        prmd_pie       <= crmd_ie;
        crmd_plv       <= 2'b00;
        crmd_ie        <= 1'b0;
        if (wb_ecode == 6'h3f) begin
            crmd_da       <= 1'b1;
            crmd_pg       <= 1'b0;
        end
        era_pc         <= wb_ex_pc;
        estat_ecode    <= wb_ecode;
        estat_esubcode <= wb_esubcode;
    end
    else if (ertn_flush) begin
        crmd_plv <= prmd_pplv;
        crmd_ie  <= prmd_pie;
        if (estat_ecode == 6'h3f) begin
            crmd_da       <= 1'b0;
            crmd_pg       <= 1'b1;
        end
    end
    else if (csr_we) begin
        case (csr_w_num)
            CSR_CRMD: begin
                crmd_plv <= (csr_wmask[1:0] & csr_wvalue[1:0]) |
                            (~csr_wmask[1:0] & crmd_plv);
                crmd_ie  <= csr_wmask[2] ? csr_wvalue[2] : crmd_ie;
                crmd_da  <= csr_wmask[3] ? csr_wvalue[3] : crmd_da;
                crmd_pg  <= csr_wmask[4] ? csr_wvalue[4] : crmd_pg;
                crmd_datf <= (crmd_datf & ~csr_wmask[6:5]) |
                             (csr_wvalue[6:5] & csr_wmask[6:5]);
                crmd_datm <= (crmd_datm & ~csr_wmask[8:7]) |
                             (csr_wvalue[8:7] & csr_wmask[8:7]);
            end
            CSR_PRMD: begin
                prmd_pplv <= (csr_wmask[1:0] & csr_wvalue[1:0]) |
                             (~csr_wmask[1:0] & prmd_pplv);
                prmd_pie  <= csr_wmask[2] ? csr_wvalue[2] : prmd_pie;
            end
            CSR_ESTAT: begin
                // Only the software interrupt bits are writable in this task.
                estat_is[1:0] <= (csr_wmask[1:0] & csr_wvalue[1:0]) |
                                 (~csr_wmask[1:0] & estat_is[1:0]);
            end
            CSR_ERA: begin
                era_pc <= (csr_wmask & csr_wvalue) |
                          (~csr_wmask & era_pc);
            end
            CSR_EENTRY: begin
                eentry_va <= (csr_wmask[31:6] & csr_wvalue[31:6]) |
                             (~csr_wmask[31:6] & eentry_va);
            end
            CSR_SAVE0: begin
                save0_data <= (csr_wmask & csr_wvalue) |
                              (~csr_wmask & save0_data);
            end
            CSR_SAVE1: begin
                save1_data <= (csr_wmask & csr_wvalue) |
                              (~csr_wmask & save1_data);
            end
            CSR_SAVE2: begin
                save2_data <= (csr_wmask & csr_wvalue) |
                              (~csr_wmask & save2_data);
            end
            CSR_SAVE3: begin
                save3_data <= (csr_wmask & csr_wvalue) |
                              (~csr_wmask & save3_data);
            end
            CSR_DMW0: begin
                dmw0 <= ((csr_wmask & csr_wvalue) |
                         (~csr_wmask & dmw0)) & 32'hee000039;
            end
            CSR_DMW1: begin
                dmw1 <= ((csr_wmask & csr_wvalue) |
                         (~csr_wmask & dmw1)) & 32'hee000039;
            end
            default: begin
            end
        endcase
    end
end

endmodule


