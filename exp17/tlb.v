`timescale 1ns / 1ps

module tlb
#(
    parameter TLBNUM = 16
)
(
    input  wire                      clk,

    // search port 0 (for fetch)
    input  wire [              18:0] s0_vppn,
    input  wire                      s0_va_bit12,
    input  wire [               9:0] s0_asid,
    output wire                      s0_found, //1 if hit
    output wire [$clog2(TLBNUM)-1:0] s0_index,
    output wire [              19:0] s0_ppn,
    output wire [               5:0] s0_ps,
    output wire [               1:0] s0_plv,
    output wire [               1:0] s0_mat,
    output wire                      s0_d,
    output wire                      s0_v,

    // search port 1 (for load/store)
    input  wire [              18:0] s1_vppn,
    input  wire                      s1_va_bit12,
    input  wire [               9:0] s1_asid,
    output wire                      s1_found,
    output wire [$clog2(TLBNUM)-1:0] s1_index,
    output wire [              19:0] s1_ppn,
    output wire [               5:0] s1_ps,
    output wire [               1:0] s1_plv,
    output wire [               1:0] s1_mat,
    output wire                      s1_d,
    output wire                      s1_v,

    // invtlb opcode
    input  wire                      invtlb_valid,
    input  wire [               4:0] invtlb_op,

    // write port
    input  wire                      we,     //w(rite) e(nable)
    input  wire [$clog2(TLBNUM)-1:0] w_index,
    input  wire                      w_e,
    input  wire [              18:0] w_vppn,
    input  wire [               5:0] w_ps,
    input  wire [               9:0] w_asid,
    input  wire                      w_g,
    input  wire [              19:0] w_ppn0,
    input  wire [               1:0] w_plv0,
    input  wire [               1:0] w_mat0,
    input  wire                      w_d0,
    input  wire                      w_v0,
    input  wire [              19:0] w_ppn1,
    input  wire [               1:0] w_plv1,
    input  wire [               1:0] w_mat1,
    input  wire                      w_d1,
    input  wire                      w_v1,

    // read port
    input  wire [$clog2(TLBNUM)-1:0] r_index,
    output wire                      r_e,
    output wire [              18:0] r_vppn,
    output wire [               5:0] r_ps,
    output wire [               9:0] r_asid,
    output wire                      r_g,
    output wire [              19:0] r_ppn0,
    output wire [               1:0] r_plv0,
    output wire [               1:0] r_mat0,
    output wire                      r_d0,
    output wire                      r_v0,
    output wire [              19:0] r_ppn1,
    output wire [               1:0] r_plv1,
    output wire [               1:0] r_mat1,
    output wire                      r_d1,
    output wire                      r_v1
);

reg  [TLBNUM-1:0] tlb_e;
reg  [TLBNUM-1:0] tlb_ps4MB; //pagesize 1:4MB, 0:4KB
reg  [      18:0] tlb_vppn     [TLBNUM-1:0];
reg  [       9:0] tlb_asid     [TLBNUM-1:0];
reg               tlb_g        [TLBNUM-1:0];
reg  [      19:0] tlb_ppn0     [TLBNUM-1:0];
reg  [       1:0] tlb_plv0     [TLBNUM-1:0];
reg  [       1:0] tlb_mat0     [TLBNUM-1:0];
reg               tlb_d0       [TLBNUM-1:0];
reg               tlb_v0       [TLBNUM-1:0];
reg  [      19:0] tlb_ppn1     [TLBNUM-1:0];
reg  [       1:0] tlb_plv1     [TLBNUM-1:0];
reg  [       1:0] tlb_mat1     [TLBNUM-1:0];
reg               tlb_d1       [TLBNUM-1:0];
reg               tlb_v1       [TLBNUM-1:0];

wire [$clog2(TLBNUM)-1:0] cur_w_index;
assign cur_w_index = w_index;

//TLB read logics
assign r_e    = tlb_e     [r_index];
assign r_ps   = tlb_ps4MB [r_index] ? 6'd21 : 6'd12;
assign r_vppn = tlb_vppn  [r_index];
assign r_asid = tlb_asid  [r_index];
assign r_g    = tlb_g     [r_index];
assign r_ppn0 = tlb_ppn0  [r_index];
assign r_plv0 = tlb_plv0  [r_index];
assign r_mat0 = tlb_mat0  [r_index];
assign r_d0   = tlb_d0    [r_index];
assign r_v0   = tlb_v0    [r_index];
assign r_ppn1 = tlb_ppn1  [r_index];
assign r_plv1 = tlb_plv1  [r_index];
assign r_mat1 = tlb_mat1  [r_index];
assign r_d1   = tlb_d1    [r_index];
assign r_v1   = tlb_v1    [r_index];

//TLB search logics
wire [TLBNUM-1 : 0] match0;
wire [TLBNUM-1 : 0] match1;
wire [TLBNUM-1 : 0] inv_match;

genvar i;
generate
    for (i = 0; i < TLBNUM; i = i + 1) begin : gen_tlb_search
        wire cond1, cond2, cond30, cond31, cond40, cond41; //refer to the method on the handbook
        assign cond1  = ~tlb_g[i];
        assign cond2  = tlb_g[i];
        assign cond30 = (s0_asid == tlb_asid[i]);
        assign cond31 = (s1_asid == tlb_asid[i]);
        assign cond40 = (s0_vppn[18:9] == tlb_vppn[i][18:9])
                        && (tlb_ps4MB[i] || (s0_vppn[8:0] == tlb_vppn[i][8:0]));
        assign cond41 = (s1_vppn[18:9] == tlb_vppn[i][18:9])
                        && (tlb_ps4MB[i] || (s1_vppn[8:0] == tlb_vppn[i][8:0]));
        //TLB index search
        assign match0[i] = (cond2 || cond30) && cond40 && tlb_e[i];
        assign match1[i] = (cond2 || cond31) && cond41 && tlb_e[i];
        //INVTLB index search
        assign inv_match[i] = (invtlb_op == 5'd0 || invtlb_op == 5'd1) ? cond1 || cond2 :
                              (invtlb_op == 5'd2) ? cond2 : (invtlb_op == 5'd3) ? cond1 :
                              (invtlb_op == 5'd4) ? cond1 && cond31 :
                              (invtlb_op == 5'd5) ? cond1 && cond31 && cond41 :
                              (invtlb_op == 5'd6) ? (cond2 || cond31) && cond41 : 1'b0;
    end
endgenerate

//priority encoder to calculate the index
reg [$clog2(TLBNUM)-1:0] match0_index;
reg [$clog2(TLBNUM)-1:0] match1_index;
reg match0_found, match1_found;
integer index;
always @(*) begin
    match0_index = 0;
    match0_found = 1'b0;
    match1_index = 0;
    match1_found = 1'b0;
    for (index = 0; index < TLBNUM; index = index + 1) begin
        if (match0[index] && !match0_found) begin
            match0_index = index;
            match0_found = 1'b1;
        end
    end
    for (index = 0; index < TLBNUM; index = index + 1) begin
        if (match1[index] && !match1_found) begin
            match1_index = index;
            match1_found = 1'b1;
        end
    end
end

assign s0_found = match0_found;
assign s0_index = match0_index;
assign s1_found = match1_found;
assign s1_index = match1_index;

//select the correct page
assign s0_ps = tlb_ps4MB [match0_index] ? 6'd21 : 6'd12;
assign s1_ps = tlb_ps4MB [match1_index] ? 6'd21 : 6'd12;

wire s0_odd, s1_odd;
assign s0_odd = tlb_ps4MB [match0_index] ? s0_vppn[8] : s0_va_bit12;
assign s1_odd = tlb_ps4MB [match1_index] ? s1_vppn[8] : s1_va_bit12;

assign s0_ppn = s0_odd ? tlb_ppn1 [match0_index] : tlb_ppn0[match0_index];
assign s0_plv = s0_odd ? tlb_plv1 [match0_index] : tlb_plv0[match0_index];
assign s0_mat = s0_odd ? tlb_mat1 [match0_index] : tlb_mat0[match0_index];
assign s0_d   = s0_odd ? tlb_d1   [match0_index] : tlb_d0  [match0_index];
assign s0_v   = s0_odd ? tlb_v1   [match0_index] : tlb_v0  [match0_index];
assign s1_ppn = s1_odd ? tlb_ppn1 [match1_index] : tlb_ppn0[match1_index];
assign s1_plv = s1_odd ? tlb_plv1 [match1_index] : tlb_plv0[match1_index];
assign s1_mat = s1_odd ? tlb_mat1 [match1_index] : tlb_mat0[match1_index];
assign s1_d   = s1_odd ? tlb_d1   [match1_index] : tlb_d0  [match1_index];
assign s1_v   = s1_odd ? tlb_v1   [match1_index] : tlb_v0  [match1_index];

//TLB write logics
integer invtlb_index;
always @(posedge clk) begin
    if (invtlb_valid) begin
        for (invtlb_index = 0; invtlb_index < TLBNUM; invtlb_index = invtlb_index + 1) begin
            if (inv_match[invtlb_index]) begin
                tlb_e[invtlb_index] <= 1'b0;
            end
        end
    end
    else if (we) begin
        tlb_e    [cur_w_index] <= w_e;
        tlb_ps4MB[cur_w_index] <= (w_ps == 6'd21); //As shown in the handbook, use 21 in correspondece with Linux kernel
        tlb_vppn [cur_w_index] <= w_vppn;
        tlb_asid [cur_w_index] <= w_asid;
        tlb_g    [cur_w_index] <= w_g;
        tlb_ppn0 [cur_w_index] <= w_ppn0;
        tlb_plv0 [cur_w_index] <= w_plv0;
        tlb_mat0 [cur_w_index] <= w_mat0;
        tlb_d0   [cur_w_index] <= w_d0;
        tlb_v0   [cur_w_index] <= w_v0;
        tlb_ppn1 [cur_w_index] <= w_ppn1;
        tlb_plv1 [cur_w_index] <= w_plv1;
        tlb_mat1 [cur_w_index] <= w_mat1;
        tlb_d1   [cur_w_index] <= w_d1;
        tlb_v1   [cur_w_index] <= w_v1;
    end
end
endmodule
