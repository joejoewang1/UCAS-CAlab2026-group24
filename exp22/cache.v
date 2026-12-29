// 8 KiB, two-way, 16-byte lines. Synchronous single-port bank RAMs.
module cache(
 input clk, resetn, valid, op,
 // MAT != 01 bypasses allocation and uses a single AXI beat.
 input tri0 uncache, input [1:0] size,
 input [7:0] index, input [19:0] tag, input [3:0] offset, wstrb,
 input [31:0] wdata,
 output addr_ok, data_ok, output [31:0] rdata,
 output rd_req, output [2:0] rd_type, output [31:0] rd_addr,
 input rd_rdy, ret_valid, ret_last, input [31:0] ret_data,
 output wr_req, output [2:0] wr_type, output [31:0] wr_addr,
 output [3:0] wr_wstrb, output [127:0] wr_data, input wr_rdy
);
localparam INIT=0, IDLE=1, LOOKUP=2, MISS=3, REPLACE=4, REFILL=5, FETCH=6, UNCACHED_WRITE=7;
reg [2:0] state;
reg [7:0] init_index, req_index;
reg [19:0] req_tag;
reg [3:0] req_offset, req_wstrb;
reg [31:0] req_data;
reg req_op;//1=store,0=load
reg req_uncache;
reg [1:0] req_size;
reg [7:0] lfsr;
reg victim;
reg [1:0] refill_count;
reg wb_valid, wb_way;
reg [7:0] wb_index;
reg [1:0] wb_bank;
reg [3:0] wb_strb;
reg [31:0] wb_data;
wire [20:0] tag_q [0:1];
wire [31:0] bank_q [0:7];
reg [255:0] dirty [0:1];
wire hit0=tag_q[0][0] && tag_q[0][20:1]==req_tag;
wire hit1=tag_q[1][0] && tag_q[1][20:1]==req_tag;
wire hit=!req_uncache && (hit0 || hit1);
// A store uses its bank one cycle after lookup. Block conflicting loads.
wire conflict=!op && ((wb_valid && wb_bank==offset[3:2]) ||
                     (state==LOOKUP && req_op && req_offset[3:2]==offset[3:2]));
assign addr_ok=resetn && !conflict && (state==IDLE || (state==LOOKUP && hit));
wire accept=valid && addr_ok;
assign data_ok=resetn && ((state==LOOKUP && hit) ||
                 (state==UNCACHED_WRITE && wr_rdy) ||
                 (state==REFILL && ret_valid && (req_uncache || (req_op ? ret_last : refill_count==req_offset[3:2]))));
assign rdata=state==REFILL ? ret_data : (hit1 ? bank_q[4+req_offset[3:2]] : bank_q[req_offset[3:2]]);
assign rd_req=state==REPLACE;
assign rd_type=req_uncache ? {1'b0,req_size} : 3'b100;
assign rd_addr={req_tag,req_index,req_uncache ? req_offset : 4'b0};
wire victim_dirty=tag_q[victim][0] && dirty[victim][req_index];
assign wr_req=resetn && (state==UNCACHED_WRITE || (state==MISS && victim_dirty));
assign wr_type=req_uncache ? {1'b0,req_size} : 3'b100;
assign wr_addr=req_uncache ? {req_tag,req_index,req_offset} : {tag_q[victim][20:1],req_index,4'b0};
assign wr_wstrb=req_uncache ? req_wstrb : 4'b1111;
assign wr_data=req_uncache ? {96'b0,req_data} :
               victim ? {bank_q[7],bank_q[6],bank_q[5],bank_q[4]} : {bank_q[3],bank_q[2],bank_q[1],bank_q[0]};
wire [31:0] byte_mask={{8{req_wstrb[3]}},{8{req_wstrb[2]}},{8{req_wstrb[1]}},{8{req_wstrb[0]}}};
wire [31:0] fill_data=(req_op && refill_count==req_offset[3:2]) ?
                                    (ret_data & ~byte_mask)|(req_data & byte_mask) : ret_data;
genvar w,b;
generate for(w=0;w<2;w=w+1) begin: way
 wire tag_we=state==INIT || (state==REFILL && !req_uncache && ret_valid && ret_last && victim==w);
 wire [7:0] tag_addr=state==INIT ? init_index : (state==REFILL ? req_index : index);
 cache_tag_ram tags(clk, tag_we || accept, tag_we, tag_addr,
                       state==INIT ? 21'b0 : {req_tag,1'b1}, tag_q[w]);
 for(b=0;b<4;b=b+1) begin: bank
  wire filling=state==REFILL && !req_uncache && ret_valid && victim==w && refill_count==b;
  wire storing=wb_valid && wb_way==w && wb_bank==b;
  wire [3:0] we=filling ? 4'b1111 : (storing ? wb_strb : 4'b0);
  wire [7:0] a=filling ? req_index : (storing ? wb_index : (state==FETCH ? req_index : index));
  cache_data_ram data_ram(clk, filling || storing || accept || state==FETCH, we, a,
                          filling ? fill_data : wb_data, bank_q[w*4+b]);
 end
end endgenerate
always @(posedge clk) begin
 if(!resetn) begin
  state<=INIT; init_index<=0; wb_valid<=0; lfsr<=8'h1;
  dirty[0]<=0; dirty[1]<=0; victim<=0; refill_count<=0;
 end else begin
  lfsr<={lfsr[6:0],lfsr[7]^lfsr[5]^lfsr[4]^lfsr[3]};
  wb_valid<=state==LOOKUP && hit && req_op;
  if(state==LOOKUP && hit && req_op) begin
   wb_way<=hit1; wb_index<=req_index; wb_bank<=req_offset[3:2];
   wb_strb<=req_wstrb; wb_data<=req_data;
  end
  if(wb_valid) dirty[wb_way][wb_index]<=1'b1;
  if(accept) begin
   req_index<=index; req_tag<=tag; req_offset<=offset;
   req_op<=op; req_wstrb<=wstrb; req_data<=wdata;
   req_uncache<=uncache; req_size<=size;
  end
  case(state)
   INIT: begin init_index<=init_index+1'b1; if(init_index==8'hff) state<=IDLE; end
   IDLE: if(accept) state<=LOOKUP;
   LOOKUP: if(req_uncache) state<=req_op ? UNCACHED_WRITE : REPLACE;
           else if(hit) state<=accept ? LOOKUP : IDLE;
           else begin
            victim<=!tag_q[0][0] ? 1'b0 : (!tag_q[1][0] ? 1'b1 : lfsr[0]);
            state<=FETCH;
           end
   FETCH: state<=MISS; // Reload victim after any preceding buffered store has committed.
   MISS: if(!victim_dirty || wr_rdy) state<=REPLACE;
   UNCACHED_WRITE: if(wr_rdy) state<=IDLE;
   REPLACE: if(rd_rdy) begin state<=REFILL; refill_count<=0; end
   REFILL: if(ret_valid) begin
    refill_count<=refill_count+1'b1;
    if(ret_last) begin
     if(!req_uncache) dirty[victim][req_index]<=req_op;
     state<=IDLE;
    end
   end
   default: state<=INIT;
  endcase
 end
end
endmodule

module cache_tag_ram(input clk,en,we,input [7:0] addr,input [20:0] din,output reg [20:0] dout);
(* ram_style="block" *) reg [20:0] mem [0:255];
always @(posedge clk) if(en) begin
 if(we) mem[addr]<=din;
 else dout<=mem[addr];
end
endmodule

module cache_data_ram(input clk,en,input [3:0] we,input [7:0] addr,input [31:0] din,output reg [31:0] dout);
(* ram_style="block" *) reg [31:0] mem [0:255];
integer k;
always @(posedge clk) if(en) begin
 for(k=0;k<4;k=k+1) if(we[k]) mem[addr][k*8+:8]<=din[k*8+:8];
 dout<=mem[addr];
end
endmodule

