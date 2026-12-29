`timescale 1ns / 1ps

module mycpu_top(
    input  wire        aclk,
    input  wire        aresetn,
    output wire [ 3:0] arid,
    output wire [31:0] araddr,
    output wire [ 7:0] arlen,
    output wire [ 2:0] arsize,
    output wire [ 1:0] arburst,
    output wire [ 1:0] arlock,
    output wire [ 3:0] arcache,
    output wire [ 2:0] arprot,
    output wire        arvalid,
    input  wire        arready,
    input  wire [ 3:0] rid,
    input  wire [31:0] rdata,
    input  wire [ 1:0] rresp,
    input  wire        rlast,
    input  wire        rvalid,
    output wire        rready,
    output wire [ 3:0] awid,
    output wire [31:0] awaddr,
    output wire [ 7:0] awlen,
    output wire [ 2:0] awsize,
    output wire [ 1:0] awburst,
    output wire [ 1:0] awlock,
    output wire [ 3:0] awcache,
    output wire [ 2:0] awprot,
    output wire        awvalid,
    input  wire        awready,
    output wire [ 3:0] wid,
    output wire [31:0] wdata,
    output wire [ 3:0] wstrb,
    output wire        wlast,
    output wire        wvalid,
    input  wire        wready,
    input  wire [ 3:0] bid,
    input  wire [ 1:0] bresp,
    input  wire        bvalid,
    output wire        bready,
    output wire [31:0] debug_wb_pc,
    output wire [ 3:0] debug_wb_rf_we,
    output wire [ 4:0] debug_wb_rf_wnum,
    output wire [31:0] debug_wb_rf_wdata
);

wire        inst_req, inst_wr;
wire [ 1:0] inst_size;
wire [ 3:0] inst_wstrb;
wire [31:0] inst_addr, inst_wdata, inst_rdata;
wire        inst_addr_ok, inst_data_ok;
wire        inst_uncache, data_uncache;
wire        data_req, data_wr;
wire [ 1:0] data_size;
wire [ 3:0] data_wstrb;
wire [31:0] data_addr, data_wdata, data_rdata;
wire        data_addr_ok, data_data_ok;

mycpu_core u_core(
    .clk(aclk),
    .resetn(aresetn),
    .hw_int_in(8'b0),
    .inst_sram_req(inst_req),
    .inst_sram_wr(inst_wr),
    .inst_sram_size(inst_size),
    .inst_sram_wstrb(inst_wstrb),
    .inst_sram_addr(inst_addr),
    .inst_sram_wdata(inst_wdata),
    .inst_sram_uncache(inst_uncache),
    .inst_sram_rdata(inst_rdata),
    .inst_sram_addr_ok(inst_addr_ok),
    .inst_sram_data_ok(inst_data_ok),
    .data_sram_req(data_req),
    .data_sram_wr(data_wr),
    .data_sram_size(data_size),
    .data_sram_wstrb(data_wstrb),
    .data_sram_addr(data_addr),
    .data_sram_wdata(data_wdata),
    .data_sram_uncache(data_uncache),
    .data_sram_rdata(data_rdata),
    .data_sram_addr_ok(data_addr_ok),
    .data_sram_data_ok(data_data_ok),
    .debug_wb_pc(debug_wb_pc),
    .debug_wb_rf_we(debug_wb_rf_we),
    .debug_wb_rf_wnum(debug_wb_rf_wnum),
    .debug_wb_rf_wdata(debug_wb_rf_wdata)
);

// Physically indexed/tagged ICache. Translation and permission checks remain
// in IF; only accepted physical fetch addresses reach the cache.
wire ic_rd_req, ic_rd_rdy, ic_ret_valid, ic_ret_last, ic_wr_req, ic_wr_rdy;
wire [2:0] ic_rd_type, ic_wr_type;
wire [31:0] ic_rd_addr, ic_ret_data, ic_wr_addr;
wire [3:0] ic_wr_wstrb;
wire [127:0] ic_wr_data;
cache u_icache(
    .clk(aclk), .resetn(aresetn), .valid(inst_req), .op(1'b0),
    .uncache(inst_uncache), .size(inst_size),
    .index(inst_addr[11:4]), .tag(inst_addr[31:12]), .offset(inst_addr[3:0]),
    .wstrb(4'b0), .wdata(32'b0),
    .addr_ok(inst_addr_ok), .data_ok(inst_data_ok), .rdata(inst_rdata),
    .rd_req(ic_rd_req), .rd_type(ic_rd_type), .rd_addr(ic_rd_addr),
    .rd_rdy(ic_rd_rdy), .ret_valid(ic_ret_valid), .ret_last(ic_ret_last), .ret_data(ic_ret_data),
    .wr_req(ic_wr_req), .wr_type(ic_wr_type), .wr_addr(ic_wr_addr),
    .wr_wstrb(ic_wr_wstrb), .wr_data(ic_wr_data), .wr_rdy(ic_wr_rdy)
);

// Reuse the task-20 write-back/write-allocate cache for the data port.
wire dc_rd_req, dc_rd_rdy, dc_ret_valid, dc_ret_last, dc_wr_req, dc_wr_rdy;
wire [2:0] dc_rd_type, dc_wr_type;
wire [31:0] dc_rd_addr, dc_ret_data, dc_wr_addr;
wire [3:0] dc_wr_wstrb;
wire [127:0] dc_wr_data;
cache u_dcache(
    .clk(aclk), .resetn(aresetn), .valid(data_req), .op(data_wr),
    .uncache(data_uncache), .size(data_size),
    .index(data_addr[11:4]), .tag(data_addr[31:12]), .offset(data_addr[3:0]),
    .wstrb(data_wstrb), .wdata(data_wdata),
    .addr_ok(data_addr_ok), .data_ok(data_data_ok), .rdata(data_rdata),
    .rd_req(dc_rd_req), .rd_type(dc_rd_type), .rd_addr(dc_rd_addr),
    .rd_rdy(dc_rd_rdy), .ret_valid(dc_ret_valid), .ret_last(dc_ret_last), .ret_data(dc_ret_data),
    .wr_req(dc_wr_req), .wr_type(dc_wr_type), .wr_addr(dc_wr_addr),
    .wr_wstrb(dc_wr_wstrb), .wr_data(dc_wr_data), .wr_rdy(dc_wr_rdy)
);

sram_axi_bridge u_bridge(
    .aclk(aclk),
    .aresetn(aresetn),
    .inst_rd_req(ic_rd_req), .inst_rd_type(ic_rd_type), .inst_rd_addr(ic_rd_addr),
    .inst_rd_rdy(ic_rd_rdy), .inst_ret_valid(ic_ret_valid),
    .inst_ret_last(ic_ret_last), .inst_ret_data(ic_ret_data),
    .inst_wr_req(ic_wr_req), .inst_wr_type(ic_wr_type), .inst_wr_addr(ic_wr_addr),
    .inst_wr_wstrb(ic_wr_wstrb), .inst_wr_data(ic_wr_data), .inst_wr_rdy(ic_wr_rdy),
    .data_rd_req(dc_rd_req), .data_rd_type(dc_rd_type), .data_rd_addr(dc_rd_addr),
    .data_rd_rdy(dc_rd_rdy), .data_ret_valid(dc_ret_valid),
    .data_ret_last(dc_ret_last), .data_ret_data(dc_ret_data),
    .data_wr_req(dc_wr_req), .data_wr_type(dc_wr_type), .data_wr_addr(dc_wr_addr),
    .data_wr_wstrb(dc_wr_wstrb), .data_wr_data(dc_wr_data), .data_wr_rdy(dc_wr_rdy),
    .arid(arid), .araddr(araddr), .arlen(arlen), .arsize(arsize),
    .arburst(arburst), .arlock(arlock), .arcache(arcache),
    .arprot(arprot), .arvalid(arvalid), .arready(arready),
    .rid(rid), .rdata(rdata), .rresp(rresp), .rlast(rlast),
    .rvalid(rvalid), .rready(rready),
    .awid(awid), .awaddr(awaddr), .awlen(awlen), .awsize(awsize),
    .awburst(awburst), .awlock(awlock), .awcache(awcache),
    .awprot(awprot), .awvalid(awvalid), .awready(awready),
    .wid(wid), .wdata(wdata), .wstrb(wstrb), .wlast(wlast),
    .wvalid(wvalid), .wready(wready),
    .bid(bid), .bresp(bresp), .bvalid(bvalid), .bready(bready)
);

endmodule
