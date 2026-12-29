`timescale 1ns / 1ps

module sram_axi_bridge(
    input  wire        aclk,
    input  wire        aresetn,
    // Cache line interface: type=100 is four words, 000/001/010 are single beats.
    input  wire        inst_rd_req,
    input  wire [ 2:0] inst_rd_type,
    input  wire [31:0] inst_rd_addr,
    output wire        inst_rd_rdy,
    output wire        inst_ret_valid,
    output wire        inst_ret_last,
    output wire [31:0] inst_ret_data,
    input  wire        inst_wr_req,
    input  wire [ 2:0] inst_wr_type,
    input  wire [31:0] inst_wr_addr,
    input  wire [ 3:0] inst_wr_wstrb,
    input  wire [127:0] inst_wr_data,
    output wire        inst_wr_rdy,
    input  wire        data_rd_req,
    input  wire [ 2:0] data_rd_type,
    input  wire [31:0] data_rd_addr,
    output wire        data_rd_rdy,
    output wire        data_ret_valid,
    output wire        data_ret_last,
    output wire [31:0] data_ret_data,
    input  wire        data_wr_req,
    input  wire [ 2:0] data_wr_type,
    input  wire [31:0] data_wr_addr,
    input  wire [ 3:0] data_wr_wstrb,
    input  wire [127:0] data_wr_data,
    output wire        data_wr_rdy,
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
    output wire        bready
);

localparam [2:0] IDLE       = 3'd0;
localparam [2:0] READ_ADDR  = 3'd1;
localparam [2:0] READ_DATA  = 3'd2;
localparam [2:0] WRITE_SEND = 3'd4;
localparam [2:0] WRITE_WAIT = 3'd5;

reg [2:0] state;
reg       from_data;
reg [31:0] req_addr;
reg [ 2:0] req_size;
reg [ 7:0] req_len;
reg [127:0] req_wdata;
reg [ 3:0] req_wstrb;
reg [ 1:0] write_beat;
reg       aw_done;
reg       w_done;

// Accept requests into the bridge buffer before asserting AXI VALID.
// DCache writes precede its refills; ICache uses the remaining bus slots.
wire accept_data_write = data_wr_req && data_wr_rdy;
wire accept_data_read  = data_rd_req && data_rd_rdy;
wire accept_write = inst_wr_req && inst_wr_rdy;
wire accept_read  = inst_rd_req && inst_rd_rdy;

assign data_wr_rdy = aresetn && (state == IDLE);
assign data_rd_rdy = data_wr_rdy && !data_wr_req;
assign inst_wr_rdy = data_rd_rdy && !data_rd_req;
assign inst_rd_rdy = inst_wr_rdy && !inst_wr_req;

wire aw_fire   = awvalid && awready;
wire w_fire    = wvalid && wready;
wire read_fire = rvalid && rready;

// One complete transaction at a time also orders every refill after a write
// response. AW and W can complete independently under AXI backpressure.
always @(posedge aclk) begin
    if (!aresetn) begin
        state       <= IDLE;
        from_data   <= 1'b0;
        req_addr    <= 32'b0;
        req_size    <= 3'b0;
        req_len     <= 8'b0;
        req_wdata   <= 128'b0;
        req_wstrb   <= 4'b0;
        write_beat  <= 2'b0;
        aw_done     <= 1'b0;
        w_done      <= 1'b0;
    end else begin
        case (state)
            IDLE: begin
                aw_done    <= 1'b0;
                w_done     <= 1'b0;
                write_beat <= 2'b0;
                if (accept_data_write) begin
                    from_data <= 1'b1;
                    req_addr  <= data_wr_addr;
                    req_size  <= (data_wr_type == 3'b100) ? 3'd2 : data_wr_type;
                    req_len   <= (data_wr_type == 3'b100) ? 8'd3 : 8'd0;
                    req_wdata <= data_wr_data;
                    req_wstrb <= data_wr_wstrb;
                    state     <= WRITE_SEND;
                end else if (accept_data_read) begin
                    from_data <= 1'b1;
                    req_addr  <= data_rd_addr;
                    req_size  <= (data_rd_type == 3'b100) ? 3'd2 : data_rd_type;
                    req_len   <= (data_rd_type == 3'b100) ? 8'd3 : 8'd0;
                    state     <= READ_ADDR;
                end else if (accept_write) begin
                    from_data <= 1'b0;
                    req_addr  <= inst_wr_addr;
                    req_size  <= (inst_wr_type == 3'b100) ? 3'd2 : inst_wr_type;
                    req_len   <= (inst_wr_type == 3'b100) ? 8'd3 : 8'd0;
                    req_wdata <= inst_wr_data;
                    req_wstrb <= inst_wr_wstrb;
                    state     <= WRITE_SEND;
                end else if (accept_read) begin
                    from_data <= 1'b0;
                    req_addr  <= inst_rd_addr;
                    req_size  <= (inst_rd_type == 3'b100) ? 3'd2 : inst_rd_type;
                    req_len   <= (inst_rd_type == 3'b100) ? 8'd3 : 8'd0;
                    state     <= READ_ADDR;
                end
            end
            READ_ADDR: begin
                if (arvalid && arready) begin
                    state <= READ_DATA;
                end
            end
            READ_DATA: begin
                if (read_fire && rlast) begin
                    state <= IDLE;
                end
            end
            WRITE_SEND: begin
                if (aw_fire) aw_done <= 1'b1;
                if (w_fire) begin
                    if (wlast) begin
                        w_done <= 1'b1;
                    end else begin
                        write_beat <= write_beat + 1'b1;
                    end
                end
                if ((aw_done || aw_fire) && (w_done || (w_fire && wlast))) begin
                    state <= WRITE_WAIT;
                end
            end
            WRITE_WAIT: begin
                if (bvalid && bready) begin
                    state <= IDLE;
                end
            end
            default: state <= IDLE;
        endcase
    end
end

assign data_ret_valid = read_fire && from_data;
assign data_ret_last  = data_ret_valid && rlast;
assign data_ret_data  = rdata;

// Forward each accepted instruction R beat, including the critical word.
assign inst_ret_valid = read_fire && !from_data;
assign inst_ret_last  = inst_ret_valid && rlast;
assign inst_ret_data  = rdata;

assign arid    = from_data ? 4'd1 : 4'd0;
assign araddr  = req_addr;
assign arlen   = req_len;
assign arsize  = req_size;
assign arburst = 2'b01;
assign arlock  = 2'b00;
assign arcache = 4'b0000;
assign arprot  = 3'b000;
assign arvalid = aresetn && (state == READ_ADDR);
assign rready  = aresetn && (state == READ_DATA) &&
                 (rid == (from_data ? 4'd1 : 4'd0));

assign awid    = from_data ? 4'd1 : 4'd0;
assign awaddr  = req_addr;
assign awlen   = req_len;
assign awsize  = req_size;
assign awburst = 2'b01;
assign awlock  = 2'b00;
assign awcache = 4'b0000;
assign awprot  = 3'b000;
assign awvalid = aresetn && (state == WRITE_SEND) && !aw_done;
assign wid     = from_data ? 4'd1 : 4'd0;
assign wdata   = req_wdata[write_beat * 32 +: 32];
assign wstrb   = req_wstrb;
assign wlast   = {6'b0, write_beat} == req_len;
assign wvalid  = aresetn && (state == WRITE_SEND) && !w_done;
assign bready  = aresetn && (state == WRITE_WAIT) &&
                 (bid == (from_data ? 4'd1 : 4'd0));

endmodule
