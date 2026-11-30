`timescale 1ns / 1ps

module tlb_cpu_tb;
reg clk = 0;
always #5 clk = ~clk;
reg resetn = 0;
wire inst_req, inst_addr_ok;
wire [31:0] inst_addr;
reg inst_data_ok = 0;
reg [31:0] inst_rdata;
wire [31:0] wb_pc, wb_data;
wire [4:0] wb_rd;
wire [3:0] wb_we;
wire data_req;

mycpu_core dut(
    .clk(clk), .resetn(resetn), .hw_int_in(8'b0),
    .inst_sram_req(inst_req), .inst_sram_wr(), .inst_sram_size(),
    .inst_sram_wstrb(), .inst_sram_addr(inst_addr), .inst_sram_wdata(),
    .inst_sram_rdata(inst_rdata), .inst_sram_addr_ok(inst_addr_ok),
    .inst_sram_data_ok(inst_data_ok),
    .data_sram_req(data_req), .data_sram_wr(), .data_sram_size(),
    .data_sram_wstrb(), .data_sram_addr(), .data_sram_wdata(),
    .data_sram_rdata(32'b0), .data_sram_addr_ok(1'b0), .data_sram_data_ok(1'b0),
    .debug_wb_pc(wb_pc), .debug_wb_rf_we(wb_we),
    .debug_wb_rf_wnum(wb_rd), .debug_wb_rf_wdata(wb_data)
);

reg [31:0] rom [0:4095];
reg [31:0] expected [0:4095];
reg [31:0] check_mask [0:4095];
integer p = 0, checks = 0, expected_checks = 0, exceptions = 0;
integer i;

task emit(input [31:0] inst);
begin rom[p] = inst; p = p + 1; end
endtask
task li(input [4:0] rd, input [31:0] value);
begin
    emit(32'h14000000 | ((value >> 12) << 5) | rd);
    emit(32'h03800000 | ((value & 32'hfff) << 10) | (rd << 5) | rd);
end
endtask
task write_csr(input [13:0] num, input [31:0] value);
begin li(12, value); emit(32'h04000020 | (num << 10) | 12); end
endtask
task check_csr(input [13:0] num, input [31:0] value, input [31:0] mask);
begin
    expected[p] = value;
    check_mask[p] = mask;
    expected_checks = expected_checks + 1;
    emit(32'h04000000 | (num << 10) | 20);
end
endtask
task search(input [31:0] va, input [9:0] asid);
begin
    write_csr('h11, va); write_csr('h18, {22'b0, asid}); emit(32'h06482800);
end
endtask
task entry(input [31:0] idx, input [31:0] va,
           input [31:0] lo0, input [31:0] lo1);
begin
    write_csr('h10, idx); write_csr('h11, va);
    write_csr('h12, lo0); write_csr('h13, lo1); emit(32'h06483000);
end
endtask

initial begin
    for (i = 0; i < 4096; i = i + 1) begin
        rom[i] = 32'h03400000;
        check_mask[i] = 0;
    end
    // Reset must invalidate even entries whose other fields are unknown.
    emit(32'h06482c00);
    check_csr('h10, 32'h80000000, 32'hffffffff);
    check_csr('h18, 32'h000a0000, 32'hffffffff);

    write_csr('h10, 32'hffffffff); check_csr('h10, 32'hbf00000f, 32'hffffffff);
    write_csr('h11, 32'hffffffff); check_csr('h11, 32'hffffe000, 32'hffffffff);
    write_csr('h12, 32'hffffffff); check_csr('h12, 32'h0fffff7f, 32'hffffffff);
    write_csr('h13, 32'hffffffff); check_csr('h13, 32'h0fffff7f, 32'hffffffff);
    write_csr('h18, 32'hffffffff); check_csr('h18, 32'h000a03ff, 32'hffffffff);
    write_csr('h88, 32'hffffffff); check_csr('h88, 32'hffffffc0, 32'hffffffff);
    li(13, 32'hffff0001); li(12, 0);
    emit(32'h04000000 | ('h18 << 10) | (13 << 5) | 12); // CSRXCHG
    check_csr('h18, 32'h000a03fe, 32'hffffffff);

    write_csr('h18, 'h2aa);
    entry(32'h0c000003, 32'h12346000, 32'h0123457f, 32'h06789a3d);
    write_csr('h10, 32'h1500000f);
    search(32'h12346000, 'h2aa);
    check_csr('h10, 32'h15000003, 32'hffffffff); // Search preserves PS.
    search(32'h12346000, 'h2ab);
    check_csr('h10, 32'h95000000, 32'hff000000);
    emit(32'h06482c00);
    check_csr('h10, 32'h0c000003, 32'hffffffff);
    check_csr('h11, 32'h12346000, 32'hffffffff);
    check_csr('h12, 32'h0123453f, 32'hffffffff); // G = G0 AND G1.
    check_csr('h13, 32'h06789a3d, 32'hffffffff);
    check_csr('h18, 32'h000a02aa, 32'hffffffff);

    // INVTLB consumes forwarded rj/rk, while rd is an opcode, not a GPR.
    li(14, 'h2aa); li(15, 32'h12346000);
    emit(32'h06498005 | (14 << 5) | (15 << 10));
    emit(32'h06482c00);
    check_csr('h10, 32'h80000003, 32'hffffffff);
    check_csr('h11, 0, 32'hffffffff);
    check_csr('h12, 0, 32'hffffffff);
    check_csr('h13, 0, 32'hffffffff);
    check_csr('h18, 32'h000a0000, 32'hffffffff);

    entry(32'h15000006, 32'h02400000, 32'h00010043, 32'h00030043);
    search(32'h027fe000, 'h3ff); // Last double-page VPPN of the large page.
    check_csr('h10, 32'h15000006, 32'hffffffff);
    search(32'h02800000, 'h3ff);
    check_csr('h10, 32'h95000000, 32'hff000000);
    li(15, 32'h027fe000);
    emit(32'h06498006 | (15 << 10)); // Global entry ignores ASID.
    search(32'h02400000, 0);
    check_csr('h10, 32'h80000000, 32'h80000000);

    write_csr('h10, 32'h8c000000); write_csr('h11, 32'h87654000);
    emit(32'h06483400); // NE=1 must create a disabled entry.
    search(32'h87654000, 0);
    check_csr('h10, 32'h80000000, 32'h80000000);
    write_csr('h10, 32'h0c000000); emit(32'h06483400);
    search(32'h87654000, 0);
    check_csr('h10, 0, 32'h80000000);

    // Each reserved INVTLB opcode must raise INE without changing the TLB.
    // The handler skips the following INVTLB(0), testing exception squash.
    write_csr('hc, 32'h1c001000);
    for (i = 7; i < 32; i = i + 1) begin
        emit(32'h06498000 | i);
        emit(32'h06498000);
        check_csr('h5, 32'h000d0000, 32'h003f0000);
        search(32'h87654000, 0);
        check_csr('h10, 0, 32'h80000000);
    end
    emit(32'h0280041f); // addi.w r31, zero, 1: completion marker.
    emit(32'h50000000);
    if (p >= 1024) $fatal(1, "Test program overlaps exception handler");
    p = 1024;
    emit(32'h04001815); // csrrd r21, ERA
    emit(32'h028022b5); // addi.w r21, r21, 8
    emit(32'h04001835); // csrwr r21, ERA
    emit(32'h06483800);
    repeat (6) @(negedge clk);
    resetn = 1;
end

// Independent address/response delays exercise refetch with outstanding IF.
integer cycle = 0, delay = 0;
reg fetch_busy = 0;
reg [31:0] pending_pc;
reg held_req = 0;
reg [31:0] held_addr;
assign inst_addr_ok = inst_req && !fetch_busy && cycle % 5 != 0;
always @(posedge clk) begin
    cycle <= cycle + 1;
    inst_data_ok <= 0;
    if (inst_req && inst_addr_ok) begin
        pending_pc <= inst_addr;
        fetch_busy <= 1;
        delay <= cycle % 4;
    end
    if (fetch_busy) begin
        if (delay == 0) begin
            inst_rdata <= rom[pending_pc[13:2]];
            inst_data_ok <= 1;
            fetch_busy <= 0;
        end else delay <= delay - 1;
    end
    if (resetn && held_req && (!inst_req || inst_addr !== held_addr))
        $fatal(1, "Fetch request changed before addr_ok");
    held_req <= inst_req && !inst_addr_ok;
    held_addr <= inst_addr;
    if (resetn && dut.wb_ex) exceptions <= exceptions + 1;
    if (resetn && data_req) $fatal(1, "Unexpected data access");
    if (cycle > 30000) $fatal(1, "Directed CPU test timed out at PC %h", wb_pc);
end

always @(negedge clk) begin
    if (resetn && |wb_we) begin
        if (wb_rd == 20) begin
            if (check_mask[wb_pc[13:2]] == 0 ||
                (wb_data & check_mask[wb_pc[13:2]]) !== expected[wb_pc[13:2]])
                $fatal(1, "CSR check at %h: got %h expected %h mask %h",
                       wb_pc, wb_data, expected[wb_pc[13:2]], check_mask[wb_pc[13:2]]);
            checks = checks + 1;
        end
        if (wb_rd == 31 && wb_data == 1) begin
            if (checks != expected_checks || exceptions != 25)
                $fatal(1, "Missing checks/exceptions: %0d/%0d, %0d/25",
                       checks, expected_checks, exceptions);
            $display("PASS: %0d CSR checks, 25 reserved INVTLB opcodes, delayed fetch/refetch", checks);
            $finish;
        end
    end
end
endmodule
