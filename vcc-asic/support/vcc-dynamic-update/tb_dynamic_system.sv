`timescale 1ns/1ps

module tb_dynamic_system;
    import ple_pkg::*;
    import ple_cse_pkg::*;

    logic clk = 0;
    always #5 clk = !clk;
    logic rst_n = 0;
    logic start = 0, wbuf = 0, pt_valid = 0, pt_ready, done_pulse, rebuild, repacked;
    logic [31:0] npoints, changed, union_count, build_cycles;
    logic [95:0] pt_data;
    logic [3:0] build_status;
    logic [15:0] kept;
    logic [12:0] ncells;
    logic blocker_dir_written;
    logic env_wr_en, env_wr_buf;
    logic [1:0] env_wr_region;
    logic [15:0] env_wr_addr;
    logic [127:0] env_wr_data;
    logic [11:0] awaddr, araddr;
    logic awvalid = 0, awready, wvalid = 0, wready, bvalid, bready = 0;
    logic arvalid = 0, arready, rvalid, rready = 0;
    logic [31:0] wdata, rdata;
    conf_t ready_pose, from_pose, to_pose;
    logic fk_start = 0, fk_done;
    logic [69:0][2:0][17:0] centers;
    logic [47:0] obstacle;

    vcc_dynamic_build #(.N_PT(10240), .N_CELL(1024)) u_build (
        .clk, .rst(!rst_n), .start, .new_sequence(1'b0), .npoints, .wbuf,
        .w_valid(1'b0), .w_ready(), .w_data(32'd0), .pt_valid, .pt_ready, .pt_data,
        .pt2_valid(1'b0), .pt2_ready(), .pt2_data(192'd0),
        .busy(), .done_pulse, .status(build_status), .kept, .ncells, .culled(), .probes(), .cycles(build_cycles),
        .cyc_clear(), .cyc_filter(), .cyc_prefix(), .cyc_scatter(), .cyc_tail(),
        .rebuild, .repacked, .map_valid(), .changed, .union_count,
        .env_wr_en, .env_wr_buf, .env_wr_region, .env_wr_addr, .env_wr_data
    );
    ple_cse_top #(.N_CU(4), .N_PT(10240), .N_CELL(1024), .PACK_VCC_CELL(1'b1)) u_pc (
        .clk, .rst_n,
        .s_axil_awaddr(awaddr), .s_axil_awvalid(awvalid), .s_axil_awready(awready),
        .s_axil_wdata(wdata), .s_axil_wstrb(4'hF), .s_axil_wvalid(wvalid), .s_axil_wready(wready),
        .s_axil_bresp(), .s_axil_bvalid(bvalid), .s_axil_bready(bready),
        .s_axil_araddr(araddr), .s_axil_arvalid(arvalid), .s_axil_arready(arready),
        .s_axil_rdata(rdata), .s_axil_rresp(), .s_axil_rvalid(rvalid), .s_axil_rready(rready), .irq(),
        .env_wr_en, .env_wr_buf, .env_wr_region(env_region_e'(env_wr_region)), .env_wr_addr, .env_wr_data
    );
    ple_fku u_obstacle_location (.clk, .rst_n, .start(fk_start), .q(ready_pose), .busy(), .done(fk_done), .c(centers));

    task automatic axw(input logic [11:0] address, input logic [31:0] data);
        @(negedge clk);
        awaddr = address; wdata = data; awvalid = 1; wvalid = 1;
        do @(posedge clk); while (!(awready && wready));
        @(negedge clk);
        awvalid = 0; wvalid = 0; bready = 1;
        do @(posedge clk); while (!bvalid);
        @(negedge clk);
        bready = 0;
    endtask

    task automatic axr(input logic [11:0] address, output logic [31:0] data);
        @(negedge clk);
        araddr = address; arvalid = 1;
        do @(posedge clk); while (!arready);
        @(negedge clk);
        arvalid = 0; rready = 1;
        do @(posedge clk); while (!rvalid);
        data = rdata;
        @(negedge clk);
        rready = 0;
    endtask

    task automatic send(input logic [47:0] q);
        @(negedge clk);
        pt_data = {u_build.q_to_float(q[47:32]), u_build.q_to_float(q[31:16]), u_build.q_to_float(q[15:0])};
        pt_valid = 1;
        do @(posedge clk); while (!pt_ready);
        @(negedge clk);
        pt_valid = 0;
    endtask

    task automatic frame(input bit blocker, moved_wall, want_rebuild);
        @(negedge clk);
        wbuf = !wbuf;
        blocker_dir_written = 0;
        npoints = 12 + int'(blocker);
        start = 1;
        @(negedge clk);
        start = 0;
        for (int i = 0; i < 12; i++)
            send({16'(38*512 + 256), 16'((27+i)*512 + 256), 16'((moved_wall ? 69 : 6)*512 + 256)});
        if (blocker) send(obstacle);
        wait (done_pulse);
        @(negedge clk);
        if (build_status != 0 || rebuild != want_rebuild || (blocker && !blocker_dir_written))
            $fatal(1, "Unexpected frame branch: status=%0d change=%0d/%0d", build_status, changed, union_count);
        $display("SYSTEM rebuild=%0b change=%0d/%0d kept=%0d cells=%0d blocker_dir=%0b build_cycles=%0d",
                 rebuild, changed, union_count, kept, ncells, blocker_dir_written, build_cycles);
    endtask

    always @(posedge clk)
        if (env_wr_en && env_region_e'(env_wr_region) == ENV_DIR && env_wr_data[15] &&
            env_wr_addr == 16'(int'(obstacle[47:43])*400 + int'(obstacle[31:27])*20 + int'(obstacle[15:11])))
            blocker_dir_written = 1;

    task automatic run_ple(input int iters, expected_status, expected_iters);
        logic [31:0] readback;
        for (int i = 0; i < 6; i += 2) begin
            axw(12'h040 + 12'(i*2), {from_pose[i+1], from_pose[i]});
            axw(12'h050 + 12'(i*2), {to_pose[i+1], to_pose[i]});
        end
        axw(12'h04C, {16'd0, from_pose[6]});
        axw(12'h05C, {16'd0, to_pose[6]});
        axw(12'h010, {28'd0, 3'b110, wbuf});
        axw(12'h028, 32'(iters));
        axw(12'h000, 32'h5);
        do axr(12'h004, readback); while (!readback[1]);
        if (readback[7:4] != 4'(expected_status)) $fatal(1, "PLE result: %h", readback);
        axr(12'h080, readback);
        if (readback != 32'(expected_iters)) $fatal(1, "PLE iterations: %0d", readback);
        axr(12'h0C0, readback);
        $display("SYSTEM max_iters=%0d status=%0d iterations=%0d cycles=%0d", iters, expected_status,
                 expected_iters, readback);
    endtask

    initial begin
        ready_pose = {16'sd3215, 16'sd6435, 16'sd0, -16'sd9651, 16'sd0, -16'sd3216, 16'sd0};
        from_pose = ready_pose; from_pose[0] = -16'sd3686;
        to_pose = ready_pose; to_pose[0] = 16'sd3686;
        repeat (4) @(negedge clk);
        rst_n = 1;
        fk_start = 1;
        @(negedge clk);
        fk_start = 0;
        wait (fk_done);
        obstacle = {centers[69][2][15:0], centers[69][1][15:0], centers[69][0][15:0]};

        frame(0, 0, 1);
        run_ple(50, 0, 0); // initial plan is a clear direct edge
        frame(0, 0, 0);
        run_ple(0, 0, 0); // small update leaves the old edge clear
        frame(1, 0, 0);
        run_ple(0, 1, 0); // small update blocks the old edge; no RRT iterations in recheck
        frame(0, 0, 0);
        if (!repacked || !blocker_dir_written || kept != 13)
            $fatal(1, "Retained obstacle missing from repacked environment");
        run_ple(0, 1, 0); // the first missed observation still leaves the path blocked
        frame(0, 1, 1);
        run_ple(50, 0, 0); // large update directly enters normal planning
        $display("PASS dynamic build with 4-CU CSE and the existing PLE");
        $finish;
    end

    initial begin
        #60_000_000;
        $fatal(1, "Simulation timeout");
    end
endmodule
