`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2025/11/06 10:42:39
// Design Name: 
// Module Name: sram_ddr_orchestrator
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 
//////////////////////////////////////////////////////////////////////////////////


//======================================================================
// Module: sram_ddr_orchestrator
// Purpose:
//   由外部控制信号驱动以下操作：
//     1) SRAM 指定区间写（三种模式）
//     2) SRAM 指定区间读 -> 自动分配 DDR 地址并写入 DDR
//     3) DDR -> PC （从已登记的DDR区间或外部地址长度读出）
//   并按不同“池”(pool)为不同模式合理划分 DDR 地址空间。
// Interfaces:
//   - 驱动 mem_burst 的写侧/读侧
//   - 直接占有 SRAM 物理口（与 sram_writer/sram_reader 共用）
//   - DDR->PC 的下游（ddr_tx_ft/ft232h）保持你原工程：本模块只拉起 mem_burst 的读侧
//======================================================================
module sram_ddr_orchestrator #(
    // ----- SRAM 参数 -----
    parameter integer SRAM_AW        = 17,   // 128K x 8
    parameter integer SRAM_DW        = 8,    // 8-bit

    // ----- DDR/MIG 参数 -----
    parameter integer DDR_ADDR_BITS  = 24,   // mem_burst的地址位宽(beat地址)
    parameter integer MEM_DATA_BITS  = 64,  // 必须与 mem_burst.MEM_DATA_BITS 一致
    parameter integer RD_BUF_DEPTH   = 16,   // mem_burst 读侧缓冲深度（透传给它即可）

    // ----- 地址池(分区)配置：按不同用途划分DDR空间（单位：beat）-----
    parameter [DDR_ADDR_BITS-1:0] POOL0_BASE = 24'h000000, // 例如：常规采集
    parameter [DDR_ADDR_BITS-1:0] POOL0_LIM  = 24'h03FFFF, //   [BASE, LIM] 包含上界
    parameter [DDR_ADDR_BITS-1:0] POOL1_BASE = 24'h040000, // 例如：对比/黄金样本
    parameter [DDR_ADDR_BITS-1:0] POOL1_LIM  = 24'h07FFFF,

    // ----- 记录表 -----
    parameter integer REGION_MAX     = 16    // 最多登记16段
)(
    // ===== 时钟/复位（与 mem_burst 同域）=====
    input                       clk,
    input                       rst,            // 高有效，同域

    // ===== 外部控制命令（由“另外模块”驱动）=====
    input                       cmd_valid,      // 有新命令
    input       [2:0]           cmd_op,         // 000: SRAM_WRITE
                                                // 001: SRAM_READ_TO_DDR(自动分配)
                                                // 010: DDR_TO_PC (按 region_id)
                                                // 011: DDR_TO_PC (按外部addr/len)
    input       [1:0]           cmd_pool_sel,   // 选择分配池：00->POOL0, 01->POOL1...
    // SRAM范围 & 写模式
    input       [SRAM_AW-1:0]   cmd_sram_base,  // 字节地址
    input       [SRAM_AW-1:0]   cmd_sram_len,   // 字节数
    input       [1:0]           cmd_wr_mode,    // 00递增 01全0 10全1（仅SRAM_WRITE用）
    // DDR直读参数（可选，用于 op=011）
    input       [DDR_ADDR_BITS-1:0] cmd_ddr_base_beat,
    input       [15:0]          cmd_ddr_beats,  // read拍数

    // ===== 结果/状态返回 =====
    output reg                  busy,
    output reg                  done,
    output reg                  err,

    // 分配结果（仅对 SRAM_READ_TO_DDR）
    output reg  [3:0]           alloc_region_id,        // 记录表索引
    output reg  [DDR_ADDR_BITS-1:0] alloc_ddr_base_beat,
    output reg  [15:0]          alloc_beats,

    // ====== mem_burst 写侧（SRAM读->DDR写）======
    output reg                  wr_burst_req,
    output reg  [9:0]           wr_burst_len,
    output reg  [DDR_ADDR_BITS-1:0] wr_burst_addr,
    input                       wr_burst_data_req,
    output      [MEM_DATA_BITS-1:0] wr_burst_data,
    input                       wr_burst_finish,

    // ====== mem_burst 读侧（DDR->PC）======
    output reg                  rd_burst_req,
    output reg  [9:0]           rd_burst_len,
    output reg  [DDR_ADDR_BITS-1:0] rd_burst_addr,
    input                       rd_burst_finish,

    // ====== SRAM 物理口 ======
    output      [SRAM_AW-1:0]   sram_a,
    inout       [SRAM_DW-1:0]   sram_dq,
    output                      sram_ce1_n,
    output                      sram_ce2,
    output                      sram_oe_n,
    output                      sram_we_n
);
    // -------------------------
    // 常量与工具
    // -------------------------
    localparam integer BYTES_PER_BEAT = MEM_DATA_BITS/8;

    // ceil(len / BYTES_PER_BEAT) 作为写/读拍数
    function [15:0] ceil_div_bytes_to_beats;
        input [SRAM_AW:0] bytes;
        begin
            ceil_div_bytes_to_beats = (bytes + BYTES_PER_BEAT - 1) / BYTES_PER_BEAT;
        end
    endfunction

    // -------------------------
    // DDR 地址池与分配指针
    // -------------------------
    reg [DDR_ADDR_BITS-1:0] pool_ptr [0:3];  // 最多4个池
    wire [DDR_ADDR_BITS-1:0] pool_base [0:3];
    wire [DDR_ADDR_BITS-1:0] pool_lim  [0:3];

    assign pool_base[0] = POOL0_BASE;  assign pool_lim[0] = POOL0_LIM;
    assign pool_base[1] = POOL1_BASE;  assign pool_lim[1] = POOL1_LIM;
    assign pool_base[2] = {DDR_ADDR_BITS{1'b0}}; assign pool_lim[2] = {DDR_ADDR_BITS{1'b0}}; // 未用
    assign pool_base[3] = {DDR_ADDR_BITS{1'b0}}; assign pool_lim[3] = {DDR_ADDR_BITS{1'b0}}; // 未用

    // 区段登记表（region table）
    reg [DDR_ADDR_BITS-1:0] region_base [0:REGION_MAX-1];
    reg [15:0]              region_beats[0:REGION_MAX-1];
    reg [1:0]               region_pool [0:REGION_MAX-1];
    reg [3:0]               region_wr_ptr; // 下次写入表项索引，环形

    // -------------------------
    // 子模块：SRAM writer / reader（单时钟域）
    // -------------------------
    // 仲裁：同一时刻只启用其中一个
    reg  use_writer;


        // -------------------------
    // SRAM 总线多路复用
    // -------------------------
    wire [SRAM_AW-1:0] w_sram_a, r_sram_a;
    wire               w_ce1_n, w_ce2, w_oe_n, w_we_n;
    wire               r_ce1_n, r_ce2, r_oe_n, r_we_n;


    // 写器
    reg            w_start;
    wire           w_busy, w_done;
    sram_writer #(
        .ADDR_WIDTH       (SRAM_AW),
        .DATA_WIDTH       (SRAM_DW),
        .WAIT_ADDR_SETUP  (2),
        .WAIT_WE_PULSE    (3),
        .WAIT_GAP         (1)
    ) u_writer (
        .clk              (clk),
        .rst_n            (~rst),
        .start            (w_start),
        .base_addr        (cmd_sram_base),
        .length           (cmd_sram_len),
        .mode             (cmd_wr_mode),
        .busy             (w_busy),
        .done             (w_done),
        .sram_a           (w_sram_a),
        .sram_dq          (sram_dq),
        .sram_ce1_n       (w_ce1_n),
        .sram_ce2         (w_ce2),
        .sram_oe_n        (w_oe_n),
        .sram_we_n        (w_we_n)
    );

    // 读器（输出字节流）
    reg            r_start;
    wire           r_busy, r_done;
    wire [7:0]     r_data;
    wire           r_valid, r_ready, r_last;

    sram_reader #(
        .ADDR_WIDTH       (SRAM_AW),
        .DATA_WIDTH       (SRAM_DW),
        .WAIT_ADDR_SETUP  (2),
        .WAIT_READ_LAT    (3)
    ) u_reader (
        .clk              (clk),
        .rst_n            (~rst),
        .start            (r_start),
        .base_addr        (cmd_sram_base),
        .length           (cmd_sram_len),
        .busy             (r_busy),
        .done             (r_done),
        .mb_data          (r_data),
        .mb_valid         (r_valid),
        .mb_ready         (r_ready),
        .mb_last          (r_last),
        .sram_a           (r_sram_a),
        .sram_dq          (sram_dq),
        .sram_ce1_n       (r_ce1_n),
        .sram_ce2         (r_ce2),
        .sram_oe_n        (r_oe_n),
        .sram_we_n        (r_we_n)
    );



    // 将子模块端口临时暴露：在实例化里用 .sram_a(/* mux 下发 */) 不便，这里另行连线
    // 需要你把上面的实例化做微小修改：在 sram_writer/sram_reader 中把这些端口设为 wire 输出。
    // 下面先假设它们就是这些信号名（若与你现有版本不同，按你的端口名改一下）。
    assign sram_a    = use_writer ? w_sram_a : r_sram_a;
    assign sram_ce1_n= use_writer ? w_ce1_n  : r_ce1_n;
    assign sram_ce2  = use_writer ? w_ce2    : r_ce2;
    assign sram_oe_n = use_writer ? w_oe_n   : r_oe_n;
    assign sram_we_n = use_writer ? w_we_n   : r_we_n;
    // sram_dq 为 inout，总线方向由子模块内部三态控制

    // -------------------------
    // 字节->beat 打包器（写 mem_burst）
    // -------------------------
    reg [MEM_DATA_BITS-1:0] pack_shift;
    reg [$clog2(BYTES_PER_BEAT):0] pack_cnt;
    reg last_beat_flag;
    assign r_ready = (pack_cnt < BYTES_PER_BEAT);

    wire pack_ready_for_issue = (pack_cnt == BYTES_PER_BEAT) || last_beat_flag;
    reg  issue_now;

    assign wr_burst_data = pack_shift;

    always @(posedge clk or posedge rst) begin
        if (rst) begin
            pack_shift      <= {MEM_DATA_BITS{1'b0}};
            pack_cnt        <= 0;
            last_beat_flag  <= 1'b0;
            issue_now       <= 1'b0;
        end else begin
            issue_now <= 1'b0;
            // A) 接受SRAM字节
            if (r_valid && r_ready) begin
                pack_shift[8*pack_cnt +: 8] <= r_data; // 小端填充
                pack_cnt <= pack_cnt + 1'b1;
                if (r_last) last_beat_flag <= 1'b1;
            end
            // B) 发往 mem_burst
            if (wr_burst_data_req && pack_ready_for_issue) begin
                issue_now <= 1'b1;
                pack_shift     <= {MEM_DATA_BITS{1'b0}};
                pack_cnt       <= 0;
                last_beat_flag <= 1'b0;
            end
        end
    end

    // -------------------------
    // 命令译码与主状态机
    // -------------------------
    localparam OP_SRAM_WRITE       = 3'b000;
    localparam OP_SRAM_RD_TO_DDR   = 3'b001;
    localparam OP_DDR_TO_PC_ID     = 3'b010;
    localparam OP_DDR_TO_PC_ADDR   = 3'b011;

    localparam S_IDLE   = 0,
               S_W_SRAM = 1,
               S_RD_PRE = 2,
               S_RD_RUN = 3,
               S_WR_REQ = 4,
               S_WR_RUN = 5,
               S_RD_PC  = 6,
               S_DONE   = 7,
               S_ERR    = 8;

    reg [3:0] st;

    // 分配输出寄存
    reg [DDR_ADDR_BITS-1:0] alloc_base_next;
    reg [15:0]              alloc_beats_next;
    reg [1:0]               alloc_pool_next;
    reg [3:0]               alloc_region_next;

    // DDR直读源（按 region 或按外部给定）
    reg [DDR_ADDR_BITS-1:0] rd_src_base;
    reg [15:0]              rd_src_beats;

    // 池选择与指针
    wire [1:0] pool_sel = cmd_pool_sel[1:0];

    integer i;
    always @(posedge clk or posedge rst) begin
        if (rst) begin
            st      <= S_IDLE;
            busy    <= 1'b0;
            done    <= 1'b0;
            err     <= 1'b0;

            w_start <= 1'b0;
            r_start <= 1'b0;
            use_writer <= 1'b0;

            wr_burst_req  <= 1'b0;
            wr_burst_len  <= 10'd0;
            wr_burst_addr <= {DDR_ADDR_BITS{1'b0}};

            rd_burst_req  <= 1'b0;
            rd_burst_len  <= 10'd0;
            rd_burst_addr <= {DDR_ADDR_BITS{1'b0}};

            alloc_region_id     <= 4'd0;
            alloc_ddr_base_beat <= {DDR_ADDR_BITS{1'b0}};
            alloc_beats         <= 16'd0;

            // 初始化池指针为各自BASE
            pool_ptr[0] <= POOL0_BASE;
            pool_ptr[1] <= POOL1_BASE;
            pool_ptr[2] <= {DDR_ADDR_BITS{1'b0}};
            pool_ptr[3] <= {DDR_ADDR_BITS{1'b0}};

            region_wr_ptr <= 4'd0;
            for (i=0;i<REGION_MAX;i=i+1) begin
                region_base[i] <= {DDR_ADDR_BITS{1'b0}};
                region_beats[i]<= 16'd0;
                region_pool[i] <= 2'd0;
            end
        end else begin
            // 默认值
            w_start      <= 1'b0;
            r_start      <= 1'b0;
            wr_burst_req <= 1'b0;
            rd_burst_req <= 1'b0;
            done         <= 1'b0;

            case (st)
            // 等待命令
            S_IDLE: begin
                busy <= 1'b0; err <= 1'b0;
                if (cmd_valid) begin
                    busy <= 1'b1;
                    case (cmd_op)
                        OP_SRAM_WRITE: begin
                            // 仅写SRAM
                            use_writer <= 1'b1;
                            w_start    <= 1'b1;
                            st         <= S_W_SRAM;
                        end
                        OP_SRAM_RD_TO_DDR: begin
                            // 先检查池可用，预计算分配
                            alloc_beats_next = ceil_div_bytes_to_beats({1'b0,cmd_sram_len});
                            // 对齐：本设计已按beat单位；若需更大对齐可在此额外round up
                            alloc_base_next  = pool_ptr[pool_sel];
                            // 越界检查
                            if (alloc_base_next + alloc_beats_next - 1 > pool_lim[pool_sel]) begin
                                err <= 1'b1; st <= S_ERR;
                            end else begin
                                // 启动SRAM读
                                use_writer <= 1'b0;
                                r_start    <= 1'b1;
                                // 记下将要分配的DDR区域
                                alloc_pool_next   = pool_sel;
                                alloc_region_next = region_wr_ptr;
                                st <= S_RD_PRE;
                            end
                        end
                        OP_DDR_TO_PC_ID: begin
                            // 从 region 表按 ID 读出
                            rd_src_base  <= region_base[cmd_sram_base[3:0]]; // 复用cmd_sram_base[3:0]作region_id
                            rd_src_beats <= region_beats[cmd_sram_base[3:0]];
                            // 没有登记则报错
                            if (region_beats[cmd_sram_base[3:0]] == 0) begin
                                err <= 1'b1; st <= S_ERR;
                            end else begin
                                st <= S_RD_PC;
                            end
                        end
                        OP_DDR_TO_PC_ADDR: begin
                            // 直接用外部给的 DDR 地址/拍数
                            rd_src_base  <= cmd_ddr_base_beat;
                            rd_src_beats <= cmd_ddr_beats;
                            st <= S_RD_PC;
                        end
                        default: begin
                            err <= 1'b1; st <= S_ERR;
                        end
                    endcase
                end
            end

            // 等待SRAM写结束
            S_W_SRAM: begin
                if (w_done) begin
                    st   <= S_DONE;
                end
            end

            // 读前准备（计算长度，配置写突发参数）
            S_RD_PRE: begin
                // 配置 mem_burst 写侧参数（beat单位）
                wr_burst_len  <= alloc_beats_next[9:0];
                wr_burst_addr <= alloc_base_next;
                // 启动 mem_burst 写请求（拉一拍）
                wr_burst_req  <= 1'b1;

                // 记录本次分配（先记寄存器，wr完成后再提交到表/推进指针）
                alloc_ddr_base_beat <= alloc_base_next;
                alloc_beats         <= alloc_beats_next;
                alloc_region_id     <= alloc_region_next;

                st <= S_RD_RUN;
            end

            // SRAM读进行中，打包器在后台把字节喂给 mem_burst 写通道
            S_RD_RUN: begin
                // 等待 mem_burst 把写突发跑完 + sram_reader 完成
                if (wr_burst_finish && r_done) begin
                    st <= S_WR_REQ;
                end
            end

            // 写完成，登记 region 表、推进池指针
            S_WR_REQ: begin
                // 提交到表
                region_base[region_wr_ptr]  <= alloc_ddr_base_beat;
                region_beats[region_wr_ptr] <= alloc_beats;
                region_pool[region_wr_ptr]  <= alloc_pool_next;
                region_wr_ptr <= region_wr_ptr + 1'b1;

                // 推进池指针
                pool_ptr[alloc_pool_next] <= alloc_ddr_base_beat + alloc_beats;

                st <= S_DONE;
            end

            // DDR -> PC
            S_RD_PC: begin
                rd_burst_addr <= rd_src_base;
                rd_burst_len  <= rd_src_beats[9:0];
                rd_burst_req  <= 1'b1;  // 拉一拍
                if (rd_burst_finish) begin
                    st <= S_DONE;
                end
            end

            S_DONE: begin
                busy <= 1'b0; done <= 1'b1;
                st   <= S_IDLE;
            end



            S_ERR: begin
                busy <= 1'b0; done <= 1'b1;
                st   <= S_IDLE;
            end

            default: st <= S_IDLE;
            endcase
        end
    end

endmodule
