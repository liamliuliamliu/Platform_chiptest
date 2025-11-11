`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2025/11/05 22:16:37
// Design Name: 
// Module Name: sram2ddr_ctrl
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


//=============================================================
// 模块: sram2ddr_ctrl
// 功能: 串行完成 “写SRAM(可选模式) -> 读SRAM -> 打包 -> 通过 mem_burst 写入DDR”
// 约定: mem_burst 为你现有的 MIG 上层突发控制模块，本模块只驱动其写侧接口。
//=============================================================
module sram2ddr_ctrl #(
    parameter ADDR_WIDTH     = 17,   // SRAM: 128Kx8 -> 17位地址
    parameter DATA_WIDTH     = 8,    // SRAM 数据宽度=8
    parameter MEM_DATA_BITS  = 64,   // DDR写侧每拍位宽
    // SRAM时序余量
    parameter integer W_WAIT_ADDR = 2,
    parameter integer W_WAIT_PWE  = 3,
    parameter integer W_WAIT_GAP  = 1,
    parameter integer R_WAIT_ADDR = 2,
    parameter integer R_WAIT_LAT  = 3
)(
    input                       clk,        // 同步到SRAM的时钟(<=25MHz更省心)
    input                       rst_n,

    // --------- 控制命令 ----------
    input                       start,          // 拉高一次触发整个流程
    input       [ADDR_WIDTH-1:0] sram_base,     // SRAM 起始地址(字节)
    input       [ADDR_WIDTH-1:0] sram_len,      // SRAM 字节数
    input       [1:0]            wr_mode,       // 00递增/01全0/10全1

    input       [23:0]           ddr_addr,      // DDR 写突发基地址(beat地址，按你的mem_burst规范)
    output reg                   busy,
    output reg                   done,

    // --------- mem_burst 写侧（只用写） ----------
    output reg                   wr_burst_req,
    output reg  [9:0]            wr_burst_len,      // 以“拍”为单位
    output reg  [23:0]           wr_burst_addr,     // 按你的 mem_burst：beat 地址
    input                        wr_burst_data_req, // mem_burst 要数据(ready)
    output      [MEM_DATA_BITS-1:0] wr_burst_data,  // 打包后的数据
    input                        wr_burst_finish,   // mem_burst 写完成脉冲

    // --------- 外部 SRAM 接口直连（两子模块共用） ----------
    output      [ADDR_WIDTH-1:0] sram_a,
    inout       [DATA_WIDTH-1:0] sram_dq,
    output                       sram_ce1_n,
    output                       sram_ce2,
    output                       sram_oe_n,
    output                       sram_we_n
);

    localparam BYTES_PER_BEAT = MEM_DATA_BITS/8;

    // ------------------------
    // 子模块实例：Writer / Reader
    // ------------------------
    // 子模块start脉冲
    reg start_write, start_read;
    // 写器
    wire w_busy, w_done;
    wire [ADDR_WIDTH-1:0] w_sram_a;
    wire [DATA_WIDTH-1:0] w_sram_dq;  // inout在模块内已三态，这里只接线
    wire w_ce1_n, w_ce2, w_oe_n, w_we_n;

    sram_writer #(
        .ADDR_WIDTH(ADDR_WIDTH), .DATA_WIDTH(DATA_WIDTH),
        .WAIT_ADDR_SETUP(W_WAIT_ADDR), .WAIT_WE_PULSE(W_WAIT_PWE), .WAIT_GAP(W_WAIT_GAP)
    ) u_writer (
        .clk(clk), .rst_n(rst_n),
        .start(start_write),
        .base_addr(sram_base),
        .length(sram_len),
        .mode(wr_mode),
        .busy(w_busy),
        .done(w_done),

        .sram_a(w_sram_a),
        .sram_dq(sram_dq),
        .sram_ce1_n(w_ce1_n),
        .sram_ce2(w_ce2),
        .sram_oe_n(w_oe_n),
        .sram_we_n(w_we_n)
    );

    // 读器（输出字节流）
    wire r_busy, r_done;
    wire [ADDR_WIDTH-1:0] r_sram_a;
    wire r_ce1_n, r_ce2, r_oe_n, r_we_n;

    wire [7:0]  rd_stream_data;
    wire        rd_stream_valid;
    wire        rd_stream_ready;
    wire        rd_stream_last;

    sram_reader #(
        .ADDR_WIDTH(ADDR_WIDTH), .DATA_WIDTH(DATA_WIDTH),
        .WAIT_ADDR_SETUP(R_WAIT_ADDR), .WAIT_READ_LAT(R_WAIT_LAT)
    ) u_reader (
        .clk(clk), .rst_n(rst_n),
        .start(start_read),
        .base_addr(sram_base),
        .length(sram_len),
        .busy(r_busy),
        .done(r_done),

        .mb_data(rd_stream_data),
        .mb_valid(rd_stream_valid),
        .mb_ready(rd_stream_ready),
        .mb_last(rd_stream_last),

        .sram_a(r_sram_a),
        .sram_dq(sram_dq),
        .sram_ce1_n(r_ce1_n),
        .sram_ce2(r_ce2),
        .sram_oe_n(r_oe_n),
        .sram_we_n(r_we_n)
    );

    // ------------------------
    // SRAM 总线多路复用（确保同一时刻仅一个模块选中SRAM）
    // ------------------------
    // 策略：控制状态机只启动一个模块；另一个保持片不选（CE1_n=1, CE2=0）且DQ为高阻
    reg use_writer;  // 1=当前使用writer的引脚，0=使用reader
    assign sram_a     = use_writer ? w_sram_a  : r_sram_a;
    assign sram_ce1_n = use_writer ? w_ce1_n   : r_ce1_n;
    assign sram_ce2   = use_writer ? w_ce2     : r_ce2;
    assign sram_oe_n  = use_writer ? w_oe_n    : r_oe_n;
    assign sram_we_n  = use_writer ? w_we_n    : r_we_n;
    // sram_dq 为 inout，由子模块各自内部三态控制；未活动模块DQ应高阻。

    // ------------------------
    // 控制时序 FSM
    // ------------------------
    localparam S_IDLE   = 0,
               S_WRITE  = 1,
               S_RD_PREP= 2,
               S_RD_RUN = 3,
               S_DDR_REQ= 4,
               S_DDR_RUN= 5,
               S_DONE   = 6;

    reg [2:0] state;

    

    // 计算 wr_burst_len（以beat计）= ceil(sram_len / BYTES_PER_BEAT）
    // 做法： (len + BYTES_PER_BEAT - 1) / BYTES_PER_BEAT
    wire [ADDR_WIDTH:0] len_ext = {1'b0, sram_len};
    wire [15:0] beat_len_calc = (len_ext + BYTES_PER_BEAT - 1) / BYTES_PER_BEAT;

    // ------------------------
    // 字节->拍 打包器
    // ------------------------
    reg [MEM_DATA_BITS-1:0] pack_shift;  // 聚合寄存器
    reg [$clog2(BYTES_PER_BEAT):0] pack_cnt; // 已聚合的字节数 0..BYTES_PER_BEAT
    reg last_beat_flag;                  // 标记最后一拍

    // 打包输出逻辑：当 mem_burst 请求(wr_burst_data_req) 且我们手上有“凑满一拍或最后一拍数据”时，推出一拍
    wire pack_ready_for_issue = (pack_cnt == BYTES_PER_BEAT) || last_beat_flag;
    reg  issue_now; // 实际发拍脉冲

    // wr_burst_data 直接由打包寄存器给出
    assign wr_burst_data = pack_shift;

    // 把 reader 的 ready 接到“我们还能接字节”的条件：尚未凑满，或虽然接近满但本拍还能存
    // 简化：只要没有在“已满待发”状态，就继续接收
    assign rd_stream_ready = (pack_cnt < BYTES_PER_BEAT);

    // 聚合规则：低字节在最低位（小端聚合），即先到的字节放 wr_burst_data[7:0]，依次向高位填
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            pack_shift <= {MEM_DATA_BITS{1'b0}};
            pack_cnt   <= 0;
            last_beat_flag <= 1'b0;
            issue_now  <= 1'b0;
        end else begin
            issue_now <= 1'b0;

            // A) 接收来自SRAM读流的字节
            if (rd_stream_valid && rd_stream_ready) begin
                // 将当前字节放入对应字节位段
                pack_shift[8*pack_cnt +: 8] <= rd_stream_data;
                pack_cnt <= pack_cnt + 1'b1;

                // 若遇到最后一个字节 rd_stream_last，说明下一拍应作为最后一拍（可能不满）
                if (rd_stream_last) begin
                    // 补零属于pack_shift里剩余高位自然保持0即可
                    last_beat_flag <= 1'b1;
                end
            end

            // B) 当 mem_burst 请求数据，且我们具备可发一拍（满拍或最后一拍），则发出
            if (wr_burst_data_req && pack_ready_for_issue) begin
                issue_now <= 1'b1;

                // 发送后清空计数，准备下一个拍
                pack_shift <= {MEM_DATA_BITS{1'b0}};
                pack_cnt   <= 0;
                last_beat_flag <= 1'b0;
            end
        end
    end

    // ------------------------
    // 主FSM：流程编排
    // ------------------------
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            state <= S_IDLE;
            busy  <= 1'b0; done <= 1'b0;
            use_writer <= 1'b0;

            start_write <= 1'b0;
            start_read  <= 1'b0;

            wr_burst_req  <= 1'b0;
            wr_burst_len  <= 10'd0;
            wr_burst_addr <= 24'd0;
        end else begin
            // 默认脉冲清零
            start_write <= 1'b0;
            start_read  <= 1'b0;

            case(state)
            S_IDLE: begin
                done <= 1'b0; busy <= 1'b0;
                wr_burst_req <= 1'b0;

                if (start) begin
                    busy       <= 1'b1;
                    use_writer <= 1'b1;       // 先使用写器
                    start_write<= 1'b1;       // 拉起写器
                    state      <= S_WRITE;
                end
            end

            S_WRITE: begin
                // 等待写器完成
                if (w_done) begin
                    use_writer <= 1'b0;       // 切到读器
                    start_read <= 1'b1;
                    state      <= S_RD_PREP;
                end
            end

            S_RD_PREP: begin
                // 等价：启动读器后进入“读运行”
                state <= S_RD_RUN;

                // 同时准备 DDR 突发参数（写侧）
                wr_burst_addr <= ddr_addr;
                wr_burst_len  <= beat_len_calc[9:0]; // 你的mem_burst wr_burst_len是10位
            end

            S_RD_RUN: begin
                // 当第一批字节开始进入打包器后，即可向 mem_burst 发起写突发请求
                // 为简化：只要读器处于busy，就请求写突发；mem_burst内部有背压
                wr_burst_req <= 1'b1;
                state        <= S_DDR_REQ;
            end

            S_DDR_REQ: begin
                // 突发请求发出后，保持 wr_burst_req 一个周期即可（你的mem_burst在IDLE中取一次）
                wr_burst_req <= 1'b0;
                state        <= S_DDR_RUN;
            end

            S_DDR_RUN: begin
                // 等待 mem_burst 写完成 + 读器完成
                // 两者都完成才算流程结束
                if (wr_burst_finish && r_done) begin
                    state <= S_DONE;
                end
            end

            S_DONE: begin
                busy <= 1'b0; done <= 1'b1;
                if(!start) state <= S_IDLE;
            end

            default: state <= S_IDLE;
            endcase
        end
    end

endmodule
