`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2025/11/05 21:25:47
// Design Name: 
// Module Name: sram_reader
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
// sram_reader : 仅读取 SRAM 指定区间，并以流接口输出
// 接口对接 mem_burst： data/valid/ready/last
//  - mb_data  : 读出的字节
//  - mb_valid : 有效数据指示
//  - mb_ready : 下游就绪(来自 mem_burst)
//  - mb_last  : 最后一个字节标志
//=============================================================
module sram_reader #(
    parameter ADDR_WIDTH = 17,
    parameter DATA_WIDTH = 8,
    parameter integer WAIT_ADDR_SETUP = 2, // 地址建立
    parameter integer WAIT_READ_LAT   = 3  // 读数据延迟 (≈tAA/tOE)
)(
    input                       clk,
    input                       rst_n,

    // 控制
    input                       start,         // 拉高一次开始
    input      [ADDR_WIDTH-1:0] base_addr,     // 起始地址
    input      [ADDR_WIDTH-1:0] length,        // 字节数
    output reg                  busy,
    output reg                  done,

    // 流接口（接 mem_burst）
    output reg [DATA_WIDTH-1:0] mb_data,
    output reg                  mb_valid,
    input                       mb_ready,
    output reg                  mb_last,

    // SRAM 接口
    output reg [ADDR_WIDTH-1:0] sram_a,        // 地址
    inout      [DATA_WIDTH-1:0] sram_dq,       // 数据总线
    output reg                  sram_ce1_n,    // 低有效
    output reg                  sram_ce2,      // 高有效
    output reg                  sram_oe_n,     // 低有效
    output reg                  sram_we_n      // 低有效
);

    // 读：始终不驱动DQ
    wire [DATA_WIDTH-1:0] dq_in;
    assign sram_dq = {DATA_WIDTH{1'bz}};
    assign dq_in   = sram_dq;

    // 内部
    reg [ADDR_WIDTH-1:0] addr_cur, last_addr;
    reg [15:0]           wait_ctr;
    reg                  sample_ready;   // 延时后数据已可采样
    reg [DATA_WIDTH-1:0] data_hold;      // 保持到下游 ready

    // 状态
    localparam S_IDLE   = 0,
               S_SETUP  = 1,
               S_WAIT   = 2,
               S_OUT    = 3,
               S_NEXT   = 4,
               S_DONE   = 5;

    reg [2:0] state;

    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            state      <= S_IDLE;
            busy       <= 1'b0;  done <= 1'b0;

            sram_ce1_n <= 1'b1;  sram_ce2  <= 1'b0;
            sram_oe_n  <= 1'b1;  sram_we_n <= 1'b1;

            sram_a     <= {ADDR_WIDTH{1'b0}};
            addr_cur   <= {ADDR_WIDTH{1'b0}};
            last_addr  <= {ADDR_WIDTH{1'b0}};
            wait_ctr   <= 16'd0;

            mb_data    <= {DATA_WIDTH{1'b0}};
            mb_valid   <= 1'b0;
            mb_last    <= 1'b0;
            data_hold  <= {DATA_WIDTH{1'b0}};
            sample_ready<= 1'b0;
        end else begin
            case(state)
            // 等待开始
            S_IDLE: begin
                done <= 1'b0; mb_valid <= 1'b0; mb_last <= 1'b0;
                if(start) begin
                    busy      <= 1'b1;
                    addr_cur  <= base_addr;
                    last_addr <= base_addr + length - 1;
                    wait_ctr  <= 0;
                    state     <= S_SETUP;
                end
            end

            // 放地址、使能读
            S_SETUP: begin
                sram_ce1_n <= 1'b0; sram_ce2 <= 1'b1;
                sram_we_n  <= 1'b1; // 禁写
                sram_oe_n  <= 1'b1; // 先不使能输出
                sram_a     <= addr_cur;

                if(wait_ctr < WAIT_ADDR_SETUP-1) wait_ctr <= wait_ctr + 1;
                else begin
                    wait_ctr <= 0;
                    sram_oe_n <= 1'b0; // 允许输出
                    state     <= S_WAIT;
                end
            end

            // 等待数据有效
            S_WAIT: begin
                if(wait_ctr < WAIT_READ_LAT-1) wait_ctr <= wait_ctr + 1;
                else begin
                    wait_ctr     <= 0;
                    data_hold    <= dq_in;   // 抓取一次
                    sample_ready <= 1'b1;
                    state        <= S_OUT;
                end
            end

            // 输出到下游：握手机制（valid/ready）
            S_OUT: begin
                mb_valid <= 1'b1;
                mb_data  <= data_hold;
                mb_last  <= (addr_cur == last_addr);

                // 注意：保持 sram_oe_n=0，避免数据线抖动；
                // 若追求更稳妥，可在 OUT 期间暂时拉高 OE，再次进入 SETUP。

                if(mb_valid && mb_ready) begin
                    mb_valid <= 1'b0; // 准备下一拍
                    state    <= S_NEXT;
                end
            end

            // 下一地址或结束
            S_NEXT: begin
                sample_ready <= 1'b0;
                if(addr_cur == last_addr) begin
                    sram_oe_n  <= 1'b1;
                    sram_ce1_n <= 1'b1; sram_ce2 <= 1'b0;
                    busy       <= 1'b0; done <= 1'b1;
                    state      <= S_DONE;
                end else begin
                    addr_cur   <= addr_cur + 1;
                    // 为了简化，逐地址重复“SETUP→WAIT→OUT”
                    sram_oe_n  <= 1'b1; // 关一次OE再走下一个地址（更保险）
                    state      <= S_SETUP;
                end
            end

            S_DONE: begin
                if(!start) state <= S_IDLE;
            end

            default: state <= S_IDLE;
            endcase
        end
    end
endmodule
