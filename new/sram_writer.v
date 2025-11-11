`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2025/11/05 21:12:01
// Design Name: 
// Module Name: sram_writer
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
// sram_writer : 仅写入到 SRAM 指定区间
// 模式：00=递增数据、01=全0、10=全1（其他保留）
//=============================================================
module sram_writer #(
    parameter ADDR_WIDTH = 17,
    parameter DATA_WIDTH = 8,
    parameter integer WAIT_ADDR_SETUP = 2, // 地址/数据建立的等待周期
    parameter integer WAIT_WE_PULSE   = 3, // WE低脉宽的等待周期
    parameter integer WAIT_GAP        = 1  // 写后恢复
)(
    input                       clk,
    input                       rst_n,

    // 控制
    input                       start,         // 拉高一次开始
    input      [ADDR_WIDTH-1:0] base_addr,     // 起始地址
    input      [ADDR_WIDTH-1:0] length,        // 字节数
    input      [1:0]            mode,          // 00 inc, 01 all0, 10 all1
    output reg                  busy,
    output reg                  done,

    // SRAM 接口
    output reg [ADDR_WIDTH-1:0] sram_a,        // 地址
    inout      [DATA_WIDTH-1:0] sram_dq,       // 数据总线
    output reg                  sram_ce1_n,    // 低有效
    output reg                  sram_ce2,      // 高有效
    output reg                  sram_oe_n,     // 低有效
    output reg                  sram_we_n      // 低有效
);

    // 三态控制：写阶段驱动DQ
    reg                  dq_oe;
    reg  [DATA_WIDTH-1:0] dq_out;
    assign sram_dq = dq_oe ? dq_out : {DATA_WIDTH{1'bz}};

    // 内部
    reg [ADDR_WIDTH-1:0] addr_cur, last_addr;
    reg [15:0]           wait_ctr;
    reg [DATA_WIDTH-1:0] inc_data;  // 递增数据

    // 选择写入数据
    wire [DATA_WIDTH-1:0] data_sel =
        (mode == 2'b00) ? inc_data :
        (mode == 2'b01) ? {DATA_WIDTH{1'b0}} :
        (mode == 2'b10) ? {DATA_WIDTH{1'b1}} :
                          inc_data;

    // 状态
    localparam S_IDLE  = 0,
               S_SETUP = 1,
               S_WE_LO = 2,
               S_WE_HI = 3,
               S_NEXT  = 4,
               S_DONE  = 5;

    reg [2:0] state;

    // 主逻辑
    always @(posedge clk or negedge rst_n) begin
        if(!rst_n) begin
            state      <= S_IDLE;
            busy       <= 1'b0;
            done       <= 1'b0;

            sram_ce1_n <= 1'b1;
            sram_ce2   <= 1'b0;
            sram_oe_n  <= 1'b1;
            sram_we_n  <= 1'b1;

            dq_oe      <= 1'b0;
            dq_out     <= {DATA_WIDTH{1'b0}};
            sram_a     <= {ADDR_WIDTH{1'b0}};

            addr_cur   <= {ADDR_WIDTH{1'b0}};
            last_addr  <= {ADDR_WIDTH{1'b0}};
            wait_ctr   <= 16'd0;
            inc_data   <= {DATA_WIDTH{1'b0}};
        end else begin
            case(state)
            S_IDLE: begin
                done <= 1'b0; busy <= 1'b0;
                sram_ce1_n <= 1'b1; sram_ce2 <= 1'b0;
                sram_oe_n  <= 1'b1; sram_we_n <= 1'b1;
                dq_oe      <= 1'b0;

                if(start) begin
                    busy      <= 1'b1;
                    addr_cur  <= base_addr;
                    last_addr <= base_addr + length - 1;
                    inc_data  <= {DATA_WIDTH{1'b0}};
                    wait_ctr  <= 0;
                    state     <= S_SETUP;
                end
            end

            // 地址/数据建立
            S_SETUP: begin
                sram_ce1_n <= 1'b0; sram_ce2 <= 1'b1;
                sram_oe_n  <= 1'b1; // 禁止输出
                sram_we_n  <= 1'b1; // 未写
                dq_oe      <= 1'b1; // 驱动数据

                sram_a     <= addr_cur;
                dq_out     <= data_sel;

                if(wait_ctr < WAIT_ADDR_SETUP-1) wait_ctr <= wait_ctr + 1;
                else begin
                    wait_ctr <= 0;
                    state    <= S_WE_LO;
                end
            end

            // 产生 WE 低脉宽
            S_WE_LO: begin
                sram_we_n <= 1'b0;
                if(wait_ctr < WAIT_WE_PULSE-1) wait_ctr <= wait_ctr + 1;
                else begin
                    wait_ctr <= 0;
                    sram_we_n <= 1'b1;
                    state     <= S_WE_HI;
                end
            end

            // 写后恢复
            S_WE_HI: begin
                if(wait_ctr < WAIT_GAP) wait_ctr <= wait_ctr + 1;
                else begin
                    wait_ctr <= 0;
                    state    <= S_NEXT;
                end
            end

            // 下一地址或结束
            S_NEXT: begin
                // 递增数据（仅在模式00有效，其他模式也增无害）
                inc_data <= inc_data + 1'b1;

                if(addr_cur == last_addr) begin
                    sram_ce1_n <= 1'b1; sram_ce2 <= 1'b0;
                    dq_oe      <= 1'b0;
                    busy       <= 1'b0; done <= 1'b1;
                    state      <= S_DONE;
                end else begin
                    addr_cur <= addr_cur + 1;
                    state    <= S_SETUP;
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

