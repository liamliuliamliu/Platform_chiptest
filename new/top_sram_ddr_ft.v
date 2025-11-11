`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2025/11/06 11:38:28
// Design Name: 
// Module Name: top_sram_ddr_ft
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
// Top: top_sram_ddr_ft
// 功能：SRAM <-> DDR(MIG) <-> PC(FT232H)，并提供外部命令接口
// 约定：MEM_DATA_BITS = 64（每拍8B），与 mem_burst / ddr_tx_ft 一致
//======================================================================
module top_sram_ddr_ft
(
    // ------ 板上时钟/复位 ------
    input               sys_clk,            // e.g. 50MHz
    input               rst_n,              // 低有效

    // ------ DDR3 (MIG) 物理引脚 ------
    inout  [15:0]       ddr3_dq,
    inout  [1:0]        ddr3_dqs_n,
    inout  [1:0]        ddr3_dqs_p,
    output [13:0]       ddr3_addr,
    output [2:0]        ddr3_ba,
    output              ddr3_ras_n,
    output              ddr3_cas_n,
    output              ddr3_we_n,
    output              ddr3_reset_n,
    output [0:0]        ddr3_cke,
    output [0:0]        ddr3_ck_p,
    output [0:0]        ddr3_ck_n,
    output [0:0]        ddr3_cs_n,
    output [1:0]        ddr3_dm,
    output [0:0]        ddr3_odt,
    output              init_calib_complete,

    // ------ 外挂 SRAM 物理引脚 ------
    output [16:0]       sram_a,             // 按你的芯片位宽调整
    inout  [7:0]        sram_dq,
    output              sram_ce1_n,
    output              sram_ce2,
    output              sram_oe_n,
    output              sram_we_n,

    // ------ FT232H FIFO 接口 ------
    input               ft_clk,
    input               ft_rxf_n,
    input               ft_txe_n,
    output              ft_oe_n,
    output              ft_rd_n,
    output              ft_wr_n,
    inout  [7:0]        ft_data,
    output              ft_siwu_n,

    // ------ 外部命令接口（由你的上层控制模块驱动） ------
    input               cmd_valid,
    input  [2:0]        cmd_op,             // 000写SRAM 001读SRAM->DDR 010DDR->PC by region 011DDR->PC by addr
    input  [1:0]        cmd_pool_sel,       // 选择ddr地址池
    input  [16:0]       cmd_sram_base,      // 字节地址（按你的SRAM位宽改）
    input  [16:0]       cmd_sram_len,       // 字节数
    input  [1:0]        cmd_wr_mode,        // 00递增 01全0 10全1
    input  [23:0]       cmd_ddr_base_beat,  // 按拍地址
    input  [15:0]       cmd_ddr_beats,      // 拍数

    // ------ 执行状态 / 本次分配回执 ------
    output              orch_busy,
    output              orch_done,
    output              orch_err,
    output [3:0]        alloc_region_id,
    output [23:0]       alloc_ddr_base_beat,
    output [15:0]       alloc_beats
);

    // =========================
    // 常量：与原工程保持一致
    // =========================
    localparam integer MEM_DATA_BITS = 64;      // DDR一拍位宽
    localparam integer ADDR_BITS     = 24;      // mem_burst的“拍地址”位宽（与你工程一致）
    localparam integer APP_ADDR_W    = 28;      // MIG app_addr 位宽（参考你原top）
    localparam integer APP_DW        = 128;     // MIG APP侧位宽（保留你原IP设置）
    localparam integer APP_MASK_W    = APP_DW/8;

    // =========================
    // 时钟/复位
    // =========================
    wire sys_clk_200MHz;
    wire ui_clk, ui_rst;    // MIG 用户时钟与复位

    clk_wiz_0 u_clk_gen (
        .clk_out1 (sys_clk_200MHz),
        .reset    (~rst_n),
        .locked   (/*unused*/),
        .clk_in1  (sys_clk)
    );

    // =========================
    // MIG <-> APP 接口信号
    // =========================
    wire [APP_ADDR_W-1:0]     app_addr;
    wire [2:0]                app_cmd;
    wire                      app_en;
    wire                      app_rdy;

    wire [APP_DW-1:0]         app_wdf_data;
    wire                      app_wdf_end;
    wire [APP_MASK_W-1:0]     app_wdf_mask;
    wire                      app_wdf_wren;
    wire                      app_wdf_rdy;

    wire [APP_DW-1:0]         app_rd_data;
    wire                      app_rd_data_end;
    wire                      app_rd_data_valid;

    // MIG
    ddr3 u_ddr3 (
        // DDR3 PHY
        .ddr3_dq        (ddr3_dq),
        .ddr3_dqs_n     (ddr3_dqs_n),
        .ddr3_dqs_p     (ddr3_dqs_p),
        .ddr3_addr      (ddr3_addr),
        .ddr3_ba        (ddr3_ba),
        .ddr3_ras_n     (ddr3_ras_n),
        .ddr3_cas_n     (ddr3_cas_n),
        .ddr3_we_n      (ddr3_we_n),
        .ddr3_reset_n   (ddr3_reset_n),
        .ddr3_cke       (ddr3_cke),
        .ddr3_ck_p      (ddr3_ck_p),
        .ddr3_ck_n      (ddr3_ck_n),
        .ddr3_cs_n      (ddr3_cs_n),
        .ddr3_dm        (ddr3_dm),
        .ddr3_odt       (ddr3_odt),

        // APP
        .app_addr       (app_addr),
        .app_cmd        (app_cmd),
        .app_en         (app_en),
        .app_rdy        (app_rdy),

        .app_wdf_data   (app_wdf_data),
        .app_wdf_end    (app_wdf_end),
        .app_wdf_wren   (app_wdf_wren),
        .app_wdf_rdy    (app_wdf_rdy),
        .app_wdf_mask   (app_wdf_mask),

        .app_rd_data        (app_rd_data),
        .app_rd_data_end    (app_rd_data_end),
        .app_rd_data_valid  (app_rd_data_valid),

        .ui_clk         (ui_clk),
        .ui_clk_sync_rst(ui_rst),
        .init_calib_complete(init_calib_complete),

        .app_sr_req     (1'b0),
        .app_ref_req    (1'b0),
        .app_zq_req     (1'b0),
        .app_sr_active  (),
        .app_ref_ack    (),
        .app_zq_ack     (),

        .sys_clk_i      (sys_clk_200MHz),
        .sys_rst        (rst_n)
    );

    // =========================
    // mem_burst（拍宽=64）
    // =========================
    wire                    rd_burst_req;
    wire [9:0]              rd_burst_len;
    wire [ADDR_BITS-1:0]    rd_burst_addr;
    wire                    rd_burst_data_valid;
    wire [MEM_DATA_BITS-1:0]rd_burst_data;
    wire                    rd_path_rdy;
    wire                    rd_burst_finish;

    wire                    wr_burst_req;
    wire [9:0]              wr_burst_len;
    wire [ADDR_BITS-1:0]    wr_burst_addr;
    wire                    wr_burst_data_req;
    wire [MEM_DATA_BITS-1:0]wr_burst_data;
    wire                    wr_burst_finish;

    mem_burst #(
        .MEM_DATA_BITS  (MEM_DATA_BITS),   // 64
        .ADDR_BITS      (ADDR_BITS),       // 24（拍地址位宽）
        .RD_BUF_DEPTH   (16)
    ) u_mem_burst (
        .rst                    (ui_rst),
        .mem_clk                (ui_clk),

        .rd_burst_req           (rd_burst_req),
        .rd_burst_len           (rd_burst_len),
        .rd_burst_addr          (rd_burst_addr),
        .rd_burst_data_valid    (rd_burst_data_valid),
        .rd_burst_rdy           (rd_path_rdy),
        .rd_burst_data          (rd_burst_data),

        .wr_burst_req           (wr_burst_req),
        .wr_burst_len           (wr_burst_len),
        .wr_burst_addr          (wr_burst_addr),
        .wr_burst_data_req      (wr_burst_data_req),
        .wr_burst_data          (wr_burst_data),

        .rd_burst_finish        (rd_burst_finish),
        .wr_burst_finish        (wr_burst_finish),
        .burst_finish           (/*unused*/),

        // 直连 MIG APP 侧
        .app_addr               (app_addr),
        .app_cmd                (app_cmd),
        .app_en                 (app_en),
        .app_wdf_data           (app_wdf_data),
        .app_wdf_end            (app_wdf_end),
        .app_wdf_mask           (app_wdf_mask),
        .app_wdf_wren           (app_wdf_wren),
        .app_rd_data            (app_rd_data),
        .app_rd_data_end        (app_rd_data_end),
        .app_rd_data_valid      (app_rd_data_valid),
        .app_rdy                (app_rdy),
        .app_wdf_rdy            (app_wdf_rdy),
        .ui_clk_sync_rst        (/*unused*/),
        .init_calib_complete    (init_calib_complete)
    );

    // =========================
    // orchestrator（核心控制，SRAM<->DDR & DDR->PC）
    // =========================
    wire orch_busy_w, orch_done_w, orch_err_w;

    sram_ddr_orchestrator #(
        .SRAM_AW        (17),
        .SRAM_DW        (8),
        .DDR_ADDR_BITS  (ADDR_BITS),        // 与 mem_burst 的“拍地址位宽”一致
        .MEM_DATA_BITS  (MEM_DATA_BITS),    // 64
        .RD_BUF_DEPTH   (16),
        .POOL0_BASE     (24'h000000),
        .POOL0_LIM      (24'h01FFFF),
        .POOL1_BASE     (24'h020000),
        .POOL1_LIM      (24'h03FFFF),
        .REGION_MAX     (16)
    ) u_orch (
        .clk                    (ui_clk),
        .rst                    (ui_rst),

        // 命令口
        .cmd_valid              (cmd_valid),
        .cmd_op                 (cmd_op),
        .cmd_pool_sel           (cmd_pool_sel),
        .cmd_sram_base          (cmd_sram_base),
        .cmd_sram_len           (cmd_sram_len),
        .cmd_wr_mode            (cmd_wr_mode),
        .cmd_ddr_base_beat      (cmd_ddr_base_beat),
        .cmd_ddr_beats          (cmd_ddr_beats),

        // 状态/回执
        .busy                   (orch_busy_w),
        .done                   (orch_done_w),
        .err                    (orch_err_w),
        .alloc_region_id        (alloc_region_id),
        .alloc_ddr_base_beat    (alloc_ddr_base_beat),
        .alloc_beats            (alloc_beats),

        // mem_burst 写侧（SRAM读->DDR）
        .wr_burst_req           (wr_burst_req),
        .wr_burst_len           (wr_burst_len),
        .wr_burst_addr          (wr_burst_addr),
        .wr_burst_data_req      (wr_burst_data_req),
        .wr_burst_data          (wr_burst_data),
        .wr_burst_finish        (wr_burst_finish),

        // mem_burst 读侧（DDR->PC）
        .rd_burst_req           (rd_burst_req),
        .rd_burst_len           (rd_burst_len),
        .rd_burst_addr          (rd_burst_addr),
        .rd_burst_finish        (rd_burst_finish),

        // 外部SRAM物理口
        .sram_a                 (sram_a),
        .sram_dq                (sram_dq),
        .sram_ce1_n             (sram_ce1_n),
        .sram_ce2               (sram_ce2),
        .sram_oe_n              (sram_oe_n),
        .sram_we_n              (sram_we_n)
    );

    assign orch_busy = orch_busy_w;
    assign orch_done = orch_done_w;
    assign orch_err  = orch_err_w;

    // =========================
    // DDR -> FT232H 字节流
    // =========================
    wire [7:0]  usb_tx_data;
    wire        usb_tx_valid;
    wire        usb_tx_ready;

    ddr_tx_ft #(
        .MEM_DATA_BITS  (MEM_DATA_BITS), // 64
        .AF_AW          (9),
        .LITTLE_ENDIAN  (1)
    ) u_ddr_to_ft (
        .mem_clk                (ui_clk),
        .mem_rst                (ui_rst),
        .rd_burst_data          (rd_burst_data),
        .rd_burst_data_valid    (rd_burst_data_valid),
        .rd_burst_rdy           (rd_path_rdy),

        .ft_clk                 (ft_clk),
        .ft_rst                 (ui_rst),
        .tx_data                (usb_tx_data),
        .tx_valid               (usb_tx_valid),
        .tx_ready               (usb_tx_ready)
    );

    ft232h #(.TX_AW(9)) u_ft232h (
        .ft_clk         (ft_clk),
        .rst            (ui_rst),
        .ft_rxf_n       (ft_rxf_n),
        .ft_txe_n       (ft_txe_n),
        .ft_oe_n        (ft_oe_n),
        .ft_rd_n        (ft_rd_n),
        .ft_wr_n        (ft_wr_n),
        .ft_data        (ft_data),
        .tx_in_data     (usb_tx_data),
        .tx_in_valid    (usb_tx_valid),
        .tx_in_ready    (usb_tx_ready),
        .ft_siwu_n      (ft_siwu_n),
        .rx_drop_cnt    (/*open*/),
        .rx_last_byte   (/*open*/)
    );

endmodule
