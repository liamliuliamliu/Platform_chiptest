`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2025/10/15 15:19:33
// Design Name: 
// Module Name: top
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


//      Author:lhj                                                              //
//                                                                              //
//          ALINX(shanghai) Technology Co.,Ltd                                  //
//          heijin                                                              //
//     WEB: http://www.alinx.com/                                               //
//     BBS: http://www.heijin.org/                                              //
//                                                                              //
//////////////////////////////////////////////////////////////////////////////////
//                                                                              //
// Copyright (c) 2017,ALINX(shanghai) Technology Co.,Ltd                        //
//                    All rights reserved                                       //
//                                                                              //
// This source file may be used and distributed without restriction provided    //
// that this copyright statement is not removed from the file and that any      //
// derivative work contains the original copyright notice and the associated    //
// disclaimer.                                                                  //
//                                                                              //
//////////////////////////////////////////////////////////////////////////////////

//================================================================================
//  Revision History:
//  Date          By            Revision    Change Description
//--------------------------------------------------------------------------------
//2019/07/31                   1.0          Original
//*******************************************************************************/
module top
(
// Inouts
inout [15:0]                        ddr3_dq,                //ddr3 data
inout [1:0]                         ddr3_dqs_n,             //ddr3 dqs negative
inout [1:0]                         ddr3_dqs_p,             //ddr3 dqs positive
// Outputs
output [13:0]                       ddr3_addr,              //ddr3 address
output [2:0]                        ddr3_ba,                //ddr3 bank
output                              ddr3_ras_n,             //ddr3 ras_n
output                              ddr3_cas_n,             //ddr3 cas_n
output                              ddr3_we_n,              //ddr3 write enable
output                              ddr3_reset_n,           //ddr3 reset,
output [0:0]                        ddr3_ck_p,              //ddr3 clock negative
output [0:0]                        ddr3_ck_n,              //ddr3 clock positive
output [0:0]                        ddr3_cke,               //ddr3_cke,
output [0:0]                        ddr3_cs_n,              //ddr3 chip select,
output [1:0]                        ddr3_dm,                //ddr3_dm
output [0:0]                        ddr3_odt,               //ddr3_odt
input                               sys_clk,                //system clock 50Mhz on board
output                              init_calib_complete,    //DDR initialization completion flag
output                              error,                  //ddr3 test error high is active
input                               rst_n,                   //reset ,low active

// === FT232H 同步 FIFO 口（FT245） ===
input               ft_clk,        // 来自FT232H的CLKOUT（典型60MHz）
input               ft_rxf_n,      // FT有数据可读（低有效）——本设计暂未用读回
input               ft_txe_n,      // FT可写（低有效）
output              ft_oe_n,       // 低有效
output              ft_rd_n,       // 低有效
output              ft_wr_n,       // 低有效
inout       [7:0]   ft_data,        // 数据总线
output              ft_siwu_n               // send immediate/wake up

);
/*************************************************************************
ddr3 parameter definition
****************************************************************************/
localparam nCK_PER_CLK              = 4;
localparam DQ_WIDTH                 = 16;
localparam ADDR_WIDTH               = 28;
localparam DATA_WIDTH               = 16;
localparam PAYLOAD_WIDTH            = 16;

localparam APP_DATA_WIDTH           = 2 * nCK_PER_CLK * PAYLOAD_WIDTH;
localparam APP_MASK_WIDTH           = APP_DATA_WIDTH / 8;


 // Wire declarations
wire                                sys_clk_200MHz;         //MIG IP clock input
wire                                wr_burst_data_req;      // write burst data request
wire                                wr_burst_finish;        // write burst finish flag
wire                                rd_burst_finish;        //read burst finish flag
wire                                rd_burst_req;           //read burst request
wire                                wr_burst_req;           //write burst request
wire[9:0]                           rd_burst_len;           //read burst length
wire[9:0]                           wr_burst_len;           //write burst length
wire[28:0]                          rd_burst_addr;          //read burst address
wire[28:0]                          wr_burst_addr;          //write burst address
wire                                rd_burst_data_valid;    //read burst data valid
wire[48* 8 - 1 : 0]                 rd_burst_data;          //read burst data
wire[48* 8 - 1 : 0]                 wr_burst_data;          //write burst data 
/*************************************************************************
// xilinx MIG IP application interface ports
****************************************************************************/
wire [ADDR_WIDTH-1:0]               app_addr;
wire [2:0]                          app_cmd;
wire                                app_en;
wire                                app_rdy;
wire [APP_DATA_WIDTH-1:0]           app_rd_data;
wire                                app_rd_data_end;
wire                                app_rd_data_valid;
wire [APP_DATA_WIDTH-1:0]           app_wdf_data;
wire                                app_wdf_end;
wire [APP_MASK_WIDTH-1:0]           app_wdf_mask;
wire                                app_wdf_rdy;
wire                                app_sr_active;
wire                                app_ref_ack;
wire                                app_zq_ack;
wire                                app_wdf_wren;

wire                                clk;
wire                                rst;


wire                                clk_200Mhz;


// DDR → FT 中间字节流
wire [7:0] usb_tx_data;
wire       usb_tx_valid;
wire       usb_tx_ready;

// mem_burst 读通路背压（替代你现在的 1'b1）
wire       rd_path_rdy;



/*************************************************************************
Generate the  clock required for the MIG
****************************************************************************/
clk_wiz_0 clk_refm0
(
.clk_out1                       (sys_clk_200MHz         ),      // output clk_out1
.reset                          (~rst_n                 ),      // input reset
.locked                         (                       ),      // output locked
.clk_in1                        (sys_clk                )       // input clk_in1
);         
/*************************************************************************
call MIG IP
****************************************************************************/
ddr3 u_ddr3
(
// Memory interface ports
.ddr3_addr                      (ddr3_addr              ),
.ddr3_ba                        (ddr3_ba                ),
.ddr3_cas_n                     (ddr3_cas_n             ),
.ddr3_ck_n                      (ddr3_ck_n              ),
.ddr3_ck_p                      (ddr3_ck_p              ),
.ddr3_cke                       (ddr3_cke               ),
.ddr3_ras_n                     (ddr3_ras_n             ),
.ddr3_we_n                      (ddr3_we_n              ),
.ddr3_dq                        (ddr3_dq                ),
.ddr3_dqs_n                     (ddr3_dqs_n             ),
.ddr3_dqs_p                     (ddr3_dqs_p             ),
.ddr3_reset_n                   (ddr3_reset_n           ),
.init_calib_complete            (init_calib_complete    ),
.ddr3_cs_n                      (ddr3_cs_n              ),
.ddr3_dm                        (ddr3_dm                ),
.ddr3_odt                       (ddr3_odt               ),
// Application interface ports
.app_addr                       (app_addr               ),
.app_cmd                        (app_cmd                ),
.app_en                         (app_en                 ),
.app_wdf_data                   (app_wdf_data           ),
.app_wdf_end                    (app_wdf_end            ),
.app_wdf_wren                   (app_wdf_wren           ),
.app_rd_data                    (app_rd_data            ),
.app_rd_data_end                (app_rd_data_end        ),
.app_rd_data_valid              (app_rd_data_valid      ),
.app_rdy                        (app_rdy                ),
.app_wdf_rdy                    (app_wdf_rdy            ),
.app_sr_req                     (1'b0                   ),
.app_ref_req                    (1'b0                   ),
.app_zq_req                     (1'b0                   ),
.app_sr_active                  (app_sr_active          ),
.app_ref_ack                    (app_ref_ack            ),
.app_zq_ack                     (app_zq_ack             ),
.ui_clk                         (clk                    ),
.ui_clk_sync_rst                (rst                    ),

.app_wdf_mask                   (app_wdf_mask           ),

.sys_clk_i                      (sys_clk_200MHz         ),      // System Clock Ports    
.sys_rst                        (rst_n                  )
);
/*************************************************************************
Burst mode read and write MIG IP module
****************************************************************************/
mem_burst
#(
.MEM_DATA_BITS                  (APP_DATA_WIDTH         ),
.ADDR_BITS                      (ADDR_WIDTH             )
)
mem_burst_m0
(
.rst                            (rst                    ),                                  
.mem_clk                        (clk                    ),                              
.rd_burst_req                   (rd_burst_req           ),                
.wr_burst_req                   (wr_burst_req           ),                
.rd_burst_len                   (rd_burst_len           ),                
.wr_burst_len                   (wr_burst_len           ),                 
.rd_burst_addr                  (rd_burst_addr          ),               
.wr_burst_addr                  (wr_burst_addr          ),               
.rd_burst_data_valid            (rd_burst_data_valid    ), 
.rd_burst_rdy                   (rd_path_rdy            ),  
.wr_burst_data_req              (wr_burst_data_req      ),       
.rd_burst_data                  (rd_burst_data          ),               
.wr_burst_data                  (wr_burst_data          ),               
.rd_burst_finish                (rd_burst_finish        ),           
.wr_burst_finish                (wr_burst_finish        ),           
.burst_finish                   (                       ),                             

.app_addr                       (app_addr               ),
.app_cmd                        (app_cmd                ),
.app_en                         (app_en                 ),
.app_wdf_data                   (app_wdf_data           ),
.app_wdf_end                    (app_wdf_end            ),
.app_wdf_mask                   (app_wdf_mask           ),
.app_wdf_wren                   (app_wdf_wren           ),
.app_rd_data                    (app_rd_data            ),
.app_rd_data_end                (app_rd_data_end        ),
.app_rd_data_valid              (app_rd_data_valid      ),
.app_rdy                        (app_rdy                ),
.app_wdf_rdy                    (app_wdf_rdy            ),
.ui_clk_sync_rst                (                       ),  
.init_calib_complete            (init_calib_complete    )
);
/*************************************************************************
Call memory test module
****************************************************************************/
mem_test
#(
.MEM_DATA_BITS                  (APP_DATA_WIDTH         ),
.ADDR_BITS                      (ADDR_WIDTH             )
)
mem_test_m0
(
.rst                            (rst                    ),                                 
.mem_clk                        (clk                    ),                               
.rd_burst_req                   (rd_burst_req           ),                         
.wr_burst_req                   (wr_burst_req           ),                         
.rd_burst_len                   (rd_burst_len           ),                     
.wr_burst_len                   (wr_burst_len           ),                    
.rd_burst_addr                  (rd_burst_addr          ),        
.wr_burst_addr                  (wr_burst_addr          ),        
.rd_burst_data_valid            (rd_burst_data_valid    ),                 
.wr_burst_data_req              (wr_burst_data_req      ),                   
.rd_burst_data                  (rd_burst_data          ),   
.wr_burst_data                  (wr_burst_data          ),    
.rd_burst_finish                (rd_burst_finish        ),                     
.wr_burst_finish                (wr_burst_finish        ),                      

.error                          (error                  )
);

// ========================================================================
// DDR 64bit（mem_clk域）→ CDC 异步FIFO → ft_clk域按 8bit 串行输出
// ========================================================================

// 功能test：
// wire data_valid;
// wire wr_rst_busy;
// wire rd_rst_busy;
// wire af_full;
// wire fifo_empty;


ddr_tx_ft #(
    .MEM_DATA_BITS (64),   // 必须与 mem_burst 的 rd_burst_data 位宽一致
    .AF_AW         (9)     // CDC FIFO 深度 = 2^9 个“宽词”，可按需调大
) u_ddr_to_ft_tx (
    // mem_clk 域（接你 MIG 的 ui_clk / 你工程里的 DDR 工作时钟）
    .mem_clk              (clk),                 // ← 替换为你的 DDR/mem 时钟名
    .mem_rst              (rst),                 // ← 与 mem_clk 同域的高有效复位
    .rd_burst_data        (rd_burst_data),       // ← 来自 mem_burst
    .rd_burst_data_valid  (rd_burst_data_valid), // ← 来自 mem_burst
    .rd_burst_rdy         (rd_path_rdy),         // → 回给 mem_burst 的背压
    // .data_valid              (data_valid),             // FIFO满标志，调试/观测用

    // ft_clk 域（FT232H 侧）
    .ft_clk               (ft_clk),
    .ft_rst               (rst),                 // 建议做 ft_clk 同步释放（可先复用 rst）
    .tx_data              (usb_tx_data),         // → 给 ft232h 的字节流
    .tx_valid             (usb_tx_valid),
    .tx_ready             (usb_tx_ready)        // ← 来自 ft232h

    // //test:
    // .wr_rst_busy         (wr_rst_busy),         // mem_rst 复位忙
    // .rd_rst_busy         (rd_rst_busy),         // ft_rst 复位忙
    // .data_valid          (data_valid),          // FIFO满标志，调试/观测用,   
    // .af_full             (af_full),
    // .fifo_empty          (fifo_empty)
);


// ========================================================================
// FT232H 同步 FIFO 发送（TX），只用发送方向。读方向现阶段忽略。
// ========================================================================
ft232h #(
    .TX_AW(9)
) u_ft232h (
    .ft_clk       (ft_clk),
    .rst          (rst),          // 建议在 ft_clk 域做同步释放

    .ft_rxf_n     (ft_rxf_n),
    .ft_txe_n     (ft_txe_n),
    .ft_oe_n      (ft_oe_n),
    .ft_rd_n      (ft_rd_n),
    .ft_wr_n      (ft_wr_n),
    .ft_data      (ft_data),

    // 上游字节流（接 ddr_to_ft_stream）
    .tx_in_data   (usb_tx_data),
    .tx_in_valid  (usb_tx_valid),
    .tx_in_ready  (usb_tx_ready),
    .ft_siwu_n    (ft_siwu_n)
    // RX 方向端口若模块还暴露出来，保持未用或按需要接观测信号即可
);



endmodule

