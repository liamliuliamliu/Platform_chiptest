
// ============================================================================
// 模块名：ft232h
// 功能  ：FT232H 同步FIFO接口（FT245模式），包含：
//         1) 向PC发送（TX-only缓冲）：内部环形缓冲(无XPM)，8bit valid/ready上行接口；
//         2) 从PC读取（RX时序）：严格遵循FT读时序，当前版本读取后丢弃数据（计数可观测）。
// 说明  ：
//   - 时钟域：全部工作在 ft_clk（来自FT232H的CLKOUT，典型60MHz）。
//   - 写时序（PC<-FPGA）：当 TXE#(ft_txe_n)=0 且本地缓冲非空，保持 WR#=0，
//       在每个 ft_clk 上升沿写出1字节；非写时三态 ft_data。
//   - 读时序（PC->FPGA）：当 RXF#(ft_rxf_n)=0，先 OE#=0 使能FT232H驱动总线，
//       再拉 RD#=0，于上升沿采样；当前实现将读到的字节丢弃（可选计数/最后值观测）。
//   - 流控/背压：TX 路由 tx_in_ready → 内部缓冲满则拉低；PC背压(TXE#=1)会停止写、
//       缓冲占用上升，向上游形成端到端背压。RX 路严格满足握手，不阻塞PC。
//   - 存储推断：环形缓冲用二维reg推断，综合器可映射到BRAM/LUT-RAM，深度2^N。
// ----------------------------------------------------------------------------
// 端口：
//   ft_clk, rst           : 时钟与同步复位（高有效）
//   ft_rxf_n, ft_txe_n    : FT232H 标志，RXF#=0可读，TXE#=0可写
//   ft_oe_n, ft_rd_n, ft_wr_n, ft_data[7:0] : FT245引脚
//   tx_in_*               : 上游8bit流接口（valid/ready）
//   tx_level              : 发送缓冲占用（字节数）
//   rx_drop_cnt           : 丢弃的接收字节计数（便于调试/观测）
// 可选：
//   - 若时序裕量不足，可把“数据直驱总线”改为打一拍输出（见下注释）。
// ============================================================================

module ft232h #(
  parameter integer TX_AW = 9  // 发送缓冲深度=2^TX_AW 字节；建议≥9(512B)或≥10(1KB)
)(
  input         ft_clk,
  input         rst,

  // FT232H 状态/控制
  (* mark_debug = "true" *)input         ft_rxf_n,     // 读可用(0有效)：FT内部FIFO有数据可读
  (* mark_debug = "true" *)input         ft_txe_n,     // 写可用(0有效)：FT内部FIFO有空间可写
  (* mark_debug = "true" *)output        ft_oe_n,      // 输出使能(低有效)：READ状态时拉低，允许FT驱动总线
  (* mark_debug = "true" *)output reg    ft_rd_n,      // 读使能(低有效)：READ状态且RXF#=0时拉低
  (* mark_debug = "true" *)output        ft_wr_n,      // 写使能(低有效)：WRITE状态且TXE#=0且缓冲非空时拉低
  (* mark_debug = "true" *)inout  [7:0]  ft_data,      // 数据总线：READ时由FT驱动，WRITE时由FPGA驱动

  // 上游发送流接口（同域 ft_clk）
  (* mark_debug = "true" *) input  [7:0]  tx_in_data,   // 待发送字节
  (* mark_debug = "true" *) input         tx_in_valid,  // 上游数据有效
  (* mark_debug = "true" *) output        tx_in_ready,  // 本地缓冲可接收
  output ft_siwu_n,

  // 调试/观测（RX读丢弃）
  output reg [31:0] rx_drop_cnt,  // 已丢弃的接收字节数
  output reg [7:0]  rx_last_byte  // 最近一次读取到的字节
);
  
  assign ft_siwu_n = 1'b1;
  // ==========================================================================
  // 1) 内部发送缓冲（单时钟环形队列）：内存 + 读写指针 + 占用计数
  // ==========================================================================
  localparam integer DEPTH = (1 << TX_AW);

  reg [7:0] mem [0:DEPTH-1];
  reg [TX_AW-1:0] wptr, rptr;
  reg [TX_AW:0]   used;

  wire buf_full  = (used == DEPTH[TX_AW:0]);
  wire buf_empty = (used == { (TX_AW+1){1'b0} });

  assign tx_in_ready = ~buf_full; 


  // 上游写入：valid & ready 时写入1字节
  always @(posedge ft_clk) begin
    if (rst) begin
      wptr <= {TX_AW{1'b0}};
    end 
    else if (tx_in_valid && tx_in_ready) begin
      mem[wptr] <= tx_in_data;
      wptr <= wptr + 1'b1;
    end
  end

  // ==========================================================================
  // 2) 总线方向管理与状态机
  //    状态优先级：优先 READ（避免PC端RX溢出），否则在可写时 WRITE。
  // ==========================================================================
  localparam [1:0] S_IDLE  = 2'd0,
                   S_READ  = 2'd1,
                   S_WRITE = 2'd2;

  (* mark_debug = "true" *) reg [1:0] state, state_n;

  // ft_oe_n：READ时置0，其余置1
  assign ft_oe_n = (state == S_READ) ? 1'b0 : 1'b1;

  // 写条件：可写且有数据
  wire can_write = (~ft_txe_n) & (~buf_empty);

  // ft_wr_n：WRITE且可写时置0
  assign ft_wr_n = (state == S_WRITE && can_write) ? 1'b0 : 1'b1;

  // ft_data：WRITE阶段由FPGA驱动（mem[rptr]），其他阶段高阻
  assign ft_data = (state == S_WRITE && can_write) ? mem[rptr] : 8'hZZ;

  // 组合状态跳转
  always @(*) begin
    state_n = state;
    case (state)
      S_IDLE: begin
        if (~ft_rxf_n)                       state_n = S_READ;           // 有数据就先读
        else if (can_write)                  state_n = S_WRITE;          // 否则能写就写
        else                                 state_n = S_IDLE;
      end
      S_READ: begin
        if (ft_rxf_n)                        state_n = S_IDLE;           // 读空回空闲
        else                                 state_n = S_READ;           // 持续读
      end
      S_WRITE: begin
        if (~can_write)                      state_n = S_IDLE;           // 写不动回空闲
        else                                 state_n = S_WRITE;          // 持续写
      end
      default:                                state_n = S_IDLE;
    endcase
  end

  // 时序状态寄存
  always @(posedge ft_clk) begin
    if (rst) state <= S_IDLE;
    else     state <= state_n;
  end

  // ==========================================================================
  // 3) 写路径消费：每当真正“可写”时，消费一个字节（rptr++，used--）
  //    注意：此处使用“数据直驱 + 同拍消费”，保证下一个采样沿前数据已稳定。
  //    若布线/时序吃紧，可切换为“打一拍数据再拉WR#”（见注释）。
  // ==========================================================================
  always @(posedge ft_clk) begin
    if (rst) begin
      rptr <= {TX_AW{1'b0}};
    end 
    else if (state == S_WRITE && can_write) begin
      rptr <= rptr + 1'b1;
    end
  end

  // 占用计数：上游写入+1；成功写到FT -1；同时发生不变
  always @(posedge ft_clk) begin
    if (rst) begin
      used <= {(TX_AW+1){1'b0}};
    end 
    else begin
      case ({tx_in_valid & tx_in_ready, (state==S_WRITE) & can_write})
        2'b10: used <= used + 1'b1;
        2'b01: used <= used - 1'b1;
        default: used <= used;
      endcase
    end
  end

  // ==========================================================================
  // 4) 读路径实现：严格拉握手，采样后丢弃（更新 rx_last_byte / 计数）
  //    时序（同步FIFO模式）：
  //      RXF#=0 → OE#=0（允许FT驱动总线）→ RD#=0，在 ft_clk 上升沿采样数据。
  //    这里在 READ 状态保持 RD#=0 连续读，直到 RXF# 返回1。
  // ==========================================================================
  always @(posedge ft_clk) begin
    if (rst) begin
      ft_rd_n      <= 1'b1;
      rx_drop_cnt  <= 32'd0;
      rx_last_byte <= 8'h00;
    end else begin
      if (state == S_READ) begin
        // 只要RXF#=0就保持读有效
        ft_rd_n <= (ft_rxf_n) ? 1'b1 : 1'b0;

        // 在READ且RD#=0时，FT会在上升沿推出新字节到总线，采样并丢弃
        if (~ft_rxf_n) begin
          // 注意：READ阶段总线由FT驱动，我们不应驱动ft_data
          rx_last_byte <= ft_data;   // 采样到的最后一个字节（便于调试）
          rx_drop_cnt  <= rx_drop_cnt + 1'b1;
        end
      end else begin
        ft_rd_n <= 1'b1; // 非READ阶段不读
      end
    end
  end

  // ==========================================================================
  // 5) 时序注意（可选的更稳实现）：
  //    - 当前实现：WRITE时将 mem[rptr] 组合直驱 ft_data，并在同拍消费(rptr++)。
  //      只要你的综合布线能满足 ft_clk 对应的setup/hold 就OK（60MHz通常充裕）。
  //    - 若时序紧张：改为两拍节奏
  //        第1拍：q_data <= mem[rptr]; 不拉WR#
  //        第2拍：驱动 ft_data = q_data，同时 ft_wr_n=0；该拍末 rptr++。
//      代价：吞吐延时+1clk，但更稳。
// ============================================================================

endmodule


/*fpga->pc 时序中，首先FT232H将RXF#拉低，此时可以读取FIFO里的数据
FPGA可将OE#先拉低，过至少一个时钟周期，再将RD#拉低，在CLKOUT上升沿采集数据；

pc->fpga 写时序中，FT232H将TXE#拉低，表示现在可写，
FPGA可将WR#拉低，在CLKOUT上升沿写入数据。
*/
// module ft232h
// (   
// input               usb_sys_clk,
// input               ft_clk,
// input               rst,
// (* mark_debug = "true" *)input               ft_rxf_n,  //Data available
// (* mark_debug = "true" *)input               ft_txe_n,  //Space available
// (* mark_debug = "true" *)output              ft_oe_n, //输出使能，低有效
// (* mark_debug = "true" *)output reg          ft_rd_n, 
// (* mark_debug = "true" *)output              ft_wr_n,
// inout[7:0]          ft_data,
// output                                       ft_siwu_n,

// (* mark_debug = "true" *)input  [7:0]        tx_in_data,
// (* mark_debug = "true" *)input               tx_in_valid,
// (* mark_debug = "true" *)output              tx_in_ready
// );
// localparam IDLE   = 0;
// localparam READ   = 1;
// localparam WRITE  = 2;

// (* mark_debug = "true" *)reg[3:0]           state;
// reg                buf_wr; //写fifo使能 
// reg[7:0]           buf_data; //写fifo数据
// wire[7:0]          ft_data_out; //读fifo数据
// wire               buf_empty; //fifo空标志
// wire               buf_full; //fifo满标志
// wire               buf_rd; //读fifo使能

// reg               ft_oe_n_d0; //fpga读使能寄存器
// (* mark_debug = "true" *)wire  [7:0]        dout; 
// assign ft_oe_n = (state == READ) ? 1'b0 : 1'b1; //fpga读使能，读状态时使能
// assign tx_in_ready = ~ft_txe_n;
// assign dout = (tx_in_ready == 1'b1 && tx_in_valid == 1'b1) ? tx_in_data : 8'd0; //上游数据有效且ft232h可写时，送数据
// assign ft_data = (ft_oe_n == 1'b0) ? 8'hzz : dout; //fpga读数据总线
// assign ft_wr_n = (state == WRITE && ft_txe_n == 1'b0 ) ? 1'b0 : 1'b1;//写使能，写状态且FT232有空间且fifo非空时使能
// assign buf_rd =  (state == WRITE && ft_txe_n == 1'b0 ) ? 1'b1 : 1'b0;//读fifo使能，写状态且FT232有空间且fifo非空时读fifo
// assign ft_siwu_n = 1'b1; //不使用发送立即/唤醒功能
// reg rst_ff1, rst_ff2;
// always @(posedge ft_clk or posedge rst) begin
//   if (rst) begin
//     rst_ff1 <= 1'b1;
//     rst_ff2 <= 1'b1;
//   end else begin
//     rst_ff1 <= 1'b0;
//     rst_ff2 <= rst_ff1;
//   end
// end
// wire rst_sync = rst_ff2;


// always@(posedge ft_clk or posedge rst_sync)
// begin
//     if(rst_sync == 1'b1)
//         ft_oe_n_d0 <= 1'b0;
//     else 
//         ft_oe_n_d0 <= ft_oe_n;
// end

// always@(posedge ft_clk or posedge rst_sync)
// begin
//     if(rst_sync == 1'b1)
//         buf_wr <= 1'b0;
//     else if(state == READ)
//         buf_wr <= ~ft_oe_n_d0 & ~ft_rxf_n;
//     else
//         buf_wr <= 1'b0;
// end

// always@(posedge ft_clk or posedge rst_sync)
// begin
//     if(rst_sync == 1'b1)
//         buf_data <= 8'd0;
//     else if(state == READ)
//         buf_data <= ft_data;
// end

// always@(posedge ft_clk or posedge rst_sync)
// begin
//     if(rst_sync == 1'b1)
//         ft_rd_n <= 1'b1;
//     else if(ft_rxf_n == 1'b1)
//         ft_rd_n <= 1'b1;
//     else if(state == READ)
//         ft_rd_n <= 1'b0;
// end
// always@(posedge ft_clk or posedge rst_sync)
// begin
// if(rst_sync == 1'b1)
// begin
// state <= IDLE;
// end
// else
// case(state)
//     IDLE:
//     begin
//         if(ft_rxf_n == 1'b0)
//         begin
//             state <= READ;
//         end
//         else if(ft_txe_n == 1'b0 )
//         begin
//             state <= WRITE;
//         end
//     end
//     READ:
//     begin
//         if(ft_rxf_n == 1'b1)
//         begin
//             state <= IDLE;
//         end
//     end
//     WRITE:
//     begin
//         if(ft_txe_n == 1'b1 )
//         begin
//             state <= IDLE;
//         end
//     end
//     default:
//         state <= IDLE;
// endcase
// end

                
// endmodule