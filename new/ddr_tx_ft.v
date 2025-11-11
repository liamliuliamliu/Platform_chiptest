// ============================================================================
// 模块名：ddr_tx_ft
// 方向  ：仅 DDR -> USB（PC->FPGA 控制信号不经过此模块）
// 功能  ：将 DDR 读出的宽数据（mem_clk域）经异步FIFO安全跨域到 ft_clk，
//         再在 ft_clk 域内按字节（8bit）串行输出，提供 valid/ready 握手。
// 背压  ：端到端背压链路： ft端 tx_ready=0 → 串行器停 → CDC FIFO涨满 →
//         rd_burst_rdy 拉低 → mem_burst 停止推进 → 不丢数。
// 连接  ：
//   - mem侧：rd_burst_data/rd_burst_data_valid/rd_burst_rdy
//   - ft侧： tx_data/tx_valid/tx_ready  → 接你的 ft232h(tx_in_*)
// 要求  ：MEM_DATA_BITS 必须为8的整数倍（常见 32/64/128）
// 参数  ：AF_AW 为FIFO地址位宽，深度=2^AF_AW（单位：MEM_DATA_BITS“词”）
// ============================================================================
module ddr_tx_ft #(
  parameter integer MEM_DATA_BITS = 64,   // DDR返回的“一拍”位宽，8的整数倍
  parameter integer AF_AW         = 9,    // CDC FIFO 深度=2^AF_AW（单位：宽词）
  parameter integer LITTLE_ENDIAN = 1     // 1: 低字节先出；0: 高字节先出
)(
  // ---------------- mem_clk 域（接 mem_burst 读口） ----------------
  input                          mem_clk,
  input                          mem_rst,         // 高有效，同步 mem_clk
  input  [MEM_DATA_BITS-1:0]     rd_burst_data,   // 来自 mem_burst 的读数据
  input                          rd_burst_data_valid,
  (* mark_debug = "true" *) output                         rd_burst_rdy,    // 回给 mem_burst 的背压信号
//   output                         data_valid,

  // ---------------- ft_clk 域（接 FT 发送口） ----------------
  input                          ft_clk,
  input                          ft_rst,          // 高有效，同步 ft_clk
  output     [7:0]               tx_data,         // 送 ft232h.tx_in_data
  output                         tx_valid,        // 送 ft232h.tx_in_valid
  input                          tx_ready         // 来自 ft232h.tx_in_ready

//   //测试用信号：
//   output                      wr_rst_busy,     // mem_rst 复位忙
//   output                     rd_rst_busy,      // ft_rst 复位忙
//   output                    data_valid,       // FIFO满标志，调试/观测用,   
//   output                    af_full,
//   output                    fifo_empty

);

// ddr_to_ft_tx 内部核心替换：CDC + 宽度转换 全交给 XPM
// 端口保持你现在的：mem_clk/mem_rst/rd_burst_data*_  和 ft_clk/ft_rst/tx_* 三线
// 写64/128/256/384...bit都行，但读出是8bit；宽度比要是2的幂倍数

localparam W = MEM_DATA_BITS;   // 你的宽度，例如 64/128/384 等
localparam D = (1 << AF_AW);    // FIFO深度（宽字个数= 2^AF_AW

(* mark_debug = "true" *) wire              af_wr_en;
(* mark_debug = "true" *) wire              af_full;
(* mark_debug = "true" *) wire [7:0]        fifo_dout;
(* mark_debug = "true" *) wire              fifo_empty;
(* mark_debug = "true" *) wire              fifo_rd_en ;  // 下游握手读一个字节
(* mark_debug = "true" *) reg               data_valid_r;
(* mark_debug = "true" *) reg               wr_rst_busy_r;
(* mark_debug = "true" *) reg               rd_rst_busy_r;

always @(posedge mem_clk or posedge mem_rst) begin
  if (mem_rst) begin
    data_valid_r <= 0;// 复位时不接受数据
    wr_rst_busy_r <= 1;
    rd_rst_busy_r <= 1;
  end 
  else begin
    // 写入使能：读数据有效且FIFO未满时
    data_valid_r <= data_valid;
    wr_rst_busy_r <= wr_rst_busy;
    rd_rst_busy_r <= rd_rst_busy;
  end
end

// 用 ready 驱动回压（上游看到满就停）
// 上游写侧（mem_clk 域）
assign rd_burst_rdy =  ~af_full & ~wr_rst_busy;                 // 复位忙时不给ready
assign af_wr_en        = rd_burst_data_valid & ~af_full & ~wr_rst_busy;

// 下游读侧（ft_clk 域）
assign tx_valid = ~fifo_empty & ~rd_rst_busy;            // FWFT下用data_valid更稳
assign fifo_rd_en   = tx_valid & tx_ready & ~rd_rst_busy;
assign tx_data  = fifo_dout;

// 核心：XPM 异步 FIFO（块RAM实现，带宽度转换）
xpm_fifo_async #(
  .FIFO_MEMORY_TYPE     ("block"),    // 强制用BRAM
  .ECC_MODE             ("no_ecc"),
  .RELATED_CLOCKS       (0),
  .FIFO_WRITE_DEPTH     (D),          // 写侧深度（宽词个数）
  .WRITE_DATA_WIDTH     (W),          // 写入宽度 = MEM_DATA_BITS
  .READ_DATA_WIDTH      (8),          // 读出宽度 = 8bit
  .READ_MODE            ("fwft"),     // 推荐FWFT，简化 tx_valid 逻辑
  .FIFO_READ_LATENCY    (0),
  .WR_DATA_COUNT_WIDTH  (10),
  .RD_DATA_COUNT_WIDTH  (13),
  .PROG_EMPTY_THRESH    (16),
  .PROG_FULL_THRESH     (D-16)
) u_afifo (
  .rst            (mem_rst ), // 或用独立复位，均可
  .wr_clk         (mem_clk),
  .wr_en          (af_wr_en),
  .din            (rd_burst_data),    // 宽字
  .full           (af_full),
  .wr_rst_busy    (wr_rst_busy),

  .rd_clk         (ft_clk),
  .rd_en          (fifo_rd_en),
  .dout           (fifo_dout),        // 8bit
  .empty          (fifo_empty),
  .rd_rst_busy    (rd_rst_busy),

  .sleep          (1'b0),
  .prog_full      (),
  .prog_empty     (),
  .wr_data_count  (),
  .rd_data_count  (),
  .almost_full    (),
  .almost_empty   (),
  .data_valid     (data_valid)                  // FWFT可用此作 valid
);

endmodule

