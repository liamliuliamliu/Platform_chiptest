//////////////////////////////////////////////////////////////////////////////////
// Company: 
// Engineer: 
// 
// Create Date: 2025/10/08 21:26:04
// Design Name: 
// Module Name: mem_burst
// Project Name: 
// Target Devices: 
// Tool Versions: 
// Description: 
// 
// Dependencies: 
// Revision:
// Revision 0.01 - File Created
// Additional Comments:
// 此代码读取加背压，写入未加背压
// 写入时wdf_end信号一直拉高，也就是始终BL1推数据，MIG固定配置位BL8，但是由于容错兼容特性，mig会自动兼容
//////////////////////////////////////////////////////////////////////////////////


module mem_burst
#(
parameter                                 MEM_DATA_BITS     =   64, //数据总线位宽，一beat的数据位宽
parameter                                 ADDR_BITS         =   24, //地址总线位宽
parameter                                 RD_BUF_DEPTH      =   16          // 读侧弹性缓冲深度（按beat计）

)
(
input                                       rst,                            //reset
input                                       mem_clk,                        //clock
(* mark_debug = "true" *) input                                       rd_burst_req,                   //读取突发请求
input[9:0]                                  rd_burst_len,                   //read burst length
input[ADDR_BITS - 1:0]                      rd_burst_addr,                  //read burst address
(* mark_debug = "true" *) output                                      rd_burst_data_valid,            //读取突发数据有效
(* mark_debug = "true" *) input 										rd_burst_rdy,					//读取突发数据就绪，来自下层读模块
(* mark_debug = "true" *) output[MEM_DATA_BITS - 1:0]                 rd_burst_data,                  //read burst data


(* mark_debug = "true" *) input                                       wr_burst_req,                   //写入突发请求
input[9:0]                                  wr_burst_len,                   //write burst length
input[ADDR_BITS - 1:0]                      wr_burst_addr,                  //write burst address
(* mark_debug = "true" *) output                                      wr_burst_data_req,              //写入突发数据请求，给上层要数据
(* mark_debug = "true" *) input[MEM_DATA_BITS - 1:0]                  wr_burst_data,                  //write burst data


output                                      rd_burst_finish,                // read burst finish flag
output                                      wr_burst_finish,                // write burst finish flag
output                                      burst_finish,                   // write burst finish flag
/*************************************************************************
// xilinx MIG IP application interface ports
****************************************************************************/
output[ADDR_BITS-1:0]                       app_addr, //地址通道、字节地址
output[2:0]                                 app_cmd, //命令通道，read 001, write 000
output                                      app_en,//命令通道，命令有效
output [MEM_DATA_BITS-1:0]                  app_wdf_data,//写入的数据
output                                      app_wdf_end,//这一笔写的最后一个beat拉一拍
output [MEM_DATA_BITS/8-1:0]                app_wdf_mask,//掩码
output                                      app_wdf_wren,//写数据有效
input [MEM_DATA_BITS-1:0]                   app_rd_data, //读出的数据
input                                       app_rd_data_end, //读数据的最后一个beat拉一拍
input                                       app_rd_data_valid, //读数据有效
input                                       app_rdy, //命令/地址就绪，与app_en同为1握手成功，背压时置0
input                                       app_wdf_rdy, //写数据就绪，与app_wdf_wren同为1握手成功，背压时置0
input                                       ui_clk_sync_rst,  //用户接口时钟复位
input                                       init_calib_complete //DDR初始化完成
);
assign app_wdf_mask = {MEM_DATA_BITS/8{1'b0}}; //固定掩码，全部写入
/*************************************************************************
Define the state of the state machine
****************************************************************************/
localparam      IDLE                    =   3'd0;
localparam      MEM_READ                =   3'd1;
localparam      MEM_READ_WAIT           =   3'd2;
localparam      MEM_WRITE               =   3'd3;
localparam      MEM_WRITE_WAIT          =   3'd4;
localparam      READ_END                =   3'd5;
localparam      WRITE_END               =   3'd6;
// localparam      MEM_WRITE_FIRST_READ    =   3'd7;

reg [2:0]                                   state;
reg [9:0]                                   rd_addr_cnt;    // 已“下单”读命令地址条数（按拍）
reg [9:0]                                   rd_recv_cnt;    // 已“收货”返回拍数（app_rd_data_valid）
reg [9:0]                                   rd_out_cnt;     // 已“出货”给下层拍数（valid&&ready）

reg[9:0]                                    wr_addr_cnt;                    //write address count
reg[9:0]                                    wr_data_cnt;                    //write data count

//寄存器
reg[2:0]                                    app_cmd_r;
reg[ADDR_BITS-1:0]                          app_addr_r;
reg                                         app_en_r;
reg                                         app_wdf_end_r;
reg                                         app_wdf_wren_r;
assign app_cmd = app_cmd_r;
assign app_addr = app_addr_r;
assign app_en = app_en_r;
assign app_wdf_end = app_wdf_end_r;

assign app_wdf_data = wr_burst_data; //写入的数据直连
assign app_wdf_wren = app_wdf_wren_r & app_wdf_rdy; //写数据有效= 写数据就绪 & 写数据请求
assign rd_burst_finish = (state == READ_END); 
assign wr_burst_finish = (state == WRITE_END);
assign burst_finish = rd_burst_finish | wr_burst_finish; //读写突发完成信号

// assign rd_burst_data = app_rd_data; //读出的数据直连
// assign rd_burst_data_valid = app_rd_data_valid; //读数据有效直连



/* ==================== 读侧弹性缓冲（小FIFO） ==================== */
/* 简单环形FIFO：写口=app_rd_data_valid；读口=rd_burst_ready && 非空 */
localparam RD_PTR_W = $clog2(RD_BUF_DEPTH); //指针宽度
reg [MEM_DATA_BITS-1:0] rd_fifo_mem [0:RD_BUF_DEPTH-1];
reg [RD_PTR_W-1:0]      rd_wptr, rd_rptr;
reg [RD_PTR_W:0]        rd_count; // 0..RD_BUF_DEPTH

wire rd_fifo_full  = (rd_count == RD_BUF_DEPTH); 
wire rd_fifo_empty = (rd_count == 0);

wire rd_fifo_we = app_rd_data_valid && !rd_fifo_full;     // 从 MIG 写入本地 FIFO
wire rd_fifo_re = rd_burst_rdy && !rd_fifo_empty;       // 下层取数

assign rd_burst_data       = rd_fifo_mem[rd_rptr];// 读侧弹性缓冲输出数据
assign rd_burst_data_valid = !rd_fifo_empty; // 读侧数据有效即fifo非空

/* 写入 */
always @(posedge mem_clk or posedge rst) begin
  if (rst) begin
    rd_wptr  <= {RD_PTR_W{1'b0}};
  end else if (rd_fifo_we) begin
    rd_fifo_mem[rd_wptr] <= app_rd_data;
    rd_wptr <= rd_wptr + 1'b1;
  end
end

/* 读出 */
always @(posedge mem_clk or posedge rst) begin
  if (rst) begin
    rd_rptr <= {RD_PTR_W{1'b0}};
  end else if (rd_fifo_re) begin
    rd_rptr <= rd_rptr + 1'b1;
  end
end

/* 计数 */
always @(posedge mem_clk or posedge rst) begin
  if (rst) begin
    rd_count <= { (RD_PTR_W+1){1'b0} };
  end else begin
    case ({rd_fifo_we, rd_fifo_re})
      2'b10: rd_count <= rd_count + 1'b1;   // 仅写入
      2'b01: rd_count <= rd_count - 1'b1;   // 仅读出
      default: rd_count <= rd_count;        // 同时或都不动 => 计数不变
    endcase
  end
end

/*************************************************************************
生成写数据有效信号，app_wdf_wen_r 在写数据请求且写数据就绪时拉高
****************************************************************************/

assign wr_burst_data_req = (state == MEM_WRITE) & app_wdf_rdy ; //写入突发数据请求=写状态 & 写数据就绪，处于写状态且mig准备好接收数据时，给上层要数据

always@(posedge mem_clk or posedge rst)
begin
	if(rst)
	begin
		app_wdf_wren_r <= 1'b0;
	end
	else if(app_wdf_rdy)
		app_wdf_wren_r <= wr_burst_data_req;
end 
/*************************************************************************
Generate read and write burst state machine
****************************************************************************/
always@(posedge mem_clk or posedge rst)
begin
	if(rst)
	begin
		state         <= IDLE;
		app_cmd_r     <= 3'b000;
		app_addr_r    <= {ADDR_BITS{1'b0}};
		app_en_r      <= 1'b0;

		rd_addr_cnt   <= 10'd0;
		rd_recv_cnt   <= 10'd0;
		rd_out_cnt    <= 10'd0;

		wr_addr_cnt   <= 10'd0;
		wr_data_cnt   <= 10'd0;
		app_wdf_end_r <= 1'b0;
	end
	else if(init_calib_complete ==  1'b1)//Jump to read and write state machine when ddr initialization completed
	begin
		case(state)//初始化完成后：
			IDLE:
			begin
				if(rd_burst_req)//有读突发请求，跳转到MEM_READ状态，读突发地址和命令有效拉高
				begin
					state       <= MEM_READ;
					app_cmd_r   <= 3'b001;                         // READ
					app_addr_r  <= {rd_burst_addr, 3'd0};          // 按照beat地址 对齐
					app_en_r    <= 1'b1;

					rd_addr_cnt <= 10'd0;
					rd_recv_cnt <= 10'd0;
					rd_out_cnt  <= 10'd0;
				end
				else if(wr_burst_req)//有写突发请求，跳转到MEM_WRITE状态，写突发地址和命令有效拉高，计数器清零
				begin
					state <= MEM_WRITE;
					app_cmd_r <= 3'b000;
					app_addr_r <= {wr_burst_addr,3'd0};
					app_en_r <= 1'b1;
					wr_addr_cnt <= 0;
					app_wdf_end_r <= 1'b1;
					wr_data_cnt <= 0;
				end
			end
 /* ---------------- MEM_READ：发命令（受背压限流） + 接收数据进FIFO ---------------- */
			MEM_READ: begin
				/* A) 下单读命令：只有当 FIFO 还有空位（防溢出）才继续发 */
				// “未来占用” = 已下单 - 已出货 = rd_addr_cnt - rd_out_cnt
				// 发新命令需保证未来占用 < RD_BUF_DEPTH
				if (app_rdy && ((rd_addr_cnt - rd_out_cnt) < RD_BUF_DEPTH)) begin
					app_addr_r  <= app_addr_r + 8;
					if (rd_addr_cnt == rd_burst_len - 1) begin
						app_en_r    <= 1'b0;            // 发满 N 条命令
						rd_addr_cnt <= 10'd0;
						state       <= MEM_READ_WAIT;   // 转入等待剩余数据被“取走”
					end else begin
						rd_addr_cnt <= rd_addr_cnt + 1'b1;
					end
				end

				/* B) 接收返回数据：写入本地 FIFO（若满则暂停写入）并计“收货” */
				if (app_rd_data_valid && !rd_fifo_full) begin
					// 写入 FIFO 的实际逻辑在上面的 rd_fifo_we 中完成
					if (rd_recv_cnt == rd_burst_len - 1) begin
						rd_recv_cnt <= 10'd0;
						// 注意：读完成以“出货计数”为准，不在这里结束
					end else begin
						rd_recv_cnt <= rd_recv_cnt + 1'b1;
					end
				end

				/* C) 上层消费：valid（fifo非空） & ready 出货并计数；当出货满 N 拍 => 读完成 */
				if (rd_fifo_re) begin
					if (rd_out_cnt == rd_burst_len - 1) begin
						rd_out_cnt <= 10'd0;
						state      <= READ_END;         // 下层真正取完 N 拍，才算完成
					end else begin
						rd_out_cnt <= rd_out_cnt + 1'b1;
					end
				end
			end

			/* ---------------- MEM_READ_WAIT：命令已发完，仅等上层把 FIFO 里的数据取完 ---------------- */
			MEM_READ_WAIT: begin
				/* 接收返回数据继续写 FIFO（防溢出） */
				if (app_rd_data_valid && !rd_fifo_full) begin
				if (rd_recv_cnt == rd_burst_len - 1) begin
					rd_recv_cnt <= 10'd0;
				end else begin
					rd_recv_cnt <= rd_recv_cnt + 1'b1;
				end
				end

				/* 出货计数达到 N => 结束 */
				if (rd_fifo_re) begin
				if (rd_out_cnt == rd_burst_len - 1) begin
					rd_out_cnt <= 10'd0;
					state      <= READ_END;
				end else begin
					rd_out_cnt <= rd_out_cnt + 1'b1;
				end
				end
			end


			MEM_WRITE:
			begin
				if(app_rdy)//如果命令/地址就绪，开始写入下一个地址
				begin
					app_addr_r <= app_addr_r + 'b1000;
					if(wr_addr_cnt == wr_burst_len - 1)// write burst address end
					begin
						app_wdf_end_r <= 1'b0;
						app_en_r <= 1'b0;
					end
					else
					begin
						wr_addr_cnt <= wr_addr_cnt + 1;//write address count
					end
				end
					
				if(wr_burst_data_req)//如果写入突发数据请求，开始写入下一个数据
				begin
					
					if(wr_data_cnt == wr_burst_len - 1)
					begin
						state <= MEM_WRITE_WAIT;
					end
					else
					begin
						wr_data_cnt <= wr_data_cnt + 1;//write data count
					end
				end
				
			end
			READ_END:
				state <= IDLE;
			MEM_WRITE_WAIT:
			begin
				if(app_rdy)
				begin
					app_addr_r <= app_addr_r + 'b1000;
					if(wr_addr_cnt == wr_burst_len - 1)//wait after writing burst address end
					begin
						app_wdf_end_r <= 1'b0;
						app_en_r <= 1'b0;
						if(app_wdf_rdy) 
							state <= WRITE_END;
					end
					else
					begin
						wr_addr_cnt <= wr_addr_cnt + 1;
					end
				end
				else if(~app_en_r & app_wdf_rdy)
					state <= WRITE_END;				
			end
			WRITE_END:
				state <= IDLE;
			default:
				state <= IDLE;
		endcase
	end
end
endmodule 
