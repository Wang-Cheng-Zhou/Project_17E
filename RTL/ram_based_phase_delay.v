`timescale 1ns / 1ps
//-----------------------------------------------------------------------------
// 模块名称：ram_based_phase_delay
// 功能：基于FPGA片内RAM的环形缓冲可编程相位延迟器
// 原理：通过控制RAM读写地址差，实现0~360°精准相位延迟
// 适用：10kHz正弦波，40MHz采样时钟，4000点/周期
//-----------------------------------------------------------------------------
module ram_based_phase_delay
(
    input  wire                 clk,        // 系统时钟：40MHz
    input  wire                 rst_n,      // 异步复位，低电平有效
    input  wire signed [11:0]   din,        // 输入：12位有符号干扰信号B
    input  wire        [11:0]   phase_ctrl,// 相位控制字：0~3999对应0~360°延迟
    output reg  signed [11:0]   dout        // 输出：相位延迟后的干扰信号
);

//==================== 内部信号定义 ====================
reg  [11:0] wr_addr;           // RAM写地址指针，0~3999循环
wire [11:0] rd_addr;           // RAM读地址指针，由相位控制字计算

// 定义4000×12bit的片内RAM，强制调用M9K硬件资源
(* ramstyle = "M9K" *) reg signed [11:0] ram [3999:0];

//==================== 写地址环形递增逻辑 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        wr_addr <= 12'd0;      // 复位：写地址归零
    end
    else if(wr_addr == 12'd3999) begin
        wr_addr <= 12'd0;      // 地址溢出，环形归零
    end
    else begin
        wr_addr <= wr_addr + 1'b1; // 正常：每个时钟写地址+1
    end
end

//==================== 读地址计算逻辑 ====================
// 公式：读地址 = 写地址 - 延迟值；地址为负时+4000环形修正
assign rd_addr = (wr_addr >= phase_ctrl) ? 
                (wr_addr - phase_ctrl) :           
                (wr_addr + 12'd4000 - phase_ctrl); 

//==================== RAM同步写入逻辑 ====================
always @(posedge clk) begin
    ram[wr_addr] <= din;  // 每个时钟将输入数据写入当前写地址
end

//==================== RAM同步读出+输出锁存 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        dout <= 12'sd0;        // 复位：输出归零
    end
    else begin
        dout <= ram[rd_addr];  // 读取延迟后的数据并输出
    end
end

endmodule
