`timescale 1ns / 1ps
//-----------------------------------------------------------------------------
// 模块名称：interf_cancel_power_calc
// 功能：1. 混合信号-延迟后干扰信号=目标信号 2. 计算输出信号功率
// 功率用于自适应算法判断干扰是否抵消完成
//-----------------------------------------------------------------------------
module interf_cancel_power_calc
(
    input  wire                 clk,                // 40MHz系统时钟
    input  wire                 rst_n,              // 异步复位，低电平有效
    input  wire [15:0]          SIG_PERIOD_POINT,   // 单周期采样点数
    input  wire signed [11:0]   din_d,              // 输入：混合信号A+B
    input  wire signed [11:0]   din_b,              // 输入：延迟后的干扰信号B
    output wire signed [11:0]   dout_e,             // 输出：抵消后的目标信号A
    output reg  [35:0]          avg_power           // 输出：信号平均功率
);

//==================== 内部信号定义 ====================
reg  [15:0] acc_cnt;              // 周期计数最大值
reg  [15:0] cnt;                  // 周期计数器
wire        acc_done;             // 一个周期完成标志

reg  [23:0] pow_temp;             // 单采样点功率
reg  [41:0] acc_reg;              // 功率累加器

wire signed [23:0] mult_out;      // 乘法器输出
reg  [23:0] mult_out_reg;         // 乘法器输出打拍

reg  signed [11:0] din_d_reg;     // 混合信号同步寄存器
reg  signed [11:0] din_b_reg;     // 干扰信号同步寄存器
reg  signed [12:0] sub_result;    // 减法运算中间值
reg  signed [11:0] dout_e_reg;    // 输出信号寄存器

//==================== 周期计数最大值配置 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        acc_cnt <= 16'd3999;
    end else begin
        acc_cnt <= SIG_PERIOD_POINT - 1'd1;
    end
end

//==================== 输入信号同步打拍 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        din_d_reg <= 12'sd0;
        din_b_reg <= 12'sd0;
    end else begin
        din_d_reg <= din_d;
        din_b_reg <= din_b;
    end
end

//==================== 干扰抵消+限幅保护 ====================
assign dout_e = dout_e_reg;
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        sub_result <= 13'sd0;
        dout_e_reg <= 12'sd0;
    end else begin
        // 核心运算：(A+B) - B = 目标信号A
        sub_result <= din_d_reg - din_b_reg;
        
        // 上溢限幅
        if(sub_result > 13'sd2047) begin      
            dout_e_reg <= 12'sd2047;
        end
        // 下溢限幅
        else if(sub_result < -13'sd2048) begin 
            dout_e_reg <= -12'sd2047;
        end
        // 正常输出
        else begin                              
            dout_e_reg <= sub_result[11:0];
        end
    end
end

//==================== 信号平方运算（求瞬时功率） ====================
mult mult_inst (
    .clock  ( clk     ),
    .dataa  ( dout_e  ),
    .result ( mult_out )
);

// 乘法器输出打拍
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        mult_out_reg <= 24'd0;
    end else begin
        mult_out_reg <= mult_out[23:0];
    end
end

//==================== 有符号转无符号功率 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        pow_temp <= 24'd0;
    end else begin
        pow_temp <= $unsigned(mult_out_reg);
    end
end

//==================== 周期计数器 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        cnt <= 16'd0;
    end
    else if(acc_done) begin
        cnt <= 16'd0;
    end
    else begin
        cnt <= cnt + 1'b1;
    end
end

// 周期完成标志
assign acc_done = (cnt == acc_cnt); 

//==================== 功率累加 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        acc_reg <= 42'd0;
    end
    else if(acc_done) begin
        acc_reg <= 42'd0;
    end
    else begin
        acc_reg <= acc_reg + {18'd0, pow_temp};
    end
end

//==================== 平均功率输出 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        avg_power <= 36'd0;
    end
    else if(acc_done) begin
        avg_power <= (acc_reg[41:6]) >> 5;
    end
end

endmodule
