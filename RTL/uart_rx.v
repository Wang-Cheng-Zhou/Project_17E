`timescale  1ns/1ns
// 串口接收模块（UART Receiver）
// 核心功能：将异步串行的串口数据（RX）转换为8位并行数据输出
// 协议配置：
// - 波特率：115200bps（每秒传输115200位）
// - 帧格式：1位起始位(0) + 8位数据位（低位先行） + 1位停止位(1)
// - 时钟：40MHz系统时钟（需根据波特率计算分频系数）
// - 电平：空闲时RX为高电平，起始位拉低为0，停止位拉高为1
module  uart_rx
#(
    // 参数定义：可配置波特率和系统时钟，增强模块复用性
    parameter   UART_BPS    =   115200,        // 串口波特率：115200bps（常用值）
    parameter   CLK_FREQ    =   40_000_000     // 系统时钟频率：40MHz ✅ 核心修改
)
(
    // 输入端口
    input   wire            sys_clk     ,   // 40MHz系统时钟（上升沿有效）✅ 注释修改
    input   wire            sys_rst_n   ,   // 全局复位信号（低电平有效）
    input   wire            rx          ,   // 串口接收异步数据输入（外部RX引脚）

    // 输出端口
    output  reg     [7:0]   po_data     ,   // 串转并后的8位并行数据（有效时稳定输出）
    output  reg             po_flag     ,   // 并行数据有效标志（高电平1个时钟周期）
    output  reg             rx_busy          // 接收忙标志（1=正在接收，0=空闲）
);

// 波特率计数器最大值：自动计算每个波特率周期需要的时钟数
// 公式：CLK_FREQ / UART_BPS = 40_000_000 / 115200 ≈ 347 → 自动取整
localparam  BAUD_CNT_MAX    =   CLK_FREQ/UART_BPS;

// 内部寄存器定义（按功能分类）
// 1. RX信号同步寄存器（解决异步信号亚稳态问题）
reg         rx_reg1     ;   // 第一级同步：直接采RX引脚（可能不稳定）
reg         rx_reg2     ;   // 第二级同步：稳定的RX同步信号（跨时钟域亚稳态消除）
reg         rx_reg3     ;   // 第三级同步：保存上一拍的rx_reg2（用于下降沿检测）

// 2. 起始位检测相关
reg         start_nedge ;   // 起始位下降沿检测标志（1拍有效，触发接收开始）

// 3. 接收使能/计数控制
reg         work_en     ;   // 接收工作使能（1=启动接收，0=停止接收）
reg [12:0]  baud_cnt    ;   // 波特率计数器（0~346，计数每个波特率周期）
reg         bit_flag    ;   // 数据采样标志（波特率周期中点置1，保证采样稳定）
reg [3:0]   bit_cnt     ;   // 比特数计数器（0=起始位，1~8=8位数据位）

// 4. 数据暂存/输出
reg [7:0]   rx_data     ;   // 接收数据暂存（移位拼接8位数据）
reg         rx_flag     ;   // 接收完成临时标志（1拍有效，触发数据输出）

//------------------------ 步骤1：RX信号同步 + 亚稳态消除 ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        rx_reg1 <= 1'b1;
    else
        rx_reg1 <= rx;

always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        rx_reg2 <= 1'b1;
    else
        rx_reg2 <= rx_reg1;

always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        rx_reg3 <= 1'b1;
    else
        rx_reg3 <= rx_reg2;

//------------------------ 步骤2：检测起始位下降沿 ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        start_nedge <= 1'b0;
    else    if((~rx_reg2) && (rx_reg3))
        start_nedge <= 1'b1;
    else
        start_nedge <= 1'b0;

//------------------------ 步骤3：接收工作使能控制 ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        work_en <= 1'b0;
    else    if(start_nedge == 1'b1)
        work_en <= 1'b1;
    else    if((bit_cnt == 4'd8) && (bit_flag == 1'b1))
        work_en <= 1'b0;

//------------------------ 步骤4：接收忙信号输出 ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        rx_busy <= 1'b0;
    else
        rx_busy <= work_en;

//------------------------ 步骤5：波特率计数器 ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        baud_cnt <= 13'b0;
    else    if((baud_cnt == BAUD_CNT_MAX - 1) || (work_en == 1'b0))
        baud_cnt <= 13'b0;
    else    if(work_en == 1'b1)
        baud_cnt <= baud_cnt + 1'b1;

//------------------------ 步骤6：数据采样标志（中点采样） ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        bit_flag <= 1'b0;
    else    if(baud_cnt == BAUD_CNT_MAX/2 - 1)
        bit_flag <= 1'b1;
    else
        bit_flag <= 1'b0;

//------------------------ 步骤7：比特数计数器 ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        bit_cnt <= 4'b0;
    else    if((bit_cnt == 4'd8) && (bit_flag == 1'b1))
        bit_cnt <= 4'b0;
    else    if(bit_flag ==1'b1)
        bit_cnt <= bit_cnt + 1'b1;

//------------------------ 步骤8：数据移位接收（串行→并行） ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        rx_data <= 8'b0;
    else    if((bit_cnt >= 4'd1)&&(bit_cnt <= 4'd8)&&(bit_flag == 1'b1))
        rx_data <= {rx_reg2, rx_data[7:1]};

//------------------------ 步骤9：接收完成标志 ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        rx_flag <= 1'b0;
    else    if((bit_cnt == 4'd8) && (bit_flag == 1'b1))
        rx_flag <= 1'b1;
    else
        rx_flag <= 1'b0;

//------------------------ 步骤10：并行数据输出 ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        po_data <= 8'b0;
    else    if(rx_flag == 1'b1)
        po_data <= rx_data;

//------------------------ 步骤11：数据有效标志输出 ------------------------//
always@(posedge sys_clk or negedge sys_rst_n)
    if(sys_rst_n == 1'b0)
        po_flag <= 1'b0;
    else
        po_flag <= rx_flag;

endmodule
