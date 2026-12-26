`timescale 1ns / 1ps
//-----------------------------------------------------------------------------
// 模块名称：tb_top
// 功能：自适应干扰对消系统 + 串口动态配置采样点数 仿真测试台
// 配置：采样点数800 | A=50kHz | B=55kHz | 波特率115200
// 改动：屏蔽fixed_phase_delay_d按键功能，相位控制字固定为0不变
//-----------------------------------------------------------------------------
module tb_top();

// 输入信号定义
reg         key_rst_n;
reg         inclk0_sig;
// 【新增】串口接收引脚
reg         rx_pin;       
// ==================== 新增：固定相位控制按键（永久屏蔽） ====================
reg         key_in;          

// 顶层输出时钟
wire        adc_clk_b;
wire        adc_clk_d;
wire        dac_clk;

// ADC/DAC信号
wire signed [11:0] dac_a;
wire [11:0] adc_b;
wire [11:0] adc_d;

// 仿真辅助信号
real        time_real;
reg  signed [11:0] sig_A;
reg  signed [11:0] sig_B;
wire signed [11:0] mix_signal_signed;
integer     i;

// UART参数配置
localparam  UART_BPS     = 115200;
localparam  BIT_PERIOD   = 1_000_000_000 / UART_BPS;  // 比特周期8680ns

// 调试观测信号
wire [11:0] fixed_phase      = top_inst.fixed_phase_delay_d_inst.phase_ctrl;
wire [11:0] phase_ctrl       = top_inst.hillside_phase_controller_inst.phase_ctrl;
wire [35:0] avg_power        = top_inst.interf_cancel_power_calc_inst.avg_power;
wire signed [11:0] dout_e     = top_inst.interf_cancel_power_calc_inst.dout_e;
// 【新增】观测串口信号
wire        uart_valid       = top_inst.uart_data_valid;
wire [15:0] uart_data        = top_inst.uart_data_out;

//-----------------------------------------------------------------------------
// 50MHz输入时钟生成
//-----------------------------------------------------------------------------
initial begin
    inclk0_sig = 1'b0;
    forever #10 inclk0_sig = ~inclk0_sig;
end

//-----------------------------------------------------------------------------
// 复位信号 + 串口初始电平（UART空闲为高）+ 按键固定高电平
//-----------------------------------------------------------------------------
initial begin
    key_rst_n = 1'b0;
    rx_pin    = 1'b1;  // 串口空闲高电平
    // ==================== 按键永久高电平（低电平有效，永不触发） ====================
    key_in    = 1'b1; 
    #200;
    key_rst_n = 1'b1;
end

//-----------------------------------------------------------------------------
// 时间基准计数器
//-----------------------------------------------------------------------------
always @(posedge adc_clk_d or negedge key_rst_n) begin
    if(!key_rst_n)
        time_real <= 0.0;
    else
        time_real <= time_real + 25e-9;
end

//-----------------------------------------------------------------------------
// 正弦波信号生成（修改：A=50kHz  B=55kHz）
//-----------------------------------------------------------------------------
// 纯净有用信号 A（幅值600，12位有符号，50kHz）
always @(posedge adc_clk_d or negedge key_rst_n) begin
    if(!key_rst_n)
        sig_A <= 12'sd0;
    else
        sig_A <= $rtoi(500.0 * $sin(2.0 * 3.1415926535 * 50_000.0 * time_real));
end

// 干扰信号 B（幅值600，12位有符号，55kHz）
always @(posedge adc_clk_d or negedge key_rst_n) begin
    if(!key_rst_n)
        sig_B <= 12'sd0;
    else
        sig_B <= $rtoi(500.0 * $sin(2.0 * 3.1415926535 * 55_000.0 * time_real));
end

//-----------------------------------------------------------------------------
// 信号组合 + 有符号转无符号
//-----------------------------------------------------------------------------
assign mix_signal_signed = sig_A + sig_B;
assign adc_b = sig_B + 12'd2048;
assign adc_d = mix_signal_signed + 12'd2048;

//-----------------------------------------------------------------------------
// UART单字节发送任务
//-----------------------------------------------------------------------------
task uart_send_byte;
    input [7:0] byte_data;
    integer i;
begin
    rx_pin = 1'b0;          // 起始位
    #BIT_PERIOD;
    // 8位数据（低位先行）
    for(i=0; i<8; i=i+1)begin
        rx_pin = byte_data[i];
        #BIT_PERIOD;
    end
    rx_pin = 1'b1;          // 停止位
    #BIT_PERIOD;
end
endtask

//-----------------------------------------------------------------------------
// 【修改】串口发送测试：配置采样点数为 800 (0x0320)
// 帧格式：0xC7(帧头) + 0x03(高8位) + 0x20(低8位) + 0x6D(帧尾)
//-----------------------------------------------------------------------------
initial begin
    #1000;  // 等待系统稳定
    $display("========== 串口开始配置采样点数 ==========");
    
    uart_send_byte(8'hC7);  // 帧头
    uart_send_byte(8'h03);  // 采样点数高8位 (800 = 0x0320)
    uart_send_byte(8'h20);  // 采样点数低8位
    uart_send_byte(8'h6D);  // 帧尾
    
    #(BIT_PERIOD*10);
    $display("========== 串口配置完成 ==========");
    $display("采样点数更新为：%d", sig_period_point);
end

//-----------------------------------------------------------------------------
// 顶层模块例化（适配新顶层top + 串口rx_pin + 固定按键key_in）
//-----------------------------------------------------------------------------
top top_inst(
    .key_rst_n  (key_rst_n),
    .inclk0_sig (inclk0_sig),
    .rx_pin     (rx_pin),        // 【新增】串口引脚连接
    // ==================== 连接固定按键信号 ====================
    .key_in     (key_in),       
    
    .adc_clk_b  (adc_clk_b),
    .adc_clk_d  (adc_clk_d),
    .dac_clk    (dac_clk),
    
    .adc_b      (adc_b),
    .adc_d      (adc_d),
    .dac_a      (dac_a)
);

//-----------------------------------------------------------------------------
// 仿真时长
//-----------------------------------------------------------------------------
initial begin
    #500_000_000;
    $stop;
end

//-----------------------------------------------------------------------------
// RAM初始化清零
//-----------------------------------------------------------------------------
initial begin
    for(i=0; i<4000; i=i+1) begin
        top_inst.ram_based_phase_delay_inst.ram[i] = 12'sd0;
        top_inst.fixed_phase_delay_d_inst.ram[i]   = 12'sd0;
    end
end

//-----------------------------------------------------------------------------
// 实时打印串口配置结果
//-----------------------------------------------------------------------------
always @(posedge top_inst.sys_clk) begin
    if(uart_valid) begin
        $display("串口接收成功！采样点数 = 0x%04h (%d)", uart_data, uart_data);
    end
end

endmodule
