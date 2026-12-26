`timescale 1ns / 1ps
//-----------------------------------------------------------------------------
// 模块名称：top
// 功能：自适应干扰对消系统顶层 + 串口动态配置采样点数
// 时钟：40MHz  |  串口波特率：115200
// 串口协议：0xC7(帧头) + 16位采样点数 + 0x6D(帧尾)
//-----------------------------------------------------------------------------
module top  
(
    input  wire         key_rst_n,    // 外部按键复位，低电平有效
    input  wire         inclk0_sig,   // 外部晶振时钟（PLL输出40MHz）
    // 新增串口输入
    input  wire         rx_pin,       // 串口接收引脚
    // ==================== 新增：相位控制按键输入（低电平有效） ====================
    input  wire         key_in,       

    output wire         adc_clk_b,    // ADC_B采样时钟
    output wire         adc_clk_d,    // ADC_D采样时钟
    output wire         dac_clk,      // DAC输出时钟

    input  wire [11:0]  adc_b,        // 输入：12位无符号干扰信号B
    input  wire [11:0]  adc_d,        // 输入：12位无符号混合信号A+B

    output wire signed [11:0] dac_a   // 输出：12位有符号纯净信号A
);

//==================== 内部信号定义 ====================
wire        sys_clk;                // PLL输出 40MHz 系统时钟
wire        pll_areset;             
wire signed [11:0] phase_b;         
wire [35:0] avg_power;              
wire [11:0] phase_ctrl;             
wire signed [11:0] pure_signal;     
wire signed [11:0] d_phase_shifted; 

// 【修改】采样点数：串口动态配置（默认值2000）
reg  [15:0]  SIG_PERIOD_POINT;      

//==================== 无符号转有符号信号 ====================
wire signed [11:0] adc_b_signed;
wire signed [11:0] adc_d_signed;

assign adc_b_signed = $signed(adc_b) - 12'sd2047;
assign adc_d_signed = $signed(adc_d) - 12'sd2047;

//==================== 复位逻辑 ====================
assign pll_areset = ~key_rst_n;
wire sys_rst_n = key_rst_n;

//==================== PLL例化（输出40MHz） ====================
pll pll_inst 
(
    .areset ( pll_areset ),
    .inclk0 ( inclk0_sig ),
    .c0     ( sys_clk    )  // 系统时钟：40MHz
);

//==================== 时钟分配 ====================
assign adc_clk_b = sys_clk;
assign adc_clk_d = sys_clk;
assign dac_clk   = sys_clk;

//========================================================================
// 【新增】串口16位采样点数接收模块 例化
// 时钟：40MHz | 波特率：115200
//========================================================================
wire [15:0]  uart_data_out;
wire         uart_data_valid;
wire         uart_frame_error;
wire         uart_rx_busy;

uart_16bit_rx_decoder
#(
    .CLK_FREQ    (40_000_000),   // 严格匹配40MHz时钟
    .UART_BPS    (115200),
    .TIMEOUT_CNT (160_000)
)
uart_16bit_rx_inst
(
    .clk        (sys_clk),       // 40MHz系统时钟
    .rst_n      (sys_rst_n),     // 系统复位
    .rx_pin     (rx_pin),        // 串口输入

    .data_out   (uart_data_out), // 串口接收的16位采样点数
    .data_valid (uart_data_valid),// 数据有效标志
    .frame_error(uart_frame_error),// 帧错误
    .rx_busy    (uart_rx_busy)   // 接收忙
);

//========================================================================
// 【新增】采样点数更新逻辑：串口收到有效数据时更新
//========================================================================
always @(posedge sys_clk or negedge sys_rst_n) begin
    if(!sys_rst_n)
        SIG_PERIOD_POINT <= 16'd2000;  // 默认采样点数
    else if(uart_data_valid)
        SIG_PERIOD_POINT <= uart_data_out; // 串口下发新值
end

//==================== 原有子模块例化（适配按键输入） ====================
// 混合信号固定延迟（已修复按键逻辑，新增key_in连接）
fixed_phase_delay_d fixed_phase_delay_d_inst
(
    .clk        ( sys_clk       ),
    .rst_n      ( sys_rst_n     ),
    .key_in     ( key_in        ),  // ==================== 连接按键信号 ====================
    .din        ( adc_d_signed  ),
    .dout       ( d_phase_shifted )
);

// 干扰信号可编程延迟
ram_based_phase_delay ram_based_phase_delay_inst
(
    .clk        ( sys_clk       ),
    .rst_n      ( sys_rst_n     ),
    .din        ( adc_b_signed  ),
    .phase_ctrl ( phase_ctrl    ),
    .dout       ( phase_b       )
);

// 干扰抵消+功率计算
interf_cancel_power_calc interf_cancel_power_calc_inst
(
    .clk                ( sys_clk           ),
    .rst_n              ( sys_rst_n         ),
    .SIG_PERIOD_POINT   ( SIG_PERIOD_POINT  ), // 动态采样点数
    .din_d              ( d_phase_shifted   ),
    .din_b              ( phase_b           ),
    .dout_e             ( pure_signal       ),
    .avg_power          ( avg_power         )
);

// 爬山法自适应控制
hillside_phase_controller hillside_phase_controller_inst
(
    .clk                ( sys_clk           ),
    .rst_n              ( sys_rst_n         ),
    .SIG_PERIOD_POINT   ( SIG_PERIOD_POINT  ), // 动态采样点数
    .avg_power          ( avg_power         ),
    .phase_ctrl         ( phase_ctrl        )
);

//==================== 最终输出 ====================
assign dac_a = pure_signal;  

endmodule
