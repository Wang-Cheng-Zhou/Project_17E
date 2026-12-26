`timescale 1ns / 1ps
//-----------------------------------------------------------------------------
// 模块名称：aic_top
// 功能：自适应干扰对消系统顶层，整合所有子模块
// 输入：干扰信号B、混合信号A+B
// 输出：抵消干扰后的纯净信号A
//-----------------------------------------------------------------------------
module aic_top  
(
    input  wire         key_rst_n,    // 外部按键复位，低电平有效
    input  wire         inclk0_sig,   // 外部50MHz晶振时钟
    // ==================== 新增：按键输入（控制相位步进） ====================
    input  wire         key_in,       // 新增按键输入，低电平有效

    output wire         adc_clk_b,    // ADC_B采样时钟
    output wire         adc_clk_d,    // ADC_D采样时钟
    output wire         dac_clk,      // DAC输出时钟
    output wire         test_clk,      // DAC输出时钟

    input  wire [11:0]  adc_b,        // 输入：12位无符号干扰信号B
    input  wire [11:0]  adc_d,        // 输入：12位无符号混合信号A+B

    output wire signed [11:0] dac_a   // 输出：12位有符号纯净信号A
);

//==================== 内部信号定义 ====================
wire        sys_clk;                
wire        pll_areset;             
wire signed [11:0] phase_b;         
wire [35:0] avg_power;              
wire [11:0] phase_ctrl;             
wire signed [11:0] pure_signal;     
wire signed [11:0] d_phase_shifted; 

wire [15:0] SIG_PERIOD_POINT = 16'd2000;

//==================== 无符号转有符号信号 ====================
wire signed [11:0] adc_b_signed;
wire signed [11:0] adc_d_signed;

assign adc_b_signed = $signed(adc_b) - 12'sd2047;
assign adc_d_signed = $signed(adc_d) - 12'sd2047;

//==================== 复位逻辑 ====================
assign pll_areset = ~key_rst_n;
wire sys_rst_n = key_rst_n;

//==================== PLL例化 ====================
pll pll_inst 
(
    .areset ( pll_areset ),
    .inclk0 ( inclk0_sig ),
    .c0     ( sys_clk    )
);

//==================== 时钟分配 ====================
assign adc_clk_b = sys_clk;
assign adc_clk_d = sys_clk;
assign dac_clk   = sys_clk;
assign test_clk   = sys_clk;


//==================== 子模块例化 ====================
// 混合信号固定延迟（已修复按键触发逻辑，新增key_in连接）
fixed_phase_delay_d fixed_phase_delay_d_inst
(
    .clk        ( sys_clk       ),
    .rst_n      ( sys_rst_n     ),
    .key_in     ( key_in        ),  // ==================== 新增：连接按键信号 ====================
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
    .SIG_PERIOD_POINT   ( SIG_PERIOD_POINT  ),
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
    .SIG_PERIOD_POINT   ( SIG_PERIOD_POINT  ),
    .avg_power          ( avg_power         ),
    .phase_ctrl         ( phase_ctrl        )
);

//==================== 最终输出 ====================
assign dac_a = pure_signal;  

endmodule
