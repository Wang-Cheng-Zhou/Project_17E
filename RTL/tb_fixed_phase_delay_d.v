`timescale 1ns / 1ps

// 相位延迟模块 仿真测试平台
module tb_fixed_phase_delay_d();

// 仿真信号定义
reg                 clk;        // 40MHz系统时钟
reg                 rst_n;      // 低电平复位
reg                 key_in;     // 按键输入
reg  signed [11:0]  din;        // 数据输入
wire signed [11:0]  dout;       // 延迟数据输出

// 观测内部关键信号（方便波形查看）
wire [11:0] phase_ctrl;         
wire        key_flag;           
wire        key_state;         

// 例化待测模块
fixed_phase_delay_d uut (
    .clk        (clk),
    .rst_n      (rst_n),
    .key_in     (key_in),
    .din        (din),
    .dout       (dout)
);

// 提取内部信号用于仿真监控
assign phase_ctrl = uut.phase_ctrl;
assign key_flag   = uut.key_flag;
assign key_state  = uut.key_state;

// 1. 生成40MHz时钟 (周期25ns，12.5ns翻转一次)
initial begin
    clk = 1'b0;
    forever #12.5 clk = ~clk;
end

// 2. 仿真激励：复位 + 按键测试 + 数据输入
initial begin
    // 信号初始化
    rst_n  = 1'b0;       // 初始复位
    key_in = 1'b1;       // 按键默认释放（高电平）
    din    = 12'sd0;     // 初始数据
    
    // 复位保持100ns
    #100;
    rst_n = 1'b1;        // 释放复位
    
    // 等待系统稳定 100us
    #100_000;
    
    // 输入测试数据（固定值，方便观察延迟）
    din = 12'sd123;
    
    // ==================== 连续3次按键测试 ====================
    $display("===== 开始第一次按键 =====");
    press_key();  // 第一次按键：相位+50
    #50_000_000;
    
    $display("===== 开始第二次按键 =====");
    press_key();  // 第二次按键：相位+50
    #50_000_000;
    
    $display("===== 开始第三次按键 =====");
    press_key();  // 第三次按键：相位+50
    #50_000_000;
    
    // 仿真结束
    #100_000;
    $stop;
end

// 3. 按键模拟任务：按下(低电平) -> 保持25ms(消抖) -> 释放(高电平)
// 25ms > 20ms消抖时间，确保触发有效按键信号
task press_key();
begin
    key_in = 1'b0;   // 按键按下（低电平有效）
    #25_000_000;     // 保持25ms
    key_in = 1'b1;   // 按键释放
    #30_000_000;     // 释放后保持30ms
end
endtask

// 4. 实时打印相位控制字变化
always @(phase_ctrl) begin
    $display("时间：%t ns | 当前相位控制字 = %d", $time, phase_ctrl);
end

endmodule
