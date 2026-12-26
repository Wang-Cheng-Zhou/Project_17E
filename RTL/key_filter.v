`timescale  1ns/1ns
module  key_filter
#(
    parameter CNT_MAX    = 20'd800_000,  // 40MHz时钟：20ms消抖计数最大值 40e6*0.02=800000
    parameter KEY_ACTIVE = 1'b0         // 按键有效电平：0=低电平有效，1=高电平有效
)
(
    input   wire    sys_clk     ,   // 系统时钟：40MHz
    input   wire    sys_rst_n   ,   // 全局复位：低电平有效
    input   wire    key_in      ,   // 异步按键输入信号
    output  reg     key_flag    ,   // 按键状态变化单脉冲（1个时钟周期有效）
    output  reg     key_state       // 按键稳定状态：1=按下，0=释放
);

// ---------------------- 内部信号定义 ----------------------
reg     [19:0]  cnt_20ms    ;   // 20ms消抖计数器
reg             key_in_dly  ;   // 按键同步打拍寄存器（消除亚稳态）

// ---------------------- 异步信号同步打拍 ----------------------
always@(posedge sys_clk or negedge sys_rst_n) begin
    if(!sys_rst_n)
        key_in_dly <= ~KEY_ACTIVE;
    else
        key_in_dly <= key_in;
end

// ---------------------- 20ms消抖计数器 ----------------------
always@(posedge sys_clk or negedge sys_rst_n) begin
    if(!sys_rst_n)
        cnt_20ms <= 20'b0;
    // 按键状态稳定，计数器清零
    else if((key_in_dly != KEY_ACTIVE && key_state == 1'b0) || 
            (key_in_dly == KEY_ACTIVE && key_state == 1'b1))
        cnt_20ms <= 20'b0;
    // 状态不稳定，计数器累加
    else if(cnt_20ms < CNT_MAX)
        cnt_20ms <= cnt_20ms + 1'b1;
    // 计数满，保持值
    else
        cnt_20ms <= cnt_20ms;
end

// ---------------------- 状态更新与标志生成 ----------------------
always@(posedge sys_clk or negedge sys_rst_n) begin
    if(!sys_rst_n) begin
        key_flag  <= 1'b0;
        key_state <= 1'b0;
    end else begin
        // 计数满 → 确认按键按下
        if(cnt_20ms == CNT_MAX && key_in_dly == KEY_ACTIVE && key_state == 1'b0) begin
            key_flag  <= 1'b1;
            key_state <= 1'b1;
        end
        // 计数满 → 确认按键释放
        else if(cnt_20ms == CNT_MAX && key_in_dly != KEY_ACTIVE && key_state == 1'b1) begin
            key_flag  <= 1'b1;
            key_state <= 1'b0;
        end
        // 无状态变化
        else begin
            key_flag  <= 1'b0;
            key_state <= key_state;
        end
    end
end

endmodule
