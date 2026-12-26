`timescale 1ns / 1ps
//-----------------------------------------------------------------------------
// 模块名称：fixed_phase_delay_d
// 功能：40MHz 按键控制相位延迟 + RAM延迟
// 修复：一次按键相位增加两次的问题
//-----------------------------------------------------------------------------
module fixed_phase_delay_d  
(
    input  wire                 clk,        // 40MHz时钟
    input  wire                 rst_n,      // 异步低电平复位
    input  wire                 key_in,     // 按键输入（低电平有效）
    input  wire signed [11:0]   din,        // 输入：混合信号A+B
    output reg  signed [11:0]   dout         // 输出：固定延迟后的信号
);

//==================== 唯一参数化：相位步进 ====================
parameter  PHASE_STEP    = 12'd50;     

//==================== 内部信号定义 ====================
reg  [11:0]  wr_addr;           
wire [11:0]  rd_addr;           
reg  [11:0]  phase_ctrl;        // 动态相位控制字（按键控制）
wire         key_flag;          // 消抖后按键有效脉冲
wire         key_state;         // 消抖后按键状态

// RAM 4000深度，12bit有符号数
(* ramstyle = "M9K" *) reg signed [11:0] ram [3999:0];

//==================== 例化参数化按键消抖模块 ====================
key_filter
#(
    .CNT_MAX    (20'd800_000),  // 40MHz 20ms消抖固定参数
    .KEY_ACTIVE (1'b0)          // 低电平有效固定参数
)
u_key_filter
(
    .sys_clk    (clk        ),
    .sys_rst_n  (rst_n      ),
    .key_in     (key_in     ),
    .key_flag   (key_flag   ),
    .key_state  (key_state  )
);

//==================== 修复：按键控制相位累加逻辑 ====================
// 只在【按键按下瞬间】触发累加（key_flag=1 且 当前状态为释放）
// 释放时的key_flag不再触发，彻底解决一次按键加两次的问题
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        phase_ctrl <= 12'd0;          // 复位相位=0
    end
    // 关键修复：增加 key_state == 1'b0 条件
    // 只有当按键按下（key_flag=1）且当前状态是释放（key_state=0）时，才累加
    else if(key_flag && key_state == 1'b0) begin            
        if(phase_ctrl <= 12'd3999 - PHASE_STEP)
            phase_ctrl <= phase_ctrl + PHASE_STEP;
        else
            phase_ctrl <= 12'd3999;    // 上限保护，不越界
    end
end

//==================== RAM写地址：环形递增 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        wr_addr <= 12'd0;
    end
    else if(wr_addr == 12'd3999) begin
        wr_addr <= 12'd0;
    end
    else begin
        wr_addr <= wr_addr + 1'b1;
    end
end

//==================== 动态读地址：按键控制相位延迟 ====================
assign rd_addr = (wr_addr >= phase_ctrl) ? 
                (wr_addr - phase_ctrl) :                     
                (wr_addr + 12'd4000 - phase_ctrl);          

//==================== RAM数据写入 ====================
always @(posedge clk) begin
    ram[wr_addr] <= din;
end

//==================== RAM数据读出 ====================
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        dout <= 12'sd0;
    end
    else begin
        dout <= ram[rd_addr];
    end
end

endmodule
