`timescale 1ns / 1ps                          
//-----------------------------------------------------------------------------
// 模块名称：hillside_phase_controller
// 版本：V3.1 架构优化版
// 功能：基于最小功率爬山搜索算法，自适应追踪最优相位，实现干扰抵消
// 核心特性：输入同步抗亚稳态 + 时序化死区计算 + 多区间参数适配 + 动态最优重置
//           功率差自适应步长 + 振荡检测逃逸 + 相位锁定微跟踪 + 全范围边界保护
//-----------------------------------------------------------------------------
module hillside_phase_controller
(
    input  wire             clk,                // 系统时钟
    input  wire             rst_n,              // 异步复位，低有效
    input  wire [15:0]      SIG_PERIOD_POINT,   // 外部输入：单周期采样点数
    input  wire [35:0]      avg_power,          // 外部输入：信号平均功率
    output reg  [11:0]      phase_ctrl          // 输出：相位控制字
);

//=========================================================================
// 一、参数配置区（工程可配置，分层定义，修改便捷）
//=========================================================================
//--------------------- 1. 全局固定参数 ---------------------
localparam INIT_PHASE       = 12'd2000;        // 初始相位值
localparam MAX_PHASE        = 12'd3999;        // 相位最大值
localparam PHASE_QUARTER    = 12'd1000;        // 90°相位边界值
localparam PHASE_3QUARTER   = 12'd3000;        // 270°相位边界值
localparam REVERSE_CNT_MAX  = 10'd1000;        // 算法振荡触发阈值

//--------------------- 2. 收敛锁定参数 ---------------------
localparam LOCK_CYCLE        = 16'd16;          // 相位收敛锁定周期
localparam LOCK_UNLOCK_COEFF = 3'd7;            // 失锁阈值放大系数
localparam ESCAPE_OFFSET     = 12'd80;          // 振荡逃逸相位偏移量

//--------------------- 3. 动态最优重置参数 ---------------------
localparam RESET_THRESHOLD   = 36'd8;          // 最优值异常判定阈值
localparam RESET_CNT_MAX     = 8'd20;           // 持续异常重置次数

//--------------------- 4. 锁定态微跟踪参数 ---------------------
localparam FINE_STEP         = 12'd1;           // 锁定后微调节步长
localparam FINE_EN           = 1'b0;            // 微跟踪功能使能

//--------------------- 5. 采样点数区间划分 ---------------------
localparam ZONE1  = 16'd400;
localparam ZONE2  = 16'd760;
localparam ZONE3  = 16'd1120;
localparam ZONE4  = 16'd1480;
localparam ZONE5  = 16'd1840;
localparam ZONE6  = 16'd2200;
localparam ZONE7  = 16'd2560;
localparam ZONE8  = 16'd2920;
localparam ZONE9  = 16'd3280;
localparam ZONE10 = 16'd3640;
localparam ZONE11 = 16'd4000;

//--------------------- 6. 多区间适配参数（大步长/中步长/小步长/阈值/死区系数） ---------------------
// 区间1：采样点数 400~760
localparam Z1_FAST=12'd16;  localparam Z1_MID=12'd8;  localparam Z1_SLOW=12'd1;
localparam Z1_SW1=7'd18;    localparam Z1_SW2=7'd5;    localparam Z1_COEFF=36'd1;

// 区间2：采样点数 760~1120
localparam Z2_FAST=12'd18;  localparam Z2_MID=12'd9;  localparam Z2_SLOW=12'd1;
localparam Z2_SW1=7'd20;    localparam Z2_SW2=7'd6;    localparam Z2_COEFF=36'd1;

// 区间3：采样点数 1120~1480
localparam Z3_FAST=12'd20;  localparam Z3_MID=12'd10;  localparam Z3_SLOW=12'd1;
localparam Z3_SW1=7'd22;    localparam Z3_SW2=7'd8;    localparam Z3_COEFF=36'd2;

// 区间4：采样点数 1480~1840
localparam Z4_FAST=12'd22;  localparam Z4_MID=12'd12;  localparam Z4_SLOW=12'd1;
localparam Z4_SW1=7'd26;    localparam Z4_SW2=7'd9;    localparam Z4_COEFF=36'd2;

// 区间5：采样点数 1840~2200
localparam Z5_FAST=12'd32;  localparam Z5_MID=12'd14;  localparam Z5_SLOW=12'd1;
localparam Z5_SW1=7'd32;    localparam Z5_SW2=7'd14;    localparam Z5_COEFF=36'd3;

// 区间6：采样点数 2200~2560
localparam Z6_FAST=12'd40;  localparam Z6_MID=12'd16;  localparam Z6_SLOW=12'd1;
localparam Z6_SW1=7'd36;    localparam Z6_SW2=7'd16;    localparam Z6_COEFF=36'd3;

// 区间7：采样点数 2560~2920*
localparam Z7_FAST=12'd60;  localparam Z7_MID=12'd19;  localparam Z7_SLOW=12'd1;
localparam Z7_SW1=7'd40;    localparam Z7_SW2=7'd18;    localparam Z7_COEFF=36'd4;

// 区间8：采样点数 2920~3280
localparam Z8_FAST=12'd80;  localparam Z8_MID=12'd22;  localparam Z8_SLOW=12'd1;
localparam Z8_SW1=7'd45;    localparam Z8_SW2=7'd23;   localparam Z8_COEFF=36'd4;

// 区间9：采样点数 3280~3640*
localparam Z9_FAST=12'd100;  localparam Z9_MID=12'd23;  localparam Z9_SLOW=12'd1;
localparam Z9_SW1=7'd50;    localparam Z9_SW2=7'd25;   localparam Z9_COEFF=36'd4;

// 区间10：采样点数 3640~4000
localparam Z10_FAST=12'd120; localparam Z10_MID=12'd25; localparam Z10_SLOW=12'd1;
localparam Z10_SW1=7'd54;   localparam Z10_SW2=7'd27;  localparam Z10_COEFF=36'd5;

//=========================================================================
// 二、内部信号定义区（按功能分组，清晰易懂）
//=========================================================================
//--------------------- 1. 输入双级同步器（抗亚稳态，FPGA必备） ---------------------
reg [15:0] sig_sample_d1, sig_sample_d2;
reg [35:0] avg_pow_d1, avg_pow_d2;
wire [15:0] sig_sample_sync;  // 同步后单周期采样点数
wire [35:0] avg_pow_sync;     // 同步后平均功率

//--------------------- 2. 区间参数时序寄存 ---------------------
reg [11:0] step_fast;         // 大步长
reg [11:0] step_mid;          // 中步长
reg [11:0] step_slow;         // 小步长
reg [6:0]  step_switch1;      // 大步长切换阈值
reg [6:0]  step_switch2;      // 中步长切换阈值
reg [35:0] dead_zone_coeff;   // 死区系数

//--------------------- 3. 核心控制寄存器 ---------------------
reg [11:0]  best_phase;       // 历史最优相位
reg [35:0]  best_power;       // 历史最小功率
reg         locked;           // 相位锁定标志
reg [15:0]  lock_cnt;         // 锁定计数器
reg [7:0]   reset_cnt;        // 最优值异常计数器
reg [15:0]  DELAY_CNT;        // 调节周期重载值
reg [15:0]  delay_cnt;        // 调节周期计数器
reg [35:0]  prev_power;       // 上一时刻功率
reg [35:0]  power_diff;       // 功率差值
reg [35:0]  dead_zone;        // 功率死区
reg         prev_dir;         // 上一时刻调节方向
reg         first_adjust;     // 首次调节标志
reg [11:0]  next_phase_comb;  // 组合逻辑计算相位
reg [11:0]  step_val;         // 最终决策步长
reg [11:0]  phase_final;      // 边界保护后相位
reg [11:0]  esc_phase;        // 振荡逃逸相位
reg [9:0]   reverse_cnt;      // 振荡计数器
reg         osc_escape_en;    // 振荡逃逸使能

//--------------------- 4. 控制信号 ---------------------
wire adjust_en;               // 相位调节使能

//=========================================================================
// 三、功能逻辑实现区（模块化实现，单一职责）
//=========================================================================
//-------------------------------------------------------------------------
// 模块1：外部输入双级同步器 - 消除亚稳态，保证采样稳定性
//-------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        sig_sample_d1 <= 16'd0; sig_sample_d2 <= 16'd0;
        avg_pow_d1    <= 36'd0; avg_pow_d2    <= 36'd0;
    end else begin
        sig_sample_d1 <= SIG_PERIOD_POINT; sig_sample_d2 <= sig_sample_d1;
        avg_pow_d1    <= avg_power;        avg_pow_d2    <= avg_pow_d1;
    end
end
assign sig_sample_sync = sig_sample_d2;
assign avg_pow_sync   = avg_pow_d2;

//-------------------------------------------------------------------------
// 模块2：时序化死区计算 - 消除组合逻辑延时，提升FPGA时序性能
//-------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        DELAY_CNT  <= 16'd4000;
        dead_zone  <= 36'd4000;
    end else begin
        DELAY_CNT  <= sig_sample_sync;
        dead_zone  <= dead_zone_coeff * sig_sample_sync;
    end
end

//-------------------------------------------------------------------------
// 模块3：采样点数区间判断 - 适配不同工况的步长/阈值参数
//-------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        step_fast<=Z10_FAST;step_mid<=Z10_MID;step_slow<=Z10_SLOW;
        step_switch1<=Z10_SW1;step_switch2<=Z10_SW2;dead_zone_coeff<=Z10_COEFF;
    end else begin
        case(1)
            (sig_sample_sync >= ZONE1 && sig_sample_sync < ZONE2): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z1_FAST,Z1_MID,Z1_SLOW,Z1_SW1,Z1_SW2,Z1_COEFF};
            (sig_sample_sync >= ZONE2 && sig_sample_sync < ZONE3): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z2_FAST,Z2_MID,Z2_SLOW,Z2_SW1,Z2_SW2,Z2_COEFF};
            (sig_sample_sync >= ZONE3 && sig_sample_sync < ZONE4): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z3_FAST,Z3_MID,Z3_SLOW,Z3_SW1,Z3_SW2,Z3_COEFF};
            (sig_sample_sync >= ZONE4 && sig_sample_sync < ZONE5): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z4_FAST,Z4_MID,Z4_SLOW,Z4_SW1,Z4_SW2,Z4_COEFF};
            (sig_sample_sync >= ZONE5 && sig_sample_sync < ZONE6): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z5_FAST,Z5_MID,Z5_SLOW,Z5_SW1,Z5_SW2,Z5_COEFF};
            (sig_sample_sync >= ZONE6 && sig_sample_sync < ZONE7): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z6_FAST,Z6_MID,Z6_SLOW,Z6_SW1,Z6_SW2,Z6_COEFF};
            (sig_sample_sync >= ZONE7 && sig_sample_sync < ZONE8): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z7_FAST,Z7_MID,Z7_SLOW,Z7_SW1,Z7_SW2,Z7_COEFF};
            (sig_sample_sync >= ZONE8 && sig_sample_sync < ZONE9): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z8_FAST,Z8_MID,Z8_SLOW,Z8_SW1,Z8_SW2,Z8_COEFF};
            (sig_sample_sync >= ZONE9 && sig_sample_sync < ZONE10): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z9_FAST,Z9_MID,Z9_SLOW,Z9_SW1,Z9_SW2,Z9_COEFF};
            (sig_sample_sync >= ZONE10 && sig_sample_sync <= ZONE11): 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z10_FAST,Z10_MID,Z10_SLOW,Z10_SW1,Z10_SW2,Z10_COEFF};
            default: 
                {step_fast,step_mid,step_slow,step_switch1,step_switch2,dead_zone_coeff} <= {Z10_FAST,Z10_MID,Z10_SLOW,Z10_SW1,Z10_SW2,Z10_COEFF};
        endcase
    end
end

//-------------------------------------------------------------------------
// 模块4：调节周期计数器 - 控制相位搜索更新频率
//-------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n)
        delay_cnt <= 16'd0;
    else if(delay_cnt == DELAY_CNT)
        delay_cnt <= 16'd0;
    else
        delay_cnt <= delay_cnt + 1'b1;
end
assign adjust_en = (delay_cnt == DELAY_CNT);

//-------------------------------------------------------------------------
// 模块5：动态最优值重置 - 应对功率突变，防止算法陷入局部最优
//-------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        best_phase  <= INIT_PHASE;
        best_power  <= 36'hFFFFFFFF;
        reset_cnt   <= 8'd0;
    end else if(adjust_en) begin
        if(avg_pow_sync > best_power * RESET_THRESHOLD) begin
            reset_cnt <= reset_cnt + 1'b1;
        end else begin
            reset_cnt <= 8'd0;
            if(avg_pow_sync < best_power) begin
                best_power <= avg_pow_sync;
                best_phase <= phase_ctrl;
            end
        end
        // 持续异常，重置最优值
        if(reset_cnt >= RESET_CNT_MAX) begin
            best_power  <= avg_pow_sync;
            best_phase  <= phase_ctrl;
            reset_cnt   <= 8'd0;
        end
    end
end

//-------------------------------------------------------------------------
// 模块6：相位收敛锁定逻辑 - 检测相位是否稳定锁定
//-------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        locked   <= 1'b0;
        lock_cnt <= 16'd0;
    end else if(adjust_en) begin
        if(osc_escape_en)
            lock_cnt <= 16'd0;   // 振荡时清零锁定计数器
        else if(locked) begin
            // 功率变化过大，自动失锁
            if(power_diff > dead_zone * LOCK_UNLOCK_COEFF) begin
                locked <= 1'b0;
                lock_cnt <= 16'd0;
            end
        end else begin
            // 功率稳定在死区内，累计锁定计数
            if(power_diff < dead_zone) begin
                lock_cnt <= lock_cnt + 1'b1;
                locked <= (lock_cnt == LOCK_CYCLE-1);
            end else begin
                lock_cnt <= 16'd0;
            end
        end
    end
end

//-------------------------------------------------------------------------
// 模块7：历史功率锁存 - 保存上一时刻功率值，用于差值计算
//-------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        prev_power   <= 36'd0;
        first_adjust <= 1'b1;
    end else if(adjust_en) begin
        prev_power   <= avg_pow_sync;
        first_adjust <= 1'b0;
    end
end

//-------------------------------------------------------------------------
// 模块8：功率差值计算 - 计算当前与上一时刻的功率绝对差
//-------------------------------------------------------------------------
always @(*) begin
    power_diff = (avg_pow_sync >= prev_power) ? (avg_pow_sync - prev_power) : (prev_power - avg_pow_sync);
end

//-------------------------------------------------------------------------
// 模块9：自适应步长决策 - 纯功率差判断，无预衰减
//-------------------------------------------------------------------------
always @(*) begin
    if(power_diff > sig_sample_sync * step_switch1)
        step_val = step_fast;    // 大功率差：大步长快速搜索
    else if(power_diff > sig_sample_sync * step_switch2)
        step_val = step_mid;     // 中功率差：中步长精细搜索
    else
        step_val = step_slow;   // 小功率差：小步长稳态调节
end

//-------------------------------------------------------------------------
// 模块10：爬山法核心算法 - 沿功率减小方向搜索最优相位
//-------------------------------------------------------------------------
always @(*) begin
    if (first_adjust || power_diff < dead_zone)
        next_phase_comb = phase_ctrl;  // 首次调节/功率死区：保持相位
    else if(avg_pow_sync < prev_power)
        next_phase_comb = prev_dir ? (phase_ctrl + step_val) : (phase_ctrl - step_val);  // 功率降低：保持方向
    else
        next_phase_comb = prev_dir ? (phase_ctrl - step_val) : (phase_ctrl + step_val);  // 功率升高：反转方向
end

//-------------------------------------------------------------------------
// 模块11：相位边界保护 - 防止相位输出超出合法范围
//-------------------------------------------------------------------------
always @(*) begin
    if(next_phase_comb >= MAX_PHASE)
        phase_final = PHASE_QUARTER;
    else if(next_phase_comb <= 12'd0)
        phase_final = PHASE_3QUARTER;
    else
        phase_final = next_phase_comb;
end

//-------------------------------------------------------------------------
// 模块12：算法振荡检测 - 检测反复震荡，触发逃逸机制
//-------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        reverse_cnt   <= 10'd0;
        osc_escape_en <= 1'b0;
    end else if(adjust_en) begin
        if(avg_pow_sync >= prev_power && power_diff >= dead_zone)
            reverse_cnt <= reverse_cnt + 1'b1;
        else
            reverse_cnt <= 10'd0;
        
        osc_escape_en <= (reverse_cnt >= REVERSE_CNT_MAX);
        if(osc_escape_en) reverse_cnt <= 10'd0;
    end
end

//-------------------------------------------------------------------------
// 模块13：振荡逃逸逻辑 - 震荡时跳变到最优相位，快速收敛
//-------------------------------------------------------------------------
always @(*) begin
    if(osc_escape_en) begin
        esc_phase = prev_dir ? (best_phase + ESCAPE_OFFSET) : (best_phase - ESCAPE_OFFSET);
        // 逃逸相位二次边界保护
        if(esc_phase >= MAX_PHASE)      esc_phase = PHASE_QUARTER;
        else if(esc_phase <= 12'd0)     esc_phase = PHASE_3QUARTER;
    end else begin
        esc_phase = phase_final;
    end
end

//-------------------------------------------------------------------------
// 模块14：最终相位输出 + 锁定态微跟踪 - 稳定后微调节抗漂移
//-------------------------------------------------------------------------
always @(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        phase_ctrl <= INIT_PHASE;
        prev_dir   <= 1'b1;
    end else if(adjust_en) begin
        // 未锁定：正常搜索调节
        if(!locked) begin
            phase_ctrl <= esc_phase;
            if(avg_pow_sync >= prev_power && power_diff >= dead_zone && !osc_escape_en)
                prev_dir <= ~prev_dir;
        end
        // 已锁定：微跟踪，抑制相位漂移
        else if(FINE_EN) begin
            phase_ctrl <= prev_dir ? (phase_ctrl + FINE_STEP) : (phase_ctrl - FINE_STEP);
            // 微跟踪边界保护
            if(phase_ctrl >= MAX_PHASE || phase_ctrl <= 12'd0) prev_dir <= ~prev_dir;
        end
    end
end

endmodule
