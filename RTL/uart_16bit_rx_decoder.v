`timescale 1ns/1ns
// 串口16位数据接收解码模块（最终修复版）
// 帧格式：0xC7(帧头) → 16位数据高8位 → 16位数据低8位 → 0x6D(帧尾)
// 时钟：40MHz | 波特率：115200
module uart_16bit_rx_decoder
#(
    parameter CLK_FREQ    = 40_000_000,
    parameter UART_BPS    = 115200,
    parameter TIMEOUT_CNT = 160_000
)
(
    input               clk,
    input               rst_n,
    input               rx_pin,

    output reg [15:0]   data_out,
    output reg          data_valid,
    output reg          frame_error,
    output              rx_busy
);

reg [15:0]   data_temp;
wire                  rx_done;
wire [7:0]            rx_data;

// 状态机定义
reg [3:0]             state;  
localparam S_IDLE        = 4'b0000;
localparam S_DATA_HIGH   = 4'b0001;
localparam S_DATA_LOW    = 4'b0010;
localparam S_FRAME_TAIL  = 4'b0011;

// --------------------- 核心修复：同一时钟域，单级同步 ---------------------
reg                   rx_done_d;   
wire                  rx_done_pulse;   

always@(posedge clk or negedge rst_n) begin 
    if(!rst_n) begin                        
        rx_done_d <= 1'b0;
    end else begin                          
        rx_done_d <= rx_done;
    end
end
// 生成单周期脉冲
assign rx_done_pulse = rx_done & ~rx_done_d;

// --------------------- 修复：超时计数器逻辑 ---------------------
reg [19:0]            timeout_cnt;
always@(posedge clk or negedge rst_n) begin
    if(!rst_n) begin
        timeout_cnt <= 20'd0;
    end else if(state == S_IDLE || rx_done_pulse) begin
        timeout_cnt <= 20'd0;
    end else if(timeout_cnt < TIMEOUT_CNT) begin
        timeout_cnt <= timeout_cnt + 1'b1;
    end
end

// 例化UART接收模块
uart_rx
#(
    .UART_BPS(UART_BPS),
    .CLK_FREQ(CLK_FREQ)
)uart_rx_inst(
    .sys_clk    (clk),
    .sys_rst_n  (rst_n),
    .rx         (rx_pin),
    .po_data    (rx_data),
    .po_flag    (rx_done),
    .rx_busy    (rx_busy)
);

// --------------------- 主状态机（修复完成） ---------------------
always@(posedge clk or negedge rst_n) begin 
    if(!rst_n) begin
        state       <= S_IDLE;
        data_temp   <= 16'd0;
        data_out    <= 16'd0;
        data_valid  <= 1'b0;
        frame_error <= 1'b0;
    end else begin
        data_valid  <= 1'b0;
        frame_error <= 1'b0;

        // 超时处理：仅非空闲状态触发
        if(state != S_IDLE && timeout_cnt >= TIMEOUT_CNT) begin
            state       <= S_IDLE;
            data_temp   <= 16'd0;
            frame_error <= 1'b1;
        end
        else if(rx_done_pulse) begin
            case(state)
                S_IDLE: begin 
                    if(rx_data == 8'hC7) begin
                        state       <= S_DATA_HIGH;
                        data_temp   <= 16'd0;
                    end
                end

                S_DATA_HIGH: begin
                    data_temp[15:8] <= rx_data;
                    state           <= S_DATA_LOW;
                end

                S_DATA_LOW: begin
                    data_temp[7:0]  <= rx_data;
                    state           <= S_FRAME_TAIL;
                end

                S_FRAME_TAIL: begin
                    if(rx_data == 8'h6D) begin 
                        data_out    <= data_temp;
                        data_valid  <= 1'b1;
                    end
                    else begin
                        frame_error <= 1'b1;
                    end
                    state       <= S_IDLE;
                    data_temp   <= 16'd0;
                end

                default: begin
                    state       <= S_IDLE;
                    data_temp   <= 16'd0;
                end
            endcase
        end
    end
end

endmodule
