`timescale 1ns/1ns
// 串口16位解码模块 仿真测试平台
// 时钟：40MHz | 波特率：115200 | 帧格式：0xC7+高8位+低8位+0x6D
module tb_uart_16bit_rx_decoder();

// 仿真参数
parameter CLK_FREQ     = 40_000_000;
parameter UART_BPS     = 115200;
parameter BIT_PERIOD   = 1_000_000_000 / UART_BPS;  // UART比特周期 8680ns

// 测试信号定义
reg         clk;
reg         rst_n;
reg         rx_pin;
wire [15:0] data_out;
wire        data_valid;
wire        frame_error;
wire        rx_busy;

// 例化待测模块(DUT)
uart_16bit_rx_decoder
#(
    .CLK_FREQ   (CLK_FREQ),
    .UART_BPS   (UART_BPS)
)
dut
(
    .clk        (clk),
    .rst_n      (rst_n),
    .rx_pin     (rx_pin),
    .data_out   (data_out),
    .data_valid (data_valid),
    .frame_error(frame_error),
    .rx_busy    (rx_busy)
);

// 1. 生成40MHz系统时钟 (周期25ns)
initial begin
    clk = 1'b0;
    forever #12.5 clk = ~clk;
end

// 2. 初始化复位信号
initial begin
    rst_n = 1'b0;
    rx_pin = 1'b1;  // UART空闲为高电平
    #100;
    rst_n = 1'b1;
    #100;
end

// 3. UART发送单字节任务 (起始位0 + 8位数据 + 停止位1，低位先行)
task uart_send_byte;
    input [7:0] byte_data;  // 待发送字节
    integer i;
begin
    rx_pin = 1'b0;          // 发送起始位
    #BIT_PERIOD;
    
    // 发送8位数据 (低位先行)
    for(i=0; i<8; i=i+1)begin
        rx_pin = byte_data[i];
        #BIT_PERIOD;
    end
    
    rx_pin = 1'b1;          // 发送停止位
    #BIT_PERIOD;
end
endtask

// 4. 主测试序列
initial begin
    $display("========== 串口16位解码模块 仿真开始 ==========");
    #200;

    // ============== 测试用例1：发送正常完整帧 ==============
    // 帧格式：0xC7(帧头) + 0x12(高8位) + 0x34(低8位) + 0x6D(帧尾)
    // 预期输出：data_out=16'h1234，data_valid=1，frame_error=0
    $display("\n---------- 测试1：发送正常帧 ----------");
    uart_send_byte(8'hC7);  // 帧头
    uart_send_byte(8'h12);  // 高8位
    uart_send_byte(8'h34);  // 低8位
    uart_send_byte(8'h6D);  // 帧尾
    #(BIT_PERIOD*10);       // 等待接收完成

    // ============== 测试用例2：发送帧尾错误帧 ==============
    // 帧格式：0xC7 + 0x56 + 0x78 + 0x00(错误帧尾)
    // 预期输出：frame_error=1，data_valid=0
    $display("\n---------- 测试2：发送帧尾错误帧 ----------");
    uart_send_byte(8'hC7);
    uart_send_byte(8'h56);
    uart_send_byte(8'h78);
    uart_send_byte(8'h00);
    #(BIT_PERIOD*10);

    // ============== 测试用例3：超时测试 ==============
    // 只发送帧头，不发送后续数据 → 触发超时复位
    // 预期输出：frame_error=1，状态机回到空闲
    $display("\n---------- 测试3：超时测试 ----------");
    uart_send_byte(8'hC7);
    #(BIT_PERIOD*20);       // 等待超时

    #500;
    $display("\n========== 仿真结束 ==========");
    $stop;
end

// 5. 实时监控输出信号
always @(posedge clk) begin
    if(data_valid) begin
        $display("接收成功！16位数据 = 0x%04h", data_out);
    end
    if(frame_error) begin
        $display("帧错误！（帧尾不匹配/接收超时）");
    end
end

endmodule
