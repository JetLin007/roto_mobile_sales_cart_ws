# 数字量 IO / 门锁模块状态（driver_gpio → /gpio/status）
# 模块：汇控电子 HK-8DO-8DI（RS485 Modbus RTU，/dev/cart_485_port7，38400 8N1，从站 1）
ProtocolHeader header
bool online                  # Modbus 链路是否正常（false=串口未打开/连续事务失败）
uint16 output_mask           # 继电器输出位图：bit0=通道1（1=吸合/开锁中）
uint16 input_mask            # DI 输入位图：bit0=通道1（1=触发）
string[] channel_modules     # 通道→逻辑模块 ID（索引 0=通道1，空串=未映射）
