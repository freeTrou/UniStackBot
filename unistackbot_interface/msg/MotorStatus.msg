# MotorStatus.msg - 电机状态反馈

bool[] enable                        # 电机使能状态
uint16[] ctl_status                  # 电机控制状态（0x0=获取数据 0x1=复位 0x3=PD/MIT 0x5=ADRC 0x6=速度PI 0x7E=灾难性故障）
uint32[] error_code                  # 电机故障位掩码：bit0=不安全启动 bit1=控制模式无效 bit2=过压 bit3=欠压 bit4=过速 bit5=过温 bit6=过流 bit7=未标定；低8位全为1表示电机掉线
int8[] temp                          # 电机温度数组（单位：℃）
uint64 communication_consecutive_timeout_count  # 全局连续通信超时请求数
uint64 communication_total_timeout_count        # 全局累计通信超时请求数
