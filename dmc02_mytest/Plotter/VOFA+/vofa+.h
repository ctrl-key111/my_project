//
// VOFA+ JustFloat 发送模块（基于 bsp_usart 驱动）
// 对外只有一个函数：VOFA_Send
//

#ifndef VOFA_H
#define VOFA_H

#include "bsp_art.h"
#include <stdint.h>

//================ 配置 ================
// 与 VOFA+ 通信使用哪个串口（默认 UART4，可改成工程里其它已使能的串口编号）
#ifndef VOFA_UART_ID
#define VOFA_UART_ID   BSP_UART7
#endif

// 单帧最多发送的通道数（超出会直接返回参数错误）
#ifndef VOFA_MAX_CHANNEL
#define VOFA_MAX_CHANNEL   8U
#endif

//================ 唯一对外函数 ================
// 把 num 个 float 打包成 JustFloat 帧（小端浮点数组 + 帧尾 00 00 80 7F）发送。
//   data : 待发送的浮点数组指针（用户自己的数据，本模块不产生任何数据）
//   num  : 通道个数，范围 1 ~ VOFA_MAX_CHANNEL
// 返回值 : BSP_USART_* 状态码，BSP_USART_OK 表示已交给 DMA 发送
bsp_art_status_t VOFA_Send(const float *data, uint16_t num);

#endif // VOFA_H
