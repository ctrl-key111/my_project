//
// VOFA+ JustFloat 发送模块实现
//

#include "vofa+.h"
#include <string.h>
#include "User/BSP(Driver)/bsp_ART/bsp_art.h"

// JustFloat 帧尾：0x7F800000（float 正无穷），小端字节序为 00 00 80 7F
static const uint8_t s_justfloat_tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};

bsp_art_status_t VOFA_Send(const float *data, uint16_t num)
{
    bsp_art_t        *dev = BSP_ART_Get(VOFA_UART_ID);
    bsp_art_status_t  st;
    uint8_t          *buf;
    uint16_t          i;
    uint16_t          len = 0U;
    uint32_t          bits;

    // 1. 参数检查
    if ((dev == NULL) || (data == NULL) || (num == 0U) || (num > VOFA_MAX_CHANNEL))
    {
        return BSP_USART_ERR_PARAM;
    }

    // 2. 首次调用时自动初始化；若在 main 里已经 BSP_ART_Init 过，这里会直接跳过
    if (dev->initialized == 0U)
    {
        const bsp_art_cfg_t cfg = { .timeout_ms = 0U, .callback = NULL, .user_arg = NULL };
        st = BSP_ART_Init(dev, &cfg);
        if (st != BSP_USART_OK)
        {
            return st;
        }
    }

    // 3. 上一帧还在 DMA 发送中就先别写缓冲区，避免破坏在途数据
    if (BSP_ART_IsBusy(dev) != 0U)
    {
        return BSP_USART_ERR_BUSY;
    }

    // 4. 零拷贝：直接往驱动自己的 DMA 发送缓冲里打包
    buf = BSP_ART_GetTxBuf(dev);
    if (buf == NULL)
    {
        return BSP_USART_ERR_PARAM;
    }

    for (i = 0U; i < num; i++)
    {
        // 用 memcpy 取出浮点的原始位模式，避免 strict-aliasing
        memcpy(&bits, &data[i], sizeof(bits));
        buf[len++] = (uint8_t)( bits        & 0xFFU);
        buf[len++] = (uint8_t)((bits >>  8) & 0xFFU);
        buf[len++] = (uint8_t)((bits >> 16) & 0xFFU);
        buf[len++] = (uint8_t)((bits >> 24) & 0xFFU);
    }

    // 5. 追加帧尾
    memcpy(&buf[len], s_justfloat_tail, sizeof(s_justfloat_tail));
    len += (uint16_t)sizeof(s_justfloat_tail);

    // 6. 交给串口驱动发送
    return BSP_ART_Transmit(dev, buf, len);
}
