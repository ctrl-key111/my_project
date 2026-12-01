//
// Created by DQJ on 2026/11/25.
//


/**
 * @file    bmi088_app.c
 * @brief   BMI088 应用层实现(引脚 / SPI 编号全部来自 bmi088_app_cfg_t)
 *
 * 总线时序(全部走 bsp_spi，阻塞等 DMA 完成)：
 *   读：CS 拉低 -> Transmit(地址 1 字节) -> Receive(len 字节) -> CS 拉高
 *   写：CS 拉低 -> Transmit(地址 + 数据)                   -> CS 拉高
 * H7 的 HAL_SPI_Receive_DMA 会临时切成"只收"模式，主机照常出时钟。
 * 加速度计的 dummy 字节由底层 bmi088.c 处理。
 */
#include "bmi088_app.h"
#include "User/middlewares/devices/BMI088/bmi088.h"
#include "Plotter/VOFA+/vofa+.h"
#include "stm32h7xx_hal.h"
#include <string.h>

//================== 常量(与引脚无关) ==================
#define BMI088_DEFAULT_BAUD_HZ      6000000UL
#define BMI088_DEFAULT_TIMEOUT_MS   10U
#define BMI088_SPI_BAUD_MAX         10000000UL   //BMI088 SPI 上限

#define BMI088_ID_ACCEL             0U           //与 s_imu.accel_id 一致
#define BMI088_ID_GYRO              1U           //与 s_imu.gyro_id  一致

#define BMI088_SPI_MAX_LEN          17U          //底层最多读 16 字节 + 加速度计 1 个 dummy

//cs_init=1 时，CS 落在 PA0_C/PA1_C/PC2_C/PC3_C 上自动闭合模拟开关；不想要就定义成 0
#ifndef BMI088_APP_AUTO_ANALOG_SWITCH
#define BMI088_APP_AUTO_ANALOG_SWITCH   1U
#endif

//GPIOA~GPIOK：地址间隔 0x400，对应 RCC->AHB4ENR 的 bit0~bit10
#define GPIO_PORT_STEP      0x400UL
#define GPIO_PORT_MAX_IDX   10UL

//MODER 每个引脚 2 位
#define GPIO_MODE_BITS_OUT  1UL
#define GPIO_MODE_BITS_AF   2UL

//================== 内部状态 ==================
typedef struct
{
    GPIO_TypeDef *port;
    uint16_t      pin;
} cs_pin_t;

static struct bmi088_dev  s_imu;
static bsp_spi_t         *s_spi       = NULL;
static cs_pin_t           s_cs[2];               //[0] 加速度计，[1] 陀螺仪
static bmi088_app_data_t  s_data;
static uint8_t            s_ready     = 0U;
static uint8_t            s_has_data  = 0U;
static int8_t             s_last_err  = BMI088_APP_OK;
static uint32_t           s_err_count = 0U;

static int8_t app_fail(int8_t err)
{
    s_last_err = err;
    s_err_count++;
    return err;
}

//================== GPIO 通用辅助(不认识具体引脚) ==================
//端口地址是否是 GPIOA~GPIOK 之一
static uint8_t gpio_port_valid(const GPIO_TypeDef *port)
{
    uint32_t a = (uint32_t)port;

    if ((port == NULL) || (a < GPIOA_BASE))
    {
        return 0U;
    }
    a -= GPIOA_BASE;
    return (((a % GPIO_PORT_STEP) == 0UL) && ((a / GPIO_PORT_STEP) <= GPIO_PORT_MAX_IDX)) ? 1U : 0U;
}

//pin 必须恰好是一个 GPIO_PIN_x
static uint8_t gpio_pin_single(uint16_t pin)
{
    return ((pin != 0U) && ((pin & (uint16_t)(pin - 1U)) == 0U)) ? 1U : 0U;
}

static uint32_t gpio_pin_pos(uint16_t pin)
{
    uint32_t pos = 0U;

    while (((uint32_t)pin >> pos) > 1UL)
    {
        pos++;
    }
    return pos;
}

//按端口地址算出 RCC 位，打开时钟
static void gpio_clk_enable(GPIO_TypeDef *port)
{
    uint32_t idx = ((uint32_t)port - GPIOA_BASE) / GPIO_PORT_STEP;

    SET_BIT(RCC->AHB4ENR, (1UL << idx));
    (void)READ_BIT(RCC->AHB4ENR, (1UL << idx));   //等时钟生效
}

//_C 引脚(带模拟开关)当数字脚用时要闭合开关
static void gpio_analog_switch_close(GPIO_TypeDef *port, uint16_t pin)
{
#if BMI088_APP_AUTO_ANALOG_SWITCH
    __HAL_RCC_SYSCFG_CLK_ENABLE();
#if defined(SYSCFG_SWITCH_PA0)
    if ((port == GPIOA) && (pin == GPIO_PIN_0)) { HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PA0, SYSCFG_SWITCH_PA0_CLOSE); }
#endif
#if defined(SYSCFG_SWITCH_PA1)
    if ((port == GPIOA) && (pin == GPIO_PIN_1)) { HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PA1, SYSCFG_SWITCH_PA1_CLOSE); }
#endif
#if defined(SYSCFG_SWITCH_PC2)
    if ((port == GPIOC) && (pin == GPIO_PIN_2)) { HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC2, SYSCFG_SWITCH_PC2_CLOSE); }
#endif
#if defined(SYSCFG_SWITCH_PC3)
    if ((port == GPIOC) && (pin == GPIO_PIN_3)) { HAL_SYSCFG_AnalogSwitchConfig(SYSCFG_SWITCH_PC3, SYSCFG_SWITCH_PC3_CLOSE); }
#endif
#else
    (void)port;
    (void)pin;
#endif
}

//================== 片选 ==================
static void bmi088_cs(uint8_t id, GPIO_PinState st)
{
    const cs_pin_t *cs = &s_cs[(id == BMI088_ID_ACCEL) ? 0U : 1U];

    HAL_GPIO_WritePin(cs->port, cs->pin, st);
}

//检查并准备一个 CS 引脚；结束时 CS 为高电平
static int8_t bmi088_cs_setup(const cs_pin_t *cs, uint8_t do_init)
{
    GPIO_InitTypeDef gpio = {0};
    uint32_t pos  = gpio_pin_pos(cs->pin);
    uint32_t mode;

    gpio_clk_enable(cs->port);      //不开时钟 MODER 读不到

    //1. 已经是复用功能：说明被 SPI/UART 等占着，不能拿来当 CS
    mode = (cs->port->MODER >> (pos * 2U)) & 0x3UL;
    if (mode == GPIO_MODE_BITS_AF)
    {
        return BMI088_APP_E_CS_PIN;
    }

    //2. 先写输出锁存器为 1，再(必要时)切成输出，避免瞬间拉低
    HAL_GPIO_WritePin(cs->port, cs->pin, GPIO_PIN_SET);

    if (do_init != 0U)
    {
        gpio_analog_switch_close(cs->port, cs->pin);

        gpio.Pin   = cs->pin;
        gpio.Mode  = GPIO_MODE_OUTPUT_PP;
        gpio.Pull  = GPIO_PULLUP;
        gpio.Speed = GPIO_SPEED_FREQ_MEDIUM;
        HAL_GPIO_Init(cs->port, &gpio);
    }
    else if (mode != GPIO_MODE_BITS_OUT)
    {
        return BMI088_APP_E_CS_PIN;   //说好 CubeMX 配好了，实际却不是输出
    }

    return BMI088_APP_OK;
}

//================== 微秒延时(DWT) ==================
static void bmi088_dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
#if defined(__CORTEX_M) && (__CORTEX_M == 7U)
    DWT->LAR = 0xC5ACCE55UL;     //M7 的 DWT 有软件锁，不解锁时脱离调试器 CYCCNT 可能不走
#endif
    DWT->CYCCNT = 0U;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

static void bmi088_delay_us(uint32_t us)
{
    uint32_t start = DWT->CYCCNT;
    uint32_t ticks = us * (SystemCoreClock / 1000000UL);

    while ((DWT->CYCCNT - start) < ticks) { }
}

//================== SPI 传输(只调 bsp_spi) ==================
//等本次 DMA 结束：超时由 Poll 自动中止；结束后 Poll 返回 last_status
static bsp_spi_status_t bmi088_spi_wait(void)
{
    bsp_spi_status_t st;

    do
    {
        st = BSP_SPI_Poll(s_spi);
    } while (st == BSP_SPI_BUSY);

    return st;
}

static int8_t bmi088_spi_tx(const uint8_t *data, uint16_t len)
{
    if (BSP_SPI_Transmit(s_spi, data, len) != BSP_SPI_OK)
    {
        return -1;
    }
    return (bmi088_spi_wait() == BSP_SPI_OK) ? 0 : -1;
}

static int8_t bmi088_spi_rx(uint8_t *data, uint16_t len)
{
    if (BSP_SPI_Receive(s_spi, data, len) != BSP_SPI_OK)
    {
        return -1;
    }
    return (bmi088_spi_wait() == BSP_SPI_OK) ? 0 : -1;
}

//================== 给 bmi088 驱动的回调 ==================
static int8_t bmi088_spi_read(uint8_t id, uint8_t reg, uint8_t *data, uint16_t len)
{
    int8_t r;

    if ((s_spi == NULL) || (data == NULL) || (len == 0U) || (len > BMI088_SPI_MAX_LEN))
    {
        return -1;
    }

    bmi088_cs(id, GPIO_PIN_RESET);
    r = bmi088_spi_tx(&reg, 1U);          //1. 地址
    if (r == 0)
    {
        r = bmi088_spi_rx(data, len);     //2. 数据
    }
    bmi088_cs(id, GPIO_PIN_SET);

    return r;
}

static int8_t bmi088_spi_write(uint8_t id, uint8_t reg, const uint8_t *data, uint16_t len)
{
    uint8_t buf[BMI088_SPI_MAX_LEN + 1U];
    int8_t  r;

    if ((s_spi == NULL) || (data == NULL) || (len == 0U) || (len > BMI088_SPI_MAX_LEN))
    {
        return -1;
    }

    buf[0] = reg;
    memcpy(&buf[1], data, len);

    bmi088_cs(id, GPIO_PIN_RESET);
    r = bmi088_spi_tx(buf, (uint16_t)(len + 1U));
    bmi088_cs(id, GPIO_PIN_SET);

    return r;
}

//================== 对外接口 ==================
int8_t BMI088_App_Init(const bmi088_app_cfg_t *cfg)
{
    bsp_spi_cfg_t      spi_cfg;
    SPI_HandleTypeDef *h;
    int8_t             rslt;

    s_ready    = 0U;
    s_has_data = 0U;
    s_spi      = NULL;
    memset(&s_data, 0, sizeof(s_data));

    //1. 参数检查
    if ((cfg == NULL) ||
        (gpio_port_valid((GPIO_TypeDef *)cfg->cs_accel_port) == 0U) ||
        (gpio_port_valid((GPIO_TypeDef *)cfg->cs_gyro_port)  == 0U) ||
        (gpio_pin_single(cfg->cs_accel_pin) == 0U) ||
        (gpio_pin_single(cfg->cs_gyro_pin)  == 0U) ||
        ((cfg->cs_accel_port == cfg->cs_gyro_port) && (cfg->cs_accel_pin == cfg->cs_gyro_pin)))
    {
        return app_fail(BMI088_APP_E_PARAM);
    }

    s_cs[0].port = (GPIO_TypeDef *)cfg->cs_accel_port;
    s_cs[0].pin  = cfg->cs_accel_pin;
    s_cs[1].port = (GPIO_TypeDef *)cfg->cs_gyro_port;
    s_cs[1].pin  = cfg->cs_gyro_pin;

    //2. 取 SPI 设备
    s_spi = BSP_SPI_Get(cfg->spi_id);
    if ((s_spi == NULL) || (s_spi->handle == NULL))
    {
        s_spi = NULL;
        return app_fail(BMI088_APP_E_SPI_GET);
    }

    //3. 延时和片选
    bmi088_dwt_init();
    rslt = bmi088_cs_setup(&s_cs[0], cfg->cs_init);
    if (rslt == BMI088_APP_OK)
    {
        rslt = bmi088_cs_setup(&s_cs[1], cfg->cs_init);
    }
    if (rslt != BMI088_APP_OK)
    {
        s_spi = NULL;
        return app_fail(rslt);
    }

    //4. bsp_spi 初始化 + 检查
    spi_cfg.baudrate_hz = (cfg->baudrate_hz != 0U) ? cfg->baudrate_hz : BMI088_DEFAULT_BAUD_HZ;
    spi_cfg.timeout_ms  = (cfg->timeout_ms  != 0U) ? cfg->timeout_ms  : BMI088_DEFAULT_TIMEOUT_MS;
    spi_cfg.callback    = NULL;          //阻塞等待，用不到回调
    spi_cfg.user_arg    = NULL;

    if (BSP_SPI_Init(s_spi, &spi_cfg) != BSP_SPI_OK)
    {
        return app_fail(BMI088_APP_E_SPI_INIT);
    }
    if (s_spi->baudrate_hz > BMI088_SPI_BAUD_MAX)
    {
        return app_fail(BMI088_APP_E_SPI_BAUD);
    }
    h = (SPI_HandleTypeDef *)s_spi->handle;
    if ((h->hdmatx == NULL) || (h->hdmarx == NULL))   //BSP_SPI_Init 只查了 TX
    {
        return app_fail(BMI088_APP_E_SPI_DMA);
    }

    //5. 底层驱动
    memset(&s_imu, 0, sizeof(s_imu));
    s_imu.intf     = BMI088_SPI;
    s_imu.accel_id = BMI088_ID_ACCEL;
    s_imu.gyro_id  = BMI088_ID_GYRO;
    s_imu.read     = bmi088_spi_read;
    s_imu.write    = bmi088_spi_write;
    s_imu.delay_us = bmi088_delay_us;

    rslt = bmi088_init(&s_imu);       //默认 100Hz/±6g、400Hz/±500dps
    if (rslt != BMI088_OK)
    {
        return app_fail(rslt);        //-3：多半是两个 CS 填反 / SPI 模式不对
    }

    s_last_err = BMI088_APP_OK;
    s_ready    = 1U;
    return BMI088_APP_OK;
}

const bmi088_app_data_t *BMI088_App_Read(void)
{
    struct bmi088_data d;
    int8_t rslt;

    if (s_ready == 0U)
    {
        (void)app_fail(BMI088_APP_E_NOT_INIT);
        return NULL;
    }

    rslt = bmi088_read_all(&s_imu, &d);
    if (rslt != BMI088_OK)
    {
        (void)app_fail(rslt);
        return NULL;
    }

    s_data.accel_x = d.accel_ms2.x;
    s_data.accel_y = d.accel_ms2.y;
    s_data.accel_z = d.accel_ms2.z;
    s_data.gyro_x  = d.gyro_dps.x;
    s_data.gyro_y  = d.gyro_dps.y;
    s_data.gyro_z  = d.gyro_dps.z;
    s_data.time_s  = d.sensor_time_s;

    s_data.temp_valid = d.temperature_valid;
    if (d.temperature_valid != 0U)    //无效时保留上一次
    {
        s_data.temp_c = d.temperature_c;
    }

    s_data.accel_new = ((d.accel_status & BMI088_ACCEL_DRDY_MSK) != 0U) ? 1U : 0U;
    s_data.fault     = ((d.err.fatal_err != 0U) || (d.err.err_code != 0U)) ? 1U : 0U;
    s_data.seq++;

    s_has_data = 1U;
    return &s_data;
}

const bmi088_app_data_t *BMI088_App_GetData(void)
{
    return (s_has_data != 0U) ? &s_data : NULL;
}

int8_t BMI088_App_GetLastError(void)
{
    int8_t e = s_last_err;

    s_last_err = BMI088_APP_OK;
    return e;
}

uint32_t BMI088_App_GetErrCount(void)
{
    return s_err_count;
}

bsp_art_status_t BMI088_App_Print(void)
{
    float ch[BMI088_APP_VOFA_CH];

    if (s_has_data == 0U)
    {
        return BSP_USART_ERR_NOT_INIT;
    }

    ch[0] = s_data.accel_x;
    ch[1] = s_data.accel_y;
    ch[2] = s_data.accel_z;
    ch[3] = s_data.gyro_x;
    ch[4] = s_data.gyro_y;
    ch[5] = s_data.gyro_z;
#if (BMI088_APP_VOFA_CH >= 7U)
    ch[6] = s_data.temp_c;
#endif

    return VOFA_Send(ch, (uint16_t)BMI088_APP_VOFA_CH);
}