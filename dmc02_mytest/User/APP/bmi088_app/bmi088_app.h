//
// Created by DQJ on 2026/11/25.
//
//
// Created by DQJ on 2026/11/25.
//
/**
 * @file    bmi088_app.h
 * @brief   BMI088 应用层：bsp_spi 读物理量 -> 结构体 -> VOFA+ 打印
 *
 * 引脚、SPI 编号都不在本模块里写死，由 BMI088_App_Init 的配置结构体传入。
 * 推荐在 CubeMX 里把两个 CS 配成 GPIO_Output(初始电平 High)并起用户标签，
 * 然后直接用 main.h 里生成的 xxx_GPIO_Port / xxx_Pin：
 *
 *   const bmi088_app_cfg_t imu_cfg =
 *   {
 *       .spi_id        = BSP_SPI_2,
 *       .baudrate_hz   = 0U,                    //0：默认 6MHz
 *       .timeout_ms    = 0U,                    //0：默认 10ms
 *       .cs_accel_port = ACC_CS_GPIO_Port,      //CubeMX 用户标签
 *       .cs_accel_pin  = ACC_CS_Pin,
 *       .cs_gyro_port  = GYRO_CS_GPIO_Port,
 *       .cs_gyro_pin   = GYRO_CS_Pin,
 *       .cs_init       = 0U,                    //0：CubeMX 已配好；1：由本模块配置成推挽输出
 *   };
 *   if (BMI088_App_Init(&imu_cfg) != BMI088_APP_OK) { //看 BMI088_App_GetLastError() }
 *   while (1)
 *   {
 *       if (BMI088_App_Read() != NULL) { (void)BMI088_App_Print(); }
 *       HAL_Delay(5);
 *   }
 *
 * 注意：Read 内部要等 DMA 完成中断，不能在中断里或关中断时调用。
 */
#ifndef DMC02_MYTEST_BMI088_APP_H
#define DMC02_MYTEST_BMI088_APP_H

#include <stdint.h>
#include "bsp_spi.h"          //bsp_spi_id_t
#include "bsp_art.h"          //bsp_art_status_t

//================== 返回码 ==================
//0 ~ -5 与底层 bmi088.h 的 BMI088_OK / BMI088_E_xxx 相同，原样透传
#define BMI088_APP_OK            0
#define BMI088_APP_E_SPI_GET   (-10)   //SPI 编号无效，或 bsp_spi.h 里没使能
#define BMI088_APP_E_SPI_INIT  (-11)   //BSP_SPI_Init 失败(MX_SPIx_Init 没调 / 时钟 / SRAM1 段)
#define BMI088_APP_E_SPI_DMA   (-12)   //CubeMX 没给该 SPI 配 TX 或 RX DMA
#define BMI088_APP_E_SPI_BAUD  (-13)   //实际分频后速率超过 BMI088 上限 10MHz
#define BMI088_APP_E_NOT_INIT  (-14)   //没调 BMI088_App_Init，或初始化失败
#define BMI088_APP_E_PARAM     (-15)   //cfg 为 NULL / 端口无效 / pin 不是单个引脚 / 两个 CS 相同
#define BMI088_APP_E_CS_PIN    (-16)   //CS 引脚被复用功能占用(例如填成了 SCK)，或 cs_init=0 时不是输出模式

//================== VOFA 通道数 ==================
//6：ax ay az gx gy gz；7：再加温度
#ifndef BMI088_APP_VOFA_CH
#define BMI088_APP_VOFA_CH   6U
#endif

//================== 初始化配置 ==================
//端口用 void*，头文件不依赖 HAL(与 bsp_spi.h 风格一致)；实际传 GPIOx 即可
typedef struct
{
    bsp_spi_id_t spi_id;          //BMI088 挂在哪路 SPI(必须是 bsp_spi 里已使能的)
    uint32_t     baudrate_hz;     //0：默认 6MHz；分频后超过 10MHz 会报错
    uint32_t     timeout_ms;      //0：默认 10ms
    void        *cs_accel_port;   //CSB1 加速度计，例如 GPIOC
    uint16_t     cs_accel_pin;    //例如 GPIO_PIN_0(必须是单个引脚)
    void        *cs_gyro_port;    //CSB2 陀螺仪
    uint16_t     cs_gyro_pin;
    uint8_t      cs_init;         //0：CubeMX 已配成输出，本模块只检查
                                  //1：本模块开时钟并配成推挽输出(PA0_C/PA1_C/PC2_C/PC3_C 会自动闭合模拟开关)
} bmi088_app_cfg_t;

//================== 一次读取的物理量 ==================
typedef struct
{
    float    accel_x;      //加速度(m/s^2)
    float    accel_y;
    float    accel_z;
    float    gyro_x;       //角速度(deg/s)
    float    gyro_y;
    float    gyro_z;
    float    temp_c;       //温度(°C)，本次无效时保留上一次的有效值
    float    time_s;       //Sensor time(s)，655.36s 回绕
    uint8_t  temp_valid;   //1：本次温度有效
    uint8_t  accel_new;    //1：本次是新的加速度数据(0x03.bit7 DRDY)
    uint8_t  fault;        //1：加速度计 0x02 报致命错误或配置错误
    uint32_t seq;          //成功读取的次数
} bmi088_app_data_t;

//================== 对外函数 ==================
//初始化：参数检查 + DWT + CS + bsp_spi + bmi088_init，耗时约 220ms
//cfg 只在 Init 期间读取，之后可以释放
int8_t BMI088_App_Init(const bmi088_app_cfg_t *cfg);

//读一次；成功返回内部结构体指针，失败返回 NULL(原因看 BMI088_App_GetLastError)
const bmi088_app_data_t *BMI088_App_Read(void);

//取最近一次成功读到的数据(不访问总线)；从没成功过返回 NULL
const bmi088_app_data_t *BMI088_App_GetData(void);

//最近一次错误码，读完清零
int8_t   BMI088_App_GetLastError(void);
uint32_t BMI088_App_GetErrCount(void);

//用 VOFA_Send 把最近一次数据发出去；还没读成功过返回 BSP_USART_ERR_NOT_INIT
bsp_art_status_t BMI088_App_Print(void);

#endif //DMC02_MYTEST_BMI088_APP_H