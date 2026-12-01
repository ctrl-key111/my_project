//
// Created by DQJ on 2026/12/01.
//
/**
 * @file    pid.h
 * @brief   位置式 PID：给定斜坡 / 测量滤波 / 死区 / 微分先行 / 积分分离 / 抗饱和 / 输出限幅限速
 *
 * 本模块是纯算法，只依赖 <stdint.h>，不碰任何 HAL 外设：
 * 输入 ref / fdb，输出一个 float 控制量，可以在 PC 上单独编译测试。
 * 每个实例各自带一份状态，可以同时跑电流环、速度环、位置环，互不影响。
 *
 * ============================ 三处需要先知道的约定 ============================
 * 1. 可关闭参数：凡是"限幅 / 滤波 / 门控"性质的 float，**<= 0 表示关闭**。
 *    参与运算时先归一成有效值（例如 deadband_fwd <= 0 就当 0），不要直接拿原字段算。
 * 2. 两端限幅类参数（out_min/out_max、integral_min/integral_max、fdb_min/fdb_max）：
 *    **两端同时为 0** 表示取默认值或不检查。
 * 3. 权重 sp_weight_p / sp_weight_d **不适用上面两条，必须显式填写**：
 *    它们是连续权重，0.0f 本身就是合法值（c = 0 即微分先行）。零初始化时 b = 0
 *    会让 P 项只响应测量值、不响应给定，这是最容易踩的坑。
 *
 * ============================ 使用示例 ============================
 *   #include "pid.h"
 *
 *   static pid_ctrl_t s_speed_pid;
 *
 *   const pid_cfg_t speed_cfg =
 *   {
 *       .kp              = 4.0f,
 *       .ki              = 12.0f,
 *       .kd              = 0.0f,
 *       .dt_s            = 0.001f,          //1kHz 控制周期
 *       .sp_weight_p     = 1.0f,            //P 项传统加权
 *       .sp_weight_d     = 0.0f,            //微分先行：D 只作用在测量值上
 *       .dead_zone       = 2.0f,
 *       .i_sep_threshold = 500.0f,          //大偏差时只跑 PD
 *       .d_filter_tf_s   = 0.005f,
 *       .integral_min    = -3000.0f,
 *       .integral_max    =  3000.0f,
 *       .anti_windup     = PID_AW_BACKCALC,
 *       .back_calc_gain  = 0.5f,
 *       .out_min         = -10000.0f,
 *       .out_max         =  10000.0f,
 *   };
 *
 *   if (PID_Init(&s_speed_pid, &speed_cfg) != PID_OK) { Error_Handler(); }
 *
 *   //1kHz 定时器中断里
 *   void Motor_Control(void)
 *   {
 *       float u = PID_Calc(&s_speed_pid, target_rpm, now_rpm);
 *
 *       if (PID_GetLastStatus(&s_speed_pid) >= PID_BAD_FLOAT)
 *       {
 *           (void)PID_Enable(&s_speed_pid, 0U);   //冻结，积分不再跑
 *           u = 0.0f;                             //按执行器要求给安全值
 *       }
 *       ...
 *   }
 *
 *   手动切自动（顺序不能反：先 Enable 再 BumplessTransfer）：
 *   (void)PID_Enable(&s_speed_pid, 1U);
 *   (void)PID_BumplessTransfer(&s_speed_pid, target_rpm, now_rpm, manual_u);
 *
 * ============================ 注意事项 ============================
 * 1. PID_Calc / PID_CalcDt 内部要读改写状态，**不是线程安全的**。
 *    同一个实例只在一个上下文里调用；如果在中断里调，就不要在主循环里再调一次。
 * 2. 输入异常（NaN / 超量程 / 跳变 / 外部置无效）时模块**保持上一次输出**并置状态码。
 *    这只是一种可选策略，不是普遍安全策略：位置保持、需要立即停机的场合必须由调用方
 *    查 PID_GetLastStatus 后自己给安全输出，模块不内置故障输出值。
 * 3. PID_GetLastStatus 返回但不**清零**（与 WS2812_GetLastError 的"读完清零"不同），
 *    因为这里的状态需要持续可观测。
 * 4. 本模块不使用 <math.h>：工程链接脚本把 libm.a 整个 /DISCARD/ 掉了，
 *    NaN 判定改用 IEEE754 自比较 v != v，绝对值用三元式，行为在固件侧与 PC 侧一致。
 */

#ifndef DMC02_MYTEST_PID_H
#define DMC02_MYTEST_PID_H

#include <stdint.h>

//================== 默认值(cfg 里填 0 表示用这里的值) ==================
#define PID_DEFAULT_DT_S          0.01f      //默认控制周期 10ms
#define PID_DEFAULT_OUT_LIMIT     1000.0f    //默认输出限幅 ±1000
#define PID_DEFAULT_I_LIMIT       500.0f     //默认积分项限幅 ±500

//================== 状态码 ==================
typedef enum
{
    PID_OK = 0,          //成功
    PID_PARAM_ERROR,     //参数错误(空指针 / 上下限反了 / 周期不为正 / 枚举非法)
    PID_NOT_INIT,        //没调 PID_Init
    PID_DISABLED,        //PID_Enable(pid, 0) 之后调用 Calc，状态被冻结
    PID_SATURATED,       //输出顶到限幅或斜率，不是错误，供上层判断
    PID_BAD_FLOAT,       //ref / fdb 是 NaN 或 Inf，或第 9 步合成 / 第 12 步重算的中间值溢出；
                         //本次保持上一次输出，控制状态一律不提交
                         //(dt 非法不报错，见实现里第 0 步)
    PID_BAD_FDB          //测量值超范围 / 单拍跳变过大 / 被外部置为无效
} pid_status_t;

//================== 抗饱和策略(零初始化 = CLAMP) ==================
typedef enum
{
    PID_AW_CLAMP = 0,    //默认。条件积分：被限幅/限速且积分仍向同向推时，本拍回滚积分
    PID_AW_NONE,         //不处理，积分照常累加
    PID_AW_BACKCALC      //反计算回退：I += Kb·(实际命令 − 原始输出)·dt
} pid_anti_windup_t;

//================== 初始化配置 ==================
typedef struct
{
    /*---- 增益(三者都允许负值 = 反作用，只要求有限；反作用时三者应同号) ----*/
    float kp;                   //比例增益
    float ki;                   //积分增益(1/s)
    float kd;                   //微分增益(s)

    /*---- 采样 ----*/
    float dt_s;                 //标称周期(s)；0 表示用 PID_DEFAULT_DT_S，负数报错

    /*---- 给定值处理 ----*/
    float sp_ramp_rate;         //给定斜坡(单位/s)；<= 0 表示不启用
    float sp_weight_p;          //P 项给定权重 b：1.0 传统，0.0 时 P 只响应测量值
                                //**必须显式填写**：0 也是合法值
    float sp_weight_d;          //D 项给定权重 c：0.0 即微分先行，1.0 传统
                                //**必须显式填写**：留 0 就是"微分先行"，不是"用默认 1.0"

    /*---- 测量值处理 ----*/
    float meas_filter_tf_s;     //测量一阶低通 Tf(s)；<= 0 表示不滤波
    float fdb_min;              //测量有效下限；与 fdb_max 同时为 0 表示不检查
    float fdb_max;              //测量有效上限
    float fdb_jump_limit;       //单拍最大变化量；<= 0 表示不检查

    /*---- 误差处理 ----*/
    float dead_zone;            //P/I 死区：|e| 小于它时 P 项整体置 0、积分停止累加；<= 0 关闭
    float d_disable_zone;       //D 死区：|e| 小于它时停止输入新的微分(d_raw 置 0)；<= 0 关闭
                                //滤波开启时 d_term 按 Tf 衰减而非立即归零
                                //想要"整环死区"就把 d_disable_zone 也设成 dead_zone
    float i_sep_threshold;      //积分分离阈值：|e| 大于它时不积分；<= 0 表示不分离

    /*---- 微分滤波 ----*/
    float d_filter_tf_s;        //微分一阶低通 Tf(s)；<= 0 表示不滤波

    /*---- 积分与抗饱和 ----*/
    float integral_min;         //积分项限幅下限；与 integral_max 同时为 0 时用默认
    float integral_max;         //积分项限幅上限
    pid_anti_windup_t anti_windup;
    float back_calc_gain;       //反算系数 Kb；<= 0 时反算不产生效果

    /*---- 输出处理 ----*/
    float out_min;              //输出下限；与 out_max 同时为 0 时用默认 ±1000
    float out_max;              //输出上限
    float out_bias;             //固定偏置(重力 / 静摩擦)
    float deadband_fwd;         //正向机械死区补偿量；<= 0 表示不补偿
    float deadband_rev;         //反向机械死区补偿量；<= 0 表示不补偿
    float slew_rate_per_s;      //输出斜率限制(输出单位/秒)；<= 0 表示不启用
} pid_cfg_t;

//================== 实例对象(上层只读，不要直接改) ==================
typedef struct pid_ctrl pid_ctrl_t;

struct pid_ctrl
{
    /*---- Init 时填写(配置副本；运行期改参请用 PID_SetXxx) ----*/
    float kp, ki, kd;
    float dt_s;
    float sp_ramp_rate;
    float sp_weight_p, sp_weight_d;
    float meas_filter_tf_s;
    float fdb_min, fdb_max;
    float fdb_jump_limit;
    float dead_zone, d_disable_zone, i_sep_threshold;
    float d_filter_tf_s;
    float integral_min, integral_max;
    pid_anti_windup_t anti_windup;
    float back_calc_gain;
    float out_min, out_max;
    float out_bias, deadband_fwd, deadband_rev;
    float slew_rate_per_s;

    /*---- 运行状态(中断里会改写，所以加 volatile) ----*/
    volatile float    ref;          //本拍原始给定
    volatile float    sp;           //同步/斜坡处理后的给定
    volatile float    fdb;          //本拍原始测量
    volatile float    pv;           //低通处理后的测量
    volatile float    err_raw;      //sp - pv，死区前
    volatile float    err_ctrl;     //经死区处理的控制误差，P 与 I 使用
    volatile float    sp_last;      //上一拍给定(斜坡与 Δsp 用)
    volatile float    pv_last;      //上一拍滤波测量(Δpv 用)
    volatile float    fdb_last;     //上一拍**原始**测量，跳变检测专用
    volatile float    integral;     //积分项(已乘 ki，单位=输出量)
    volatile float    d_raw;        //滤波前微分
    volatile float    p_term;
    volatile float    i_term;
    volatile float    d_term;
    volatile float    out;          //本拍最终输出
    volatile float    out_last;     //上一拍最终输出
    volatile float    slew_last;    //上一拍限速后的命令(斜率基准，不含死区补偿)

    volatile uint8_t  initialized;
    volatile uint8_t  primed;       //0 = 下一次 Calc 需要重新同步历史
    volatile uint8_t  enabled;      //1 运行，0 冻结
    volatile uint8_t  slew_limited; //1 = 上一拍被斜率限制卡住
    volatile uint8_t  sat_final;    //1 = 上一拍最终输出被硬限幅(含补偿后越界)
    volatile uint8_t  input_valid;  //外部置位(PID_SetInputValid)
    volatile int8_t   sat_dir;      //-1/0/+1，u_raw 相对硬限幅的方向，仅观测用
    volatile pid_status_t last_status;
    volatile uint32_t calc_count;
    volatile uint32_t bad_count;    //输入被拒次数
};

//================== 对外函数 ==================
pid_status_t PID_Init(pid_ctrl_t *pid, const pid_cfg_t *cfg);
pid_status_t PID_Reset(pid_ctrl_t *pid);
pid_status_t PID_Enable(pid_ctrl_t *pid, uint8_t en);
float        PID_Calc(pid_ctrl_t *pid, float ref, float fdb);
float        PID_CalcDt(pid_ctrl_t *pid, float ref, float fdb, float dt_s);
pid_status_t PID_SetTunings(pid_ctrl_t *pid, float kp, float ki, float kd);
pid_status_t PID_SetLimit(pid_ctrl_t *pid, float out_min, float out_max);
pid_status_t PID_SetSlew(pid_ctrl_t *pid, float slew_rate_per_s);
pid_status_t PID_SetInputValid(pid_ctrl_t *pid, uint8_t valid);
pid_status_t PID_BumplessTransfer(pid_ctrl_t *pid, float ref, float fdb, float manual_out);
pid_status_t PID_GetLastStatus(const pid_ctrl_t *pid);

#endif //DMC02_MYTEST_PID_H
