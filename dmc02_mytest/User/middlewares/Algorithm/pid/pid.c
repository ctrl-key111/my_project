//
// Created by DQJ on 2026/12/01.
//

#include "pid.h"

#include <stddef.h>

//================== 内部工具函数 ==================
//限幅
static float pid_clamp(float v, float lo, float hi)
{
    if (v < lo) { return lo; }
    if (v > hi) { return hi; }
    return v;
}

//NaN / Inf 判定
//不用 <math.h>：链接脚本里 /DISCARD/ 把 libm.a 整个丢掉了，引用数学库符号不保证能链接上。
//NaN 的唯一特征是"与自己不相等"(IEEE754)，±Inf 用超大常数比较。
//注意：若编译开了 -ffast-math / -ffinite-math-only，编译器会把 v != v 折叠成 false，
//这时本函数对 NaN 失效，需先确认工具链选项。
static uint8_t pid_bad_float(float v)
{
    if (v != v)
    {
        return 1U;
    }
    return ((v > 3.40282347e38f) || (v < -3.40282347e38f)) ? 1U : 0U;
}

//绝对值(不调 fabsf)
static float pid_abs(float v)
{
    return (v < 0.0f) ? -v : v;
}

//================== 对外接口 ==================
pid_status_t PID_Init(pid_ctrl_t *pid, const pid_cfg_t *cfg)
{
    float out_min;
    float out_max;
    float i_min;
    float i_max;
    float dt;

    if ((pid == NULL) || (cfg == NULL))
    {
        return PID_PARAM_ERROR;
    }

    //1. 先查"输入形式"：25 个字段必须全部有限(NaN / ±Inf 一律拒)
    if ((pid_bad_float(cfg->kp)               != 0U) || (pid_bad_float(cfg->ki)               != 0U) ||
        (pid_bad_float(cfg->kd)               != 0U) || (pid_bad_float(cfg->dt_s)             != 0U) ||
        (pid_bad_float(cfg->sp_ramp_rate)     != 0U) || (pid_bad_float(cfg->sp_weight_p)      != 0U) ||
        (pid_bad_float(cfg->sp_weight_d)      != 0U) || (pid_bad_float(cfg->meas_filter_tf_s) != 0U) ||
        (pid_bad_float(cfg->fdb_min)          != 0U) || (pid_bad_float(cfg->fdb_max)          != 0U) ||
        (pid_bad_float(cfg->fdb_jump_limit)   != 0U) || (pid_bad_float(cfg->dead_zone)        != 0U) ||
        (pid_bad_float(cfg->d_disable_zone)   != 0U) || (pid_bad_float(cfg->i_sep_threshold)  != 0U) ||
        (pid_bad_float(cfg->d_filter_tf_s)    != 0U) || (pid_bad_float(cfg->integral_min)     != 0U) ||
        (pid_bad_float(cfg->integral_max)     != 0U) || (pid_bad_float(cfg->back_calc_gain)   != 0U) ||
        (pid_bad_float(cfg->out_min)          != 0U) || (pid_bad_float(cfg->out_max)          != 0U) ||
        (pid_bad_float(cfg->out_bias)         != 0U) || (pid_bad_float(cfg->deadband_fwd)     != 0U) ||
        (pid_bad_float(cfg->deadband_rev)     != 0U) || (pid_bad_float(cfg->slew_rate_per_s)  != 0U))
    {
        return PID_PARAM_ERROR;
    }

    //抗饱和枚举必须是三个合法值之一
    if ((cfg->anti_windup != PID_AW_CLAMP) &&
        (cfg->anti_windup != PID_AW_NONE) &&
        (cfg->anti_windup != PID_AW_BACKCALC))
    {
        return PID_PARAM_ERROR;
    }

    //2. 再替换默认值，并验证"生效后的值"
    //dt_s：0 用默认，负数非法；替换后必须仍为正(防止 PID_DEFAULT_DT_S 被改坏)
    if (cfg->dt_s < 0.0f)
    {
        return PID_PARAM_ERROR;
    }
    dt = (cfg->dt_s > 0.0f) ? cfg->dt_s : PID_DEFAULT_DT_S;
    if (dt <= 0.0f)
    {
        return PID_PARAM_ERROR;
    }

    //输出限幅：两端同时为 0 用默认，否则必须下限 < 上限
    if ((cfg->out_min == 0.0f) && (cfg->out_max == 0.0f))
    {
        out_min = -PID_DEFAULT_OUT_LIMIT;
        out_max =  PID_DEFAULT_OUT_LIMIT;
    }
    else if (cfg->out_min >= cfg->out_max)
    {
        return PID_PARAM_ERROR;
    }
    else
    {
        out_min = cfg->out_min;
        out_max = cfg->out_max;
    }

    //积分限幅：两端同时为 0 用默认，否则下限 <= 上限(允许相等 = 锁死积分)
    if ((cfg->integral_min == 0.0f) && (cfg->integral_max == 0.0f))
    {
        i_min = -PID_DEFAULT_I_LIMIT;
        i_max =  PID_DEFAULT_I_LIMIT;
    }
    else if (cfg->integral_min > cfg->integral_max)
    {
        return PID_PARAM_ERROR;
    }
    else
    {
        i_min = cfg->integral_min;
        i_max = cfg->integral_max;
    }

    //测量有效范围：两端同时为 0 表示不检查，否则必须下限 < 上限
    if (((cfg->fdb_min != 0.0f) || (cfg->fdb_max != 0.0f)) && (cfg->fdb_min >= cfg->fdb_max))
    {
        return PID_PARAM_ERROR;
    }

    //3. 保存配置副本
    pid->kp                = cfg->kp;
    pid->ki                = cfg->ki;
    pid->kd                = cfg->kd;
    pid->dt_s              = dt;
    pid->sp_ramp_rate      = cfg->sp_ramp_rate;
    pid->sp_weight_p       = cfg->sp_weight_p;
    pid->sp_weight_d       = cfg->sp_weight_d;
    pid->meas_filter_tf_s  = cfg->meas_filter_tf_s;
    pid->fdb_min           = cfg->fdb_min;
    pid->fdb_max           = cfg->fdb_max;
    pid->fdb_jump_limit    = cfg->fdb_jump_limit;
    pid->dead_zone         = cfg->dead_zone;
    pid->d_disable_zone    = cfg->d_disable_zone;
    pid->i_sep_threshold   = cfg->i_sep_threshold;
    pid->d_filter_tf_s     = cfg->d_filter_tf_s;
    pid->integral_min      = i_min;
    pid->integral_max      = i_max;
    pid->anti_windup       = cfg->anti_windup;
    pid->back_calc_gain    = cfg->back_calc_gain;
    pid->out_min           = out_min;
    pid->out_max           = out_max;
    pid->out_bias          = cfg->out_bias;
    pid->deadband_fwd      = cfg->deadband_fwd;
    pid->deadband_rev      = cfg->deadband_rev;
    pid->slew_rate_per_s   = cfg->slew_rate_per_s;

    //4. 先置三个标志，再调 Reset
    //Reset 要"保留" enabled / input_valid，也就是它必须读这两个字段；
    //若先 Reset 再置位，Reset 读到的是调用者那个对象里的旧值(static 对象恒为 0，
    //栈上对象甚至是随机值)。所以顺序固定为：先置标志，再 Reset。
    pid->initialized = 1U;
    pid->enabled     = 1U;
    pid->input_valid = 1U;
    (void)PID_Reset(pid);

    return PID_OK;
}

//复位：清控制状态，保留配置、enabled 与 input_valid
//注意：所有写到 pid 的字段除 enabled / input_valid 外都不读旧值，因此对刚分配的对象也安全
pid_status_t PID_Reset(pid_ctrl_t *pid)
{
    float zero_out;
    float zero_i;

    if (pid == NULL)
    {
        return PID_PARAM_ERROR;
    }

    //输出类状态清成"限幅内的零"：允许单极性 / 偏置限幅(out_min > 0 或 out_max < 0)时，
    //字面 0 会落在配置范围之外，复位后第一拍就是非法值
    zero_out = pid_clamp(0.0f, pid->out_min, pid->out_max);
    zero_i   = pid_clamp(0.0f, pid->integral_min, pid->integral_max);

    pid->ref          = 0.0f;
    pid->sp           = 0.0f;
    pid->fdb          = 0.0f;
    pid->pv           = 0.0f;
    pid->err_raw      = 0.0f;
    pid->err_ctrl     = 0.0f;
    pid->sp_last      = 0.0f;
    pid->pv_last      = 0.0f;
    pid->fdb_last     = 0.0f;
    pid->d_raw        = 0.0f;
    pid->p_term       = 0.0f;
    pid->d_term       = 0.0f;

    pid->integral     = zero_i;
    pid->i_term       = zero_i;
    pid->out          = zero_out;
    pid->out_last     = zero_out;
    pid->slew_last    = zero_out;

    pid->slew_limited = 0U;
    pid->sat_final    = 0U;
    pid->sat_dir      = 0;
    pid->primed       = 0U;
    pid->calc_count   = 0U;
    pid->bad_count    = 0U;
    pid->last_status  = PID_OK;

    return PID_OK;
}

//冻结 / 恢复
//en = 0：Calc 直接返回 out，不推进任何历史量、不积分
//en 由 0 变 1：置 primed = 0，下一拍重新同步历史
pid_status_t PID_Enable(pid_ctrl_t *pid, uint8_t en)
{
    if (pid == NULL)
    {
        return PID_PARAM_ERROR;
    }

    if (en != 0U)
    {
        if (pid->enabled == 0U)
        {
            pid->primed = 0U;      //重新启用：下一拍按"同步拍"处理
        }
        pid->enabled = 1U;
    }
    else
    {
        pid->enabled = 0U;
    }

    return PID_OK;
}

//用标称周期调用
//注意：不能先取 pid->dt_s 再调 PID_CalcDt —— 那样在 pid == NULL 时就已经解引用了
float PID_Calc(pid_ctrl_t *pid, float ref, float fdb)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    return PID_CalcDt(pid, ref, fdb, pid->dt_s);
}

/**
 * @brief 主运算：用调用者给的实测 dt(周期抖动补偿)
 *
 * 全函数遵守"暂存-提交"纪律：第 0~13 步只读 pid 的配置与上一拍状态，
 * 所有中间量放局部变量，一行都不写回实例；只有第 14 步一次性提交。
 * 唯一例外是早退路径里的 last_status 与 bad_count —— 它们本身就是诊断信息。
 * 这样"早退不留下半更新状态"是代码结构保证的，而不是靠纪律。
 */
float PID_CalcDt(pid_ctrl_t *pid, float ref_in, float fdb_in, float dt_in)
{
    /*---- 局部暂存：全程只用这些名字参与运算 ----*/
    float   fdb_local;
    float   pv_local;
    float   sp_local;
    float   err_raw;
    float   err_ctrl;
    float   d_raw_local;
    float   d_term_local;
    float   p_term_local;
    float   i_next;
    float   i_next_before;
    float   di;
    float   u_raw;
    float   u_lim;
    float   u_slew;
    float   u_cmd;
    float   out_local;
    float   base;
    float   d_max;
    float   step;
    float   a;
    float   a_d;
    float   kb;
    float   db_fwd;
    float   db_rev;
    float   dt;
    uint8_t in_dead;
    uint8_t is_sync;
    uint8_t slew_lim_local;
    uint8_t primed_local;
    uint8_t sat_final_local;
    int8_t  sat_dir_local;
    pid_status_t st;

    //0. 入口守卫
    if (pid == NULL)
    {
        return 0.0f;
    }
    if (pid->initialized == 0U)
    {
        pid->last_status = PID_NOT_INIT;
        return pid->out;
    }
    if (pid->enabled == 0U)
    {
        pid->last_status = PID_DISABLED;
        return pid->out;                    //历史量一个都不动，积分不会继续跑
    }

    dt = dt_in;
    if ((pid_bad_float(dt) != 0U) || (dt <= 0.0f))
    {
        dt = pid->dt_s;                     //静默回退，不置 last_status：dt 是时序抖动，
                                            //不是数据故障，不该因此中断控制
    }

    //1. 输入有效性(任一命中：只提交 last_status 与 bad_count，控制状态一律不动)
    st = PID_OK;
    if ((pid_bad_float(ref_in) != 0U) || (pid_bad_float(fdb_in) != 0U))
    {
        st = PID_BAD_FLOAT;
    }
    else if ((pid->fdb_min < pid->fdb_max) &&
             ((fdb_in < pid->fdb_min) || (fdb_in > pid->fdb_max)))
    {
        st = PID_BAD_FDB;
    }
    else if ((pid->fdb_jump_limit > 0.0f) && (pid->primed != 0U) &&
             (pid_abs(fdb_in - pid->fdb_last) > pid->fdb_jump_limit))
    {
        //跳变检测用**原始 fdb**，不能用滤波后的 pv：低通会把跳变抹平，检测直接失效
        st = PID_BAD_FDB;
    }
    else if (pid->input_valid == 0U)
    {
        st = PID_BAD_FDB;
    }
    else
    {
        st = PID_OK;
    }

    if (st != PID_OK)
    {
        pid->last_status = st;
        pid->bad_count++;
        return pid->out;
    }

    //2. 采样同步：本步只决定 fdb_local / is_sync / primed_local 三个量，
    //   其余局部量各自在自己的步骤里赋值，一步不落
    fdb_local = fdb_in;
    if (pid->primed == 0U)
    {
        //同步拍：Init 后、Reset 后、Enable(0)→(1) 后的第一拍
        is_sync      = 1U;
        primed_local = 1U;
    }
    else
    {
        is_sync      = 0U;
        primed_local = pid->primed;
    }

    //3. 测量值一阶低通(滤波关闭或同步拍：直通)
    if ((pid->meas_filter_tf_s > 0.0f) && (is_sync == 0U))
    {
        a        = pid->meas_filter_tf_s / (pid->meas_filter_tf_s + dt);
        pv_local = (a * pid->pv) + ((1.0f - a) * fdb_local);
    }
    else
    {
        //同步拍直通是为了让滤波处在驻点：a·fdb + (1−a)·fdb = fdb，下一拍不会自己漂
        pv_local = fdb_local;
    }

    //4. 给定值斜坡(斜坡关闭或同步拍：直接跟随给定)
    if ((pid->sp_ramp_rate > 0.0f) && (is_sync == 0U))
    {
        step     = pid->sp_ramp_rate * dt;
        sp_local = pid_clamp(ref_in, pid->sp_last - step, pid->sp_last + step);
    }
    else
    {
        sp_local = ref_in;
    }

    //5. 误差与死区
    err_raw  = sp_local - pv_local;
    in_dead  = ((pid->dead_zone > 0.0f) && (pid_abs(err_raw) < pid->dead_zone)) ? 1U : 0U;
    err_ctrl = (in_dead != 0U) ? 0.0f : err_raw;

    //6. P 项(死区内整项置 0，不是只把 e 置 0)
    //   死区外 err_ctrl 恒等于 err_raw，该式恒等于 kp·(b·sp − pv)
    if (in_dead != 0U)
    {
        p_term_local = 0.0f;
    }
    else
    {
        p_term_local = pid->kp * ((pid->sp_weight_p * err_raw) +
                                  ((pid->sp_weight_p - 1.0f) * pv_local));
    }

    //7. D 项
    if (is_sync != 0U)
    {
        //同步拍：微分基准就是本拍的 sp/pv，差分必为 0；
        //且**不读** pid->d_term，不把陈旧滤波状态带进来
        d_raw_local  = 0.0f;
        d_term_local = 0.0f;
    }
    else
    {
        d_raw_local = (pid->kd * ((pid->sp_weight_d * (sp_local - pid->sp_last)) -
                                  (pv_local - pid->pv_last))) / dt;

        //d_disable_zone 关的是"新的微分输入"，不是整个 D 通道
        if ((pid->d_disable_zone > 0.0f) && (pid_abs(err_raw) < pid->d_disable_zone))
        {
            d_raw_local = 0.0f;
        }

        if (pid->d_filter_tf_s > 0.0f)
        {
            a_d          = pid->d_filter_tf_s / (pid->d_filter_tf_s + dt);
            d_term_local = (a_d * pid->d_term) + ((1.0f - a_d) * d_raw_local);
        }
        else
        {
            d_term_local = d_raw_local;
        }
    }

    //8. 积分增量(只有积分分离在这里；抗饱和在第 12 步)
    di = pid->ki * err_ctrl * dt;
    if ((pid->i_sep_threshold > 0.0f) && (pid_abs(err_raw) > pid->i_sep_threshold))
    {
        di = 0.0f;
    }
    i_next = pid_clamp(pid->integral + di, pid->integral_min, pid->integral_max);

    //9. 合成 + 有限性检查
    u_raw = p_term_local + i_next + d_term_local + pid->out_bias;
    if (pid_bad_float(u_raw) != 0U)
    {
        //中间值溢出或得 NaN(大增益 × 大误差、极小 dt 放大微分)：早退，不提交任何控制状态
        pid->last_status = PID_BAD_FLOAT;
        pid->bad_count++;
        return pid->out;
    }

    //10. 硬限幅
    u_lim = pid_clamp(u_raw, pid->out_min, pid->out_max);

    //11. 斜率限制
    //    base 再夹一次是防御：SetLimit 收缩后基准可能越界；由 u_lim 与 base 都在
    //    [out_min,out_max] 内，可保证 u_slew 也在其内
    if ((pid->slew_rate_per_s > 0.0f) && (is_sync == 0U))
    {
        base           = pid_clamp(pid->slew_last, pid->out_min, pid->out_max);
        d_max          = pid->slew_rate_per_s * dt;
        u_slew         = pid_clamp(u_lim, base - d_max, base + d_max);
        slew_lim_local = ((u_slew < u_lim) || (u_slew > u_lim)) ? 1U : 0U;
    }
    else
    {
        u_slew         = u_lim;
        slew_lim_local = 0U;
    }

    //12. 抗饱和(按枚举严格分派；用本拍候选输出判断，不需要保存方向)
    kb            = (pid->back_calc_gain > 0.0f) ? pid->back_calc_gain : 0.0f;
    i_next_before = i_next;

    switch (pid->anti_windup)
    {
        case PID_AW_CLAMP:
            if ((u_slew < u_raw) || (u_slew > u_raw))
            {
                if (((di > 0.0f) && (u_slew < u_raw)) || ((di < 0.0f) && (u_slew > u_raw)))
                {
                    i_next = pid->integral;             //本拍回滚积分
                }
            }
            break;

        case PID_AW_BACKCALC:
            if ((kb > 0.0f) && ((u_slew < u_raw) || (u_slew > u_raw)))
            {
                i_next = pid_clamp(i_next + (kb * (u_slew - u_raw) * dt),
                                   pid->integral_min, pid->integral_max);
            }
            break;

        case PID_AW_NONE:
        default:
            break;
    }

    if (i_next != i_next_before)
    {
        //反算改变了积分，回到第 9 步完整重算一次(只重算一次)
        //9'. 合成 + 重查溢出：反算可能把 u_raw 推成 Inf(kb 很大、量级接近 FLT_MAX 时)
        u_raw = p_term_local + i_next + d_term_local + pid->out_bias;
        if (pid_bad_float(u_raw) != 0U)
        {
            pid->last_status = PID_BAD_FLOAT;
            pid->bad_count++;
            return pid->out;                    //此时 i_next 仍在局部、未提交，安全
        }

        //10'. 硬限幅
        u_lim = pid_clamp(u_raw, pid->out_min, pid->out_max);

        //11'. 斜率限制：**连同 slew_lim_local 一起重算**
        //反算改了 u_raw，u_slew 与 u_lim 的关系随之改变，限速可能从生效变成不生效；
        //漏掉这一句，提交的 slew_limited 与 last_status 就和最终输出不符
        if ((pid->slew_rate_per_s > 0.0f) && (is_sync == 0U))
        {
            base           = pid_clamp(pid->slew_last, pid->out_min, pid->out_max);
            d_max          = pid->slew_rate_per_s * dt;
            u_slew         = pid_clamp(u_lim, base - d_max, base + d_max);
            slew_lim_local = ((u_slew < u_lim) || (u_slew > u_lim)) ? 1U : 0U;
        }
        else
        {
            u_slew         = u_lim;
            slew_lim_local = 0U;
        }
    }

    //13. 机械死区补偿 + 最终硬限幅
    //补偿放在限速**之后**：放限速之前的话，小信号会被斜率限制吃掉，执行器根本不动
    db_fwd = (pid->deadband_fwd > 0.0f) ? pid->deadband_fwd : 0.0f;
    db_rev = (pid->deadband_rev > 0.0f) ? pid->deadband_rev : 0.0f;

    if (u_slew > 0.0f)
    {
        u_cmd = u_slew + db_fwd;
    }
    else if (u_slew < 0.0f)
    {
        u_cmd = u_slew - db_rev;
    }
    else
    {
        u_cmd = u_slew;                         //过零时不补，否则会在零附近来回跳
    }

    out_local = pid_clamp(u_cmd, pid->out_min, pid->out_max);

    if (u_raw > pid->out_max)
    {
        sat_dir_local = 1;
    }
    else if (u_raw < pid->out_min)
    {
        sat_dir_local = -1;
    }
    else
    {
        sat_dir_local = 0;
    }

    sat_final_local = (out_local != u_cmd) ? 1U : 0U;

    //14. 一次性提交(唯一写实例的一步；此前全是局部量)
    /*---- 历史量 ----*/
    pid->sp_last    = sp_local;
    pid->pv_last    = pv_local;
    pid->fdb_last   = fdb_local;
    pid->slew_last  = u_slew;

    /*---- 积分与各分量 ----*/
    pid->integral   = i_next;
    pid->i_term     = i_next;                   //与 integral 恒等
    pid->p_term     = p_term_local;
    pid->d_raw      = d_raw_local;
    pid->d_term     = d_term_local;

    /*---- 输出 ----*/
    pid->out        = out_local;
    pid->out_last   = out_local;

    /*---- 观测量 ----*/
    pid->ref        = ref_in;
    pid->sp         = sp_local;
    pid->fdb        = fdb_local;
    pid->pv         = pv_local;
    pid->err_raw    = err_raw;
    pid->err_ctrl   = err_ctrl;

    /*---- 标志位 ----*/
    pid->slew_limited = slew_lim_local;
    pid->sat_final    = sat_final_local;
    pid->sat_dir      = sat_dir_local;
    pid->primed       = primed_local;

    pid->calc_count++;

    //sat_final 也要报：补偿后确实被削掉了，输出顶在限幅上
    pid->last_status = ((sat_dir_local != 0) || (slew_lim_local != 0U) || (sat_final_local != 0U))
                       ? PID_SATURATED : PID_OK;

    return out_local;
}

//在线改增益：保留积分与历史
pid_status_t PID_SetTunings(pid_ctrl_t *pid, float kp, float ki, float kd)
{
    if (pid == NULL)
    {
        return PID_PARAM_ERROR;
    }
    if ((pid_bad_float(kp) != 0U) || (pid_bad_float(ki) != 0U) || (pid_bad_float(kd) != 0U))
    {
        return PID_PARAM_ERROR;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;

    return PID_OK;
}

//在线改输出限幅：同时把"输出类状态"夹进新范围
//不夹的话，下一次第 11 步的 base 会取到旧范围的 slew_last，u_slew 反而越出新限幅
pid_status_t PID_SetLimit(pid_ctrl_t *pid, float out_min, float out_max)
{
    if (pid == NULL)
    {
        return PID_PARAM_ERROR;
    }
    if ((pid_bad_float(out_min) != 0U) || (pid_bad_float(out_max) != 0U))
    {
        return PID_PARAM_ERROR;
    }
    if (out_min >= out_max)
    {
        return PID_PARAM_ERROR;
    }

    pid->out_min   = out_min;
    pid->out_max   = out_max;
    pid->slew_last = pid_clamp(pid->slew_last, out_min, out_max);
    pid->out_last  = pid_clamp(pid->out_last,  out_min, out_max);
    pid->out       = pid_clamp(pid->out,       out_min, out_max);  //早退路径要 return pid->out

    return PID_OK;
}

//在线改斜率限制；0 表示关闭
pid_status_t PID_SetSlew(pid_ctrl_t *pid, float slew_rate_per_s)
{
    if (pid == NULL)
    {
        return PID_PARAM_ERROR;
    }
    if ((pid_bad_float(slew_rate_per_s) != 0U) || (slew_rate_per_s < 0.0f))
    {
        return PID_PARAM_ERROR;
    }

    pid->slew_rate_per_s = slew_rate_per_s;

    return PID_OK;
}

//传感器故障注入：valid = 0 时下一拍按 PID_BAD_FDB 处理
pid_status_t PID_SetInputValid(pid_ctrl_t *pid, uint8_t valid)
{
    if (pid == NULL)
    {
        return PID_PARAM_ERROR;
    }

    pid->input_valid = (valid != 0U) ? 1U : 0U;

    return PID_OK;
}

/**
 * @brief 无扰切换：手动切自动，让自动第一拍复现手动命令
 *
 * manual_out 是**最终执行器命令**(手动路径也要经过同样的死区补偿与输出限幅)，
 * 函数内部反解补偿、求出积分，使自动路径第一拍复现同一个最终命令。
 *
 * 调用顺序硬性要求：先 PID_Enable(1)，再本函数。
 * 顺序写反会被 PID_DISABLED 直接拒掉(见下)，不会静默错乱。
 *
 * 失败时**零副作用**：不改 last_status、不改 bad_count、不改任何控制状态；
 * 与 PID_CalcDt 的早退语义不同 —— 那里是运行期数据故障要记账，这里是调用姿势错误。
 */
pid_status_t PID_BumplessTransfer(pid_ctrl_t *pid, float ref, float fdb, float manual_out)
{
    float   pv_new;
    float   sp_new;
    float   err_new;
    float   p_new;
    float   i_new;
    float   u_target;
    float   u_slew;
    float   db_fwd;
    float   db_rev;
    uint8_t in_dead;

    //1. 失败条件：一律不改任何状态
    if (pid == NULL)
    {
        return PID_PARAM_ERROR;
    }
    if (pid->initialized == 0U)
    {
        return PID_NOT_INIT;
    }
    if (pid->enabled == 0U)
    {
        return PID_DISABLED;
    }
    if ((pid_bad_float(ref) != 0U) || (pid_bad_float(fdb) != 0U) ||
        (pid_bad_float(manual_out) != 0U))
    {
        return PID_PARAM_ERROR;
    }

    //2. 按"采样同步"规则算本拍的给定/测量/误差/P 项(不积分，不沿用旧滤波状态)
    //   直通而不是跑一遍滤波：让滤波与斜坡处在驻点，下一拍不会自己漂
    pv_new  = fdb;
    sp_new  = ref;
    err_new = sp_new - pv_new;
    in_dead = ((pid->dead_zone > 0.0f) && (pid_abs(err_new) < pid->dead_zone)) ? 1U : 0U;
    p_new   = (in_dead != 0U)
              ? 0.0f
              : (pid->kp * ((pid->sp_weight_p * err_new) +
                            ((pid->sp_weight_p - 1.0f) * pv_new)));

    //3. 取有效补偿量，反解出"补偿前命令"
    //必须用有效值：deadband_fwd = -1 时若直接用原字段，u_slew 会变成 u_target + 1
    db_fwd   = (pid->deadband_fwd > 0.0f) ? pid->deadband_fwd : 0.0f;
    db_rev   = (pid->deadband_rev > 0.0f) ? pid->deadband_rev : 0.0f;
    u_target = pid_clamp(manual_out, pid->out_min, pid->out_max);

    if (u_target > db_fwd)
    {
        u_slew = u_target - db_fwd;
    }
    else if (u_target < -db_rev)
    {
        u_slew = u_target + db_rev;
    }
    else
    {
        u_slew = 0.0f;                      //落在补偿跳变带内，反解不唯一
    }
    u_slew = pid_clamp(u_slew, pid->out_min, pid->out_max);

    //4. 求积分，使"补偿前的内部输出"等于 u_slew(D 项在切换瞬间按 0 处理)
    i_new = pid_clamp(u_slew - p_new - 0.0f - pid->out_bias,
                      pid->integral_min, pid->integral_max);

    //5. 提交控制状态(与 Calc 第 14 步的提交项一一对应)
    pid->integral = i_new;
    pid->i_term   = i_new;                  //与 integral 恒等
    pid->p_term   = p_new;
    pid->d_raw    = 0.0f;
    pid->d_term   = 0.0f;

    //6. 提交观测量与输出基准
    pid->ref        = ref;
    pid->sp         = sp_new;
    pid->pv         = pv_new;
    pid->fdb        = fdb;
    pid->err_raw    = err_new;
    pid->err_ctrl   = (in_dead != 0U) ? 0.0f : err_new;
    pid->sp_last    = sp_new;
    pid->pv_last    = pv_new;
    pid->fdb_last   = fdb;
    pid->slew_last  = u_slew;
    pid->out_last   = u_target;
    pid->out        = u_target;             //早退路径 return pid->out 时返回手动命令

    //7. 复位标志位
    pid->primed       = 1U;
    pid->sat_dir      = 0;                  //u_target 已被 clamp 在 [out_min,out_max] 内
    pid->sat_final    = 0U;
    pid->slew_limited = 0U;                 //本函数不产生"被限速"的语义
    pid->last_status  = PID_OK;

    return PID_OK;
}

//取最近一次状态码(不清零，状态需要持续可观测)
pid_status_t PID_GetLastStatus(const pid_ctrl_t *pid)
{
    if (pid == NULL)
    {
        return PID_PARAM_ERROR;
    }
    return pid->last_status;
}
