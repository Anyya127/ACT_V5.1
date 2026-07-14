/**
 * @file    pid.h
 * @brief   通用PID控制器库（位置式 + 增量式）
 *
 * 特性：
 * - 位置式 / 增量式 双模算法
 * - 积分限幅 / 积分分离 / 变速积分 三种抗饱和策略
 * - 微分先行 + 不完全微分 抑制噪声与设定点冲击
 * - 输入死区 / 输出偏置 等工程实用功能
 * - NaN / Inf 检测，指针有效性检查，适合嵌入式实时控制
 *
 * 典型用法（位置式，缺省配置）：
 * @code
 *   PID_Controller pid;
 *   PID_Init(&pid, 1.2f, 0.05f, 0.3f, 1000.0f, -1000.0f);
 *   PID_SetTarget(&pid, 37.5f);
 *   while (1) {
 *       float meas = read_sensor();
 *       float out  = PID_Calculate(&pid, meas);
 *       set_actuator(out);
 *   }
 * @endcode
 *
 * 典型用法（增量式 + 自定义配置）：
 * @code
 *   PID_Controller pid;
 *   PID_Config cfg;
 *   PID_Config_SetIncrementalDefaults(&cfg);
 *   cfg.enable_incomplete_derivative = 1;
 *   cfg.incomplete_derivative_alpha  = 0.5f;
 *   PID_InitEx(&pid, 1.0f, 0.02f, 0.1f, 1000.0f, -1000.0f, &cfg);
 *   PID_SetTarget(&pid, 200.0f);
 *   while (1) {
 *       float meas = read_encoder();
 *       float inc  = PID_Calculate(&pid, meas);   // 增量值，叠加到伺服使能上
 *   }
 * @endcode
 */

#ifndef __PID_H__
#define __PID_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ── 默认参数（可通过 PID_Config 覆盖）─────────────────────────────── */

#define PID_DEFAULT_OUTPUT_MAX    (1000.0f)   /**< 缺省输出上限          */
#define PID_DEFAULT_OUTPUT_MIN    (-1000.0f)  /**< 缺省输出下限          */
#define PID_DEFAULT_INTEGRAL_MAX  (800.0f)    /**< 缺省积分累加上限       */
#define PID_DEFAULT_INTEGRAL_MIN  (-800.0f)   /**< 缺省积分累加下限       */
#define PID_DEFAULT_DIFF_ALPHA    (0.3f)      /**< 缺省不完全微分滤波强度 */
#define PID_DEFAULT_SEPARATION_THRESHOLD  (100.0f)  /**< 缺省积分分离阈值 */
#define PID_DEFAULT_VARSPEED_K    (0.2f)      /**< 缺省变速积分的 K 因子 */
#define PID_DEFAULT_DEADZONE      (0.5f)      /**< 缺省输入死区阈值       */
#define PID_DEFAULT_INTEGRAL_FILTER_ALPHA  (0.1f) /**< 缺省积分项滤波强度 */

/* ── 枚举类型 ─────────────────────────────────────────────────────── */

/** PID算法类型 */
typedef enum {
    PID_TYPE_POSITIONAL = 0,    /**< 位置式：输出绝对控制量，适合非积分型执行器（加热器等） */
    PID_TYPE_INCREMENTAL,       /**< 增量式：输出控制增量，适合积分型执行器（步进电机等）  */
} PID_Type;

/** PID控制器状态（位掩码，可组合）。
 *  同一时刻可同时存在多个标志，例如饱和 + 错误。
 *  状态判断示例：
 *  @code
 *    PID_Status s = PID_GetStatus(&pid);
 *    if (s & PID_STATUS_SATURATION_MAX) { ... }   // 向上饱和
 *    if (s == PID_STATUS_RUNNING)        { ... }   // 完全正常
 *  @endcode
 */
typedef enum {
    PID_STATUS_READY           = 0x00,    /**< 已初始化，尚未进行过任何计算循环     */
    PID_STATUS_RUNNING         = 0x01,    /**< 正常运行，无饱和、无错误             */
    PID_STATUS_SATURATION_MAX  = 0x02,    /**< 输出触碰上限，可能正在饱和           */
    PID_STATUS_SATURATION_MIN  = 0x04,    /**< 输出触碰下限，可能正在饱和           */
    PID_STATUS_ERROR           = 0x08,    /**< 检测到非数值输入/输出，已退回安全值   */
} PID_Status;

/* ── 结构体 ───────────────────────────────────────────────────────── */

/** PID配置结构体。
 *  使用 PID_Config_SetPositionalDefaults() / PID_Config_SetIncrementalDefaults()
 *  填充默认值后，按需修改个别字段即可。
 *
 *  所有 enable_xxx 字段：0 = 关闭，1 = 开启。
 *  所有 float 参数：仅在对应的 enable 字段为 1 时生效。
 */
typedef struct {
    PID_Type type;                              /**< 位置式 / 增量式                        */

    /* ── 积分项开关 ── */
    uint8_t enable_integral_limit;              /**< 积分限幅（位置式：限制积分累加器范围；增量式：输出趋近饱和时方向性抑制积分） */
    uint8_t enable_integral_separation;         /**< |误差| 超过 separation_threshold 时清零积分，避免大偏差下积分饱和 */
    uint8_t enable_variable_speed;              /**< 变速积分：Ki 乘以 1/(k*|e|+1)，大误差时降低积分作用，减小超调   */
    uint8_t enable_integral_filter;             /**< 积分项一阶低通滤波，抑制积分通道高频噪声                     */

    /* ── 微分项开关 ── */
    uint8_t enable_derivative_on_measurement;   /**< 对测量值微分（微分先行），消除设定点突变带来的微分冲击     */
    uint8_t enable_incomplete_derivative;       /**< 不完全微分：D项带一阶低通滤波，抑制高频测量噪声             */

    /* ── 输出开关 ── */
    uint8_t enable_output_offset;               /**< 输出偏置：正输出加 offset，负输出减 offset（用于中点电压等） */
    uint8_t enable_input_deadzone;              /**< 输入死区：|误差| < threshold 时冻结输出，避免稳态微振        */

    /* ── 参数 ── */
    float integral_limit_max;                   /**< 积分累加器上限（仅位置式生效）          */
    float integral_limit_min;                   /**< 积分累加器下限（仅位置式生效）          */
    float separation_threshold;                 /**< 积分分离阈值：|误差| 大于此值时积分清零 */
    float variable_speed_k;                     /**< 变速积分 K 因子，须 > 0，越大衰减越快   */
    float incomplete_derivative_alpha;          /**< 不完全微分滤波强度 [0, 1]，0 = 无滤波，1 = 全滤波（冻结D项） */
    float integral_filter_alpha;                /**< 积分项滤波强度 [0, 1]，0 = 无滤波，1 = 全滤波（冻结I项）     */
    float deadzone_threshold;                   /**< 死区阈值：|误差| < 此值时保持上次输出                        */
    float output_offset_value;                  /**< 偏置量：输出 > 0 则加此值，输出 < 0 则减此值                 */

} PID_Config;

/** PID控制器运行实例。
 *  所有内部状态均为公开字段，便于调试时观测 P/I/D 各项分量。
 *  运行时请勿手动修改除 target 以外的状态字段（通过 PID_SetTarget 修改）。
 */
typedef struct {
    /* ── 用户参数（可通过 API 热修改）── */
    float Kp;         /**< 比例增益                          */
    float Ki;         /**< 积分增益（位置式含义：Ki*Σe）     */
    float Kd;         /**< 微分增益                          */
    float target;     /**< 设定点 / 目标值                   */
    float output_max; /**< 输出上限，超出则硬限幅             */
    float output_min; /**< 输出下限，超出则硬限幅             */

    /* ── 功能配置（初始化时设定，运行中也可修改）── */
    PID_Config config;

    /* ── 内部状态（运行中自动维护，仅供调试观测）── */
    float integral;               /**< 积分累加器（仅位置式使用）        */
    float last_error;             /**< 上一周期误差 e(k-1)              */
    float prev_error;             /**< 上上周期误差 e(k-2)（增量式用）  */
    float last_output;            /**< 上一周期最终输出 u(k-1)           */
    float last_measurement;       /**< 上一周期测量值 y(k-1)             */
    float prev_measurement;       /**< 上上周期测量值 y(k-2)（增量式用） */
    float last_derivative;        /**< 上一周期滤波后的D项（不完全微分用）*/
    float last_integral_output;   /**< 上一周期滤波后的I项（积分滤波用）  */
    float proportional_term;      /**< 本周期P项，调试用                 */
    float integral_term;          /**< 本周期I项，调试用                 */
    float derivative_term;        /**< 本周期D项，调试用                 */
    float current_error;          /**< 本周期误差，调试用                */

    PID_Status status;            /**< 控制器当前状态（位掩码）           */
    uint32_t update_count;        /**< PID_Calculate 累计调用次数         */

} PID_Controller;

/* ── API 函数声明 ─────────────────────────────────────────────────── */

/** 将 PID_Config 填充为位置式缺省值。
 *  @param config 指向待初始化的配置结构体，NULL 则直接返回
 */
void PID_Config_SetPositionalDefaults(PID_Config *config);

/** 将 PID_Config 填充为增量式缺省值。
 *  @param config 指向待初始化的配置结构体，NULL 则直接返回
 */
void PID_Config_SetIncrementalDefaults(PID_Config *config);

/** 简化初始化：使用位置式缺省配置。
 *  @param pid     控制器实例指针
 *  @param Kp/Ki/Kd PID增益
 *  @param out_max  输出上限
 *  @param out_min  输出下限
 */
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float out_max, float out_min);

/** 带自定义配置的初始化。
 *  @param pid     控制器实例指针
 *  @param Kp/Ki/Kd PID增益
 *  @param out_max  输出上限
 *  @param out_min  输出下限
 *  @param config   自定义配置（NULL 则回退位置式缺省）
 */
void PID_InitEx(PID_Controller *pid, float Kp, float Ki, float Kd,
                float out_max, float out_min, const PID_Config *config);

/** 执行一次PID计算。
 *  @param  pid         控制器实例指针
 *  @param  measurement 当前测量值 / 反馈值
 *  @return 控制输出（位置式 = 绝对量；增量式 = 增量值）
 *
 *  @note 调用频率应等于采样频率 / 控制频率。
 *  @note 位置式返回 u(k)，可直接作用于执行器。
 *  @note 增量式返回 Δu(k)，需叠加到执行器当前值上。
 *  @note 若测量值为 NaN/Inf，返回上次输出并置 PID_STATUS_ERROR。
 */
float PID_Calculate(PID_Controller *pid, float measurement);

/** 复位控制器：清零所有内部状态和积分累加器。
 *  等同于重新初始化（但保留 Kp/Ki/Kd/限幅/配置 不变）。
 *  典型场景：控制环路重启、设定点大幅跳变后。
 */
void PID_Reset(PID_Controller *pid);

/** 运行时修改PID增益。
 *  @param Kp/Ki/Kd PID增益，NaN/Inf 将被忽略
 */
void PID_SetGains(PID_Controller *pid, float Kp, float Ki, float Kd);

/** 修改设定点/目标值。
 *  @param target 目标值，NaN/Inf 将被忽略
 *
 *  @note 设定点突变可能导致微分冲击（若未启用 differential_on_measurement）。
 *        建议使用斜坡/平滑过渡到新设定点。
 */
void PID_SetTarget(PID_Controller *pid, float target);

/** 修改输出限幅范围。
 *  @param max 输出上限
 *  @param min 输出下限
 *
 *  @note 若 max <= min 则调用无效，保留原有限幅不变。
 */
void PID_SetOutputLimit(PID_Controller *pid, float max, float min);

/** 获取控制器当前状态。
 *  @return 状态位掩码，使用位运算判断：if (status & PID_STATUS_SATURATION_MAX) ...
 */
PID_Status PID_GetStatus(const PID_Controller *pid);

#ifdef __cplusplus
}
#endif

#endif  /* __PID_H__ */
