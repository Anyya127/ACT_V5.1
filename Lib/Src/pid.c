/**
 * @file    pid.c
 * @brief   通用PID控制器库实现（位置式 + 增量式）
 *
 * @see     pid.h  (API文档与使用示例)
 */

#include "pid.h"
#include <math.h>
#include <string.h>

/* ── 内部宏 ───────────────────────────────────────────────────────── */

/** 检测浮点数是否为合法值（非 NaN 且非 Inf） */
#define IS_FP_VALID(x)  (!isnan(x) && !isinf(x))

/** 值限幅：将 x 约束在 [lo, hi] 区间内 */
#define CLAMP(x, lo, hi)  ((x) < (lo) ? (lo) : ((x) > (hi) ? (hi) : (x)))

/* ── 内部辅助函数 ─────────────────────────────────────────────────── */

/**
 * @brief 变速积分缩放因子。
 *
 * f(|e|) = 1 / (K * |e| + 1)
 *
 * 当 |e| 很大时，缩放因子趋近于 0，降低积分作用以减小超调；
 * 当 |e| 很小时，缩放因子趋近于 1，恢复完整积分作用以消除静差。
 *
 * @param pid 控制器实例指针
 * @return    [0, 1] 范围内的缩放因子，K <= 0 时返回 1（不衰减）
 */
static inline float variable_speed_scale(const PID_Controller *pid) {
    float k = pid->config.variable_speed_k;
    if (k <= 0.0f) return 1.0f;
    float abs_err = fabsf(pid->current_error);
    return 1.0f / (k * abs_err + 1.0f);
}

/**
 * @brief 不完全微分（一阶低通滤波）。
 *
 * D_f(k) = (1-α) * D_raw(k) + α * D_f(k-1)
 *
 * α = 0 → 纯微分（无滤波）
 * α → 1 → 强滤波（D项变化极其缓慢）
 *
 * @param pid            控制器实例指针
 * @param raw_derivative 原始（未滤波的）微分值
 * @return 滤波后的微分项
 */
static inline float incomplete_derivative_filter(const PID_Controller *pid,
                                                  float raw_derivative) {
    float alpha = CLAMP(pid->config.incomplete_derivative_alpha, 0.0f, 1.0f);
    return (1.0f - alpha) * raw_derivative + alpha * pid->last_derivative;
}

/* ── 配置初始化 ───────────────────────────────────────────────────── */

/**
 * @brief 填充位置式PID的默认配置。
 *
 * 默认开启：积分限幅、变速积分。
 * 默认关闭：积分分离、积分滤波、微分先行、不完全微分、输出偏置、输入死区。
 */
void PID_Config_SetPositionalDefaults(PID_Config *config) {
    if (config == NULL) return;
    memset(config, 0, sizeof(PID_Config));

    config->type = PID_TYPE_POSITIONAL;
    config->enable_integral_limit = 1;
    config->integral_limit_max = PID_DEFAULT_INTEGRAL_MAX;
    config->integral_limit_min = PID_DEFAULT_INTEGRAL_MIN;
    config->separation_threshold = PID_DEFAULT_SEPARATION_THRESHOLD;
    config->variable_speed_k = PID_DEFAULT_VARSPEED_K;
    config->incomplete_derivative_alpha = PID_DEFAULT_DIFF_ALPHA;
    config->integral_filter_alpha = PID_DEFAULT_INTEGRAL_FILTER_ALPHA;
    config->deadzone_threshold = PID_DEFAULT_DEADZONE;
}

/**
 * @brief 填充增量式PID的默认配置。
 *
 * 默认配置与位置式相同（统一体验）。积分限幅在增量式下表现为方向性抗饱和。
 */
void PID_Config_SetIncrementalDefaults(PID_Config *config) {
    if (config == NULL) return;
    memset(config, 0, sizeof(PID_Config));

    config->type = PID_TYPE_INCREMENTAL;
    config->enable_integral_limit = 1;
    config->integral_limit_max = PID_DEFAULT_INTEGRAL_MAX;
    config->integral_limit_min = PID_DEFAULT_INTEGRAL_MIN;
    config->separation_threshold = PID_DEFAULT_SEPARATION_THRESHOLD;
    config->variable_speed_k = PID_DEFAULT_VARSPEED_K;
    config->incomplete_derivative_alpha = PID_DEFAULT_DIFF_ALPHA;
    config->integral_filter_alpha = PID_DEFAULT_INTEGRAL_FILTER_ALPHA;
    config->deadzone_threshold = PID_DEFAULT_DEADZONE;
}

/* ── 控制器初始化 ─────────────────────────────────────────────────── */

/**
 * @brief PID控制器简化初始化（位置式默认配置）。
 *
 * 自动将积分限幅最大值/最小值设为输出限幅的 80%，避免积分项主导输出。
 */
void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float out_max, float out_min) {
    if (pid == NULL) return;

    memset(pid, 0, sizeof(PID_Controller));

    PID_Config_SetPositionalDefaults(&pid->config);

    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->output_max = out_max;
    pid->output_min = out_min;

    /* 调整积分限幅为输出范围的 80%，防止积分项过度累积 */
    if (pid->config.enable_integral_limit) {
        float range = out_max - out_min;
        if (range > 0.0f) {
            pid->config.integral_limit_max = out_max * 0.8f;
            pid->config.integral_limit_min = out_min * 0.8f;
        }
    }

    pid->target = 0.0f;
    pid->status = PID_STATUS_READY;
}

/**
 * @brief PID控制器扩展初始化（自定义配置）。
 *
 * 使用传入的配置（深拷贝），不自动调整积分限幅。用户应自行设置合理的 config 参数。
 */
void PID_InitEx(PID_Controller *pid, float Kp, float Ki, float Kd,
                float out_max, float out_min, const PID_Config *config) {
    if (pid == NULL) return;

    memset(pid, 0, sizeof(PID_Controller));

    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
    pid->output_max = out_max;
    pid->output_min = out_min;

    if (config != NULL) {
        memcpy(&pid->config, config, sizeof(PID_Config));
    } else {
        PID_Config_SetPositionalDefaults(&pid->config);
    }

    pid->target = 0.0f;
    pid->status = PID_STATUS_READY;
}

/* ── PID 计算核心 ─────────────────────────────────────────────────── */

/**
 * @brief 执行一次PID迭代计算。
 *
 * 处理流程：
 *   1. 输入校验（NULL 指针、NaN/Inf）
 *   2. 误差计算 e(k) = target - measurement
 *   3. 死区判断（若开启）
 *   4. 按模式（位置式/增量式）分别计算 P / I / D 各项
 *   5. 抗饱和、滤波处理
 *   6. 输出限幅 + 状态更新
 *   7. 保存历史状态供下一周期使用
 *
 * @return 控制输出值（位置式 = 绝对量，增量式 = 增量值）
 */
float PID_Calculate(PID_Controller *pid, float measurement) {
    /* ── 第1步：有效性校验 ── */
    if (pid == NULL) return 0.0f;

    /* 测量值异常 → 状态置 ERROR，冻结输出 */
    if (!IS_FP_VALID(measurement)) {
        pid->status = PID_STATUS_ERROR;
        return pid->last_output;
    }

    /* 计算误差 e(k) = r - y */
    float error = pid->target - measurement;
    if (!IS_FP_VALID(error)) {
        pid->status = PID_STATUS_ERROR;
        return pid->last_output;
    }

    pid->current_error = error;

    /* ── 第2步：输入死区判断 ──
     * 死区内冻结输出，避免小幅误差下的频繁微调（如传感器噪声导致的振荡）。
     * 注意：必须更新测量历史，否则退出死区时因停滞期累积产生微分尖峰。 */
    if (pid->config.enable_input_deadzone) {
        if (fabsf(error) < pid->config.deadzone_threshold) {
            pid->prev_measurement = pid->last_measurement;
            pid->last_measurement = measurement;
            pid->status = PID_STATUS_RUNNING;
            return pid->last_output;
        }
    }

    /* ── 第3步：更新测量值历史（二阶差分用）── */
    pid->prev_measurement = pid->last_measurement;
    pid->last_measurement = measurement;

    /* 中间变量初始化为零 */
    float p_term = 0.0f;
    float i_term = 0.0f;
    float d_term = 0.0f;
    float output = 0.0f;

    /* ── 第4步：按算法类型分支计算 ── */
    if (pid->config.type == PID_TYPE_POSITIONAL) {
        /* ══════════════════════════════════════════════════════════════
         * 位置式 PID
         *
         * u(k) = Kp * e(k)
         *      + Ki * Σe(i)
         *      + Kd * [e(k) - e(k-1)]
         *
         * 输出 = 绝对控制量，可直接送入执行器。
         * ══════════════════════════════════════════════════════════════ */

        /* --- P项 --- */
        p_term = pid->Kp * error;

        /* --- I项：积分累加 + 限幅 + 分离 + 变速 + 滤波 --- */
        float i_gain = pid->Ki;

        /* 变速积分：大误差时降低积分作用 */
        if (pid->config.enable_variable_speed) {
            i_gain *= variable_speed_scale(pid);
        }

        /* 累加积分 */
        pid->integral += error;

        /* 积分分离：大偏差时清零积分，防止积分深度饱和 */
        if (pid->config.enable_integral_separation) {
            if (fabsf(error) > pid->config.separation_threshold) {
                pid->integral = 0.0f;
            }
        }

        /* 积分限幅：硬钳位积分累加器 */
        if (pid->config.enable_integral_limit) {
            pid->integral = CLAMP(pid->integral,
                                  pid->config.integral_limit_min,
                                  pid->config.integral_limit_max);
        }

        i_term = i_gain * pid->integral;

        /* 积分项低通滤波：平滑 I 通道，减少积分突变 */
        if (pid->config.enable_integral_filter) {
            i_term = (1.0f - pid->config.integral_filter_alpha) * i_term
                   +        pid->config.integral_filter_alpha  * pid->last_integral_output;
        }

        /* --- D项：微分先行 + 不完全微分 + 首帧保护 ---
         * 微分先行（derivative-on-measurement）：
         *   D = -Kd * [y(k) - y(k-1)]    （对测量值求差分）
         * 而非：
         *   D =  Kd * [e(k) - e(k-1)]    （对误差求差分，设定点变化会引入冲击）
         *
         * 首帧保护：update_count == 0 时 force d_term = 0，
         * 避免 last_measurement 初始为零导致 Kd * measurement 的虚假大尖峰。 */
        float raw_d;
        if (pid->update_count == 0) {
            raw_d = 0.0f;
        } else if (pid->config.enable_derivative_on_measurement) {
            raw_d = -(pid->Kd * (measurement - pid->last_measurement));
        } else {
            raw_d = pid->Kd * (error - pid->last_error);
        }

        /* 不完全微分：D项经过一阶低通滤波器，抑制高频噪声 */
        if (pid->config.enable_incomplete_derivative) {
            d_term = incomplete_derivative_filter(pid, raw_d);
        } else {
            d_term = raw_d;
        }

        /* --- 合成输出 --- */
        output = p_term + i_term + d_term;

        /* 输出偏置：正输出加 "摩擦力" 型补偿（如克服静摩擦），负输出相应减去 */
        if (pid->config.enable_output_offset) {
            if (output > 0.0f) {
                output += pid->config.output_offset_value;
            } else if (output < 0.0f) {
                output -= pid->config.output_offset_value;
            }
        }

    } else {
        /* ══════════════════════════════════════════════════════════════
         * 增量式 PID
         *
         * Δu(k) = Kp * [e(k) - e(k-1)]
         *       + Ki *  e(k)
         *       + Kd * [e(k) - 2*e(k-1) + e(k-2)]
         *
         * u(k) = u(k-1) + Δu(k)
         *
         * 输出 = 相对于上一周期的增量，适合积分型执行器（步进电机等）。
         *
         * 加微分先行时，D项改用测量值的二阶差分：
         *   Δu_d = -Kd * [y(k) - 2*y(k-1) + y(k-2)]
         * 在设定点恒定时等价于误差形式，但避免了设定点跳变的冲击。
         * ══════════════════════════════════════════════════════════════ */

        /* --- P项：e(k) 的一阶差分 --- */
        p_term = pid->Kp * (error - pid->last_error);

        /* --- I项 --- */
        float i_gain = pid->Ki;
        if (pid->config.enable_variable_speed) {
            i_gain *= variable_speed_scale(pid);
        }

        if (pid->config.enable_integral_separation) {
            if (fabsf(error) > pid->config.separation_threshold) {
                i_term = 0.0f;
            } else {
                i_term = i_gain * error;
            }
        } else {
            i_term = i_gain * error;
        }

        if (pid->config.enable_integral_filter) {
            i_term = (1.0f - pid->config.integral_filter_alpha) * i_term
                   +        pid->config.integral_filter_alpha  * pid->last_integral_output;
        }

        /* --- D项：e(k) 的二阶差分（含首帧保护）--- */
        float raw_d;
        if (pid->update_count == 0) {
            raw_d = 0.0f;
        } else if (pid->config.enable_derivative_on_measurement) {
            /* 测量值二阶差分：Δ²y = y(k) - 2*y(k-1) + y(k-2) */
            raw_d = -(pid->Kd * (measurement
                                 - 2.0f * pid->last_measurement
                                 + pid->prev_measurement));
        } else {
            /* 误差二阶差分：Δ²e = e(k) - 2*e(k-1) + e(k-2) */
            raw_d = pid->Kd * (error
                               - 2.0f * pid->last_error
                               + pid->prev_error);
        }

        if (pid->config.enable_incomplete_derivative) {
            d_term = incomplete_derivative_filter(pid, raw_d);
        } else {
            d_term = raw_d;
        }

        /* --- 合成增量并叠加到历史输出 --- */
        float increment = p_term + i_term + d_term;
        output = pid->last_output + increment;

        /* --- 增量式抗饱和 ---
         * 若输出即将饱和且积分项方向与饱和方向一致，则方向性抑制积分项。
         * 重新计算后若仍超限，后续全局硬限幅作为最终兜底。 */
        if (pid->config.enable_integral_limit) {
            if (output > pid->output_max) {
                if (i_term > 0.0f) {
                    i_term = 0.0f;
                    increment = p_term + i_term + d_term;
                    output = pid->last_output + increment;
                }
                if (output > pid->output_max) {
                    output = pid->output_max;
                }
            } else if (output < pid->output_min) {
                if (i_term < 0.0f) {
                    i_term = 0.0f;
                    increment = p_term + i_term + d_term;
                    output = pid->last_output + increment;
                }
                if (output < pid->output_min) {
                    output = pid->output_min;
                }
            }
        }

        /* 输出偏置（与位置式行为一致） */
        if (pid->config.enable_output_offset) {
            if (output > 0.0f) {
                output += pid->config.output_offset_value;
            } else if (output < 0.0f) {
                output -= pid->config.output_offset_value;
            }
        }
    }

    /* ── 第5步：全局输出硬限幅 + 状态标志更新 ──
     * 两个饱和方向独立判断（位掩码），同时覆盖：
     *   - 位置式所有情况
     *   - 增量式未开启抗饱和的情况
     *   - 增量式内部限幅后 output_offset 又导致超限的情况
     *   - 增量式 i_term 方向有利但输出仍超限的边界情况
     */
    {
        uint8_t sat = 0;
        if (output > pid->output_max) {
            output = pid->output_max;
            sat |= PID_STATUS_SATURATION_MAX;
        }
        if (output < pid->output_min) {
            output = pid->output_min;
            sat |= PID_STATUS_SATURATION_MIN;
        }
        pid->status = sat ? (PID_Status)sat : PID_STATUS_RUNNING;
    }

    /* ── 第6步：输出合法性校验 ──
     * NaN/Inf 检测 → 状态置 ERROR，退回上一次安全输出 */
    if (!IS_FP_VALID(output)) {
        pid->status = PID_STATUS_ERROR;
        output = pid->last_output;
    }

    /* ── 第7步：保存历史状态供下一周期使用 ── */
    pid->prev_error = pid->last_error;
    pid->last_error = error;
    pid->last_output = output;
    pid->last_derivative = d_term;
    pid->last_integral_output = i_term;

    /* 保存各项分量以便调试观测 */
    pid->proportional_term = p_term;
    pid->integral_term = i_term;
    pid->derivative_term = d_term;

    pid->update_count++;

    return output;
}

/* ── 控制器管理 ───────────────────────────────────────────────────── */

/**
 * @brief 复位控制器到初始状态。
 *
 * 清零所有内部状态、历史值、积分累加器。保留增益、限幅、配置不变。
 * 复位后状态为 PID_STATUS_READY，update_count 归零。
 */
void PID_Reset(PID_Controller *pid) {
    if (pid == NULL) return;

    pid->integral = 0.0f;
    pid->last_error = 0.0f;
    pid->prev_error = 0.0f;
    pid->last_output = 0.0f;
    pid->last_measurement = 0.0f;
    pid->prev_measurement = 0.0f;
    pid->last_derivative = 0.0f;
    pid->last_integral_output = 0.0f;
    pid->proportional_term = 0.0f;
    pid->integral_term = 0.0f;
    pid->derivative_term = 0.0f;
    pid->current_error = 0.0f;
    pid->update_count = 0;
    pid->status = PID_STATUS_READY;
}

/* ── 运行时参数设置 ───────────────────────────────────────────────── */

/**
 * @brief 运行时修改PID增益（热修改）。
 *
 * 增益可以动态调整而无需复位控制器。
 * NaN 或 Inf 输入将被静默忽略，保留原有增益不变。
 */
void PID_SetGains(PID_Controller *pid, float Kp, float Ki, float Kd) {
    if (pid == NULL) return;
    if (!IS_FP_VALID(Kp) || !IS_FP_VALID(Ki) || !IS_FP_VALID(Kd)) return;
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
}

/**
 * @brief 修改设定点/目标值。
 *
 * 注意：设定点突变可能引发微分冲击（若未启用微分先行）。
 * 推荐使用 ramp / S曲线 平滑过渡到新设定点。
 *
 * NaN 或 Inf 输入将被静默忽略。
 */
void PID_SetTarget(PID_Controller *pid, float target) {
    if (pid == NULL) return;
    if (!IS_FP_VALID(target)) return;
    pid->target = target;
}

/**
 * @brief 修改输出限幅范围。
 *
 * 若 max <= min，调用无效（保留原有限幅值不变）。
 */
void PID_SetOutputLimit(PID_Controller *pid, float max, float min) {
    if (pid == NULL) return;
    if (max <= min) return;
    pid->output_max = max;
    pid->output_min = min;
}

/**
 * @brief 获取控制器当前状态。
 *
 * 使用位运算判断具体标志：
 * @code
 *   PID_Status s = PID_GetStatus(&pid);
 *   if (s & PID_STATUS_SATURATION_MAX) { ... }
 * @endcode
 *
 * @return 状态位掩码，pid 为 NULL 时返回 PID_STATUS_ERROR
 */
PID_Status PID_GetStatus(const PID_Controller *pid) {
    if (pid == NULL) return PID_STATUS_ERROR;
    return pid->status;
}
