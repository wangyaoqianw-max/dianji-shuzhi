/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file foc_control.h
 * @brief 声明三环控制输入、状态和单步接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef FOC_CONTROL_H
#define FOC_CONTROL_H

#include "foc_algorithm.h"

typedef enum {
    FOC_CONTROL_CURRENT = 1,
    FOC_CONTROL_SPEED,
    FOC_CONTROL_POSITION
} foc_control_mode_t;

typedef enum {
    FOC_LOOP_CURRENT = 1U << 0,
    FOC_LOOP_SPEED = 1U << 1,
    FOC_LOOP_POSITION = 1U << 2
} foc_loop_enable_t;

typedef struct {
    unsigned int enabledLoops;
    float idA;
    float iqA;
    float speedRadS;
    float positionRad;
} foc_control_command_t;

typedef struct {
    float kp;
    float ki;
    float integral;
} foc_pi_t;

typedef struct {
    foc_pi_t id;
    foc_pi_t iq;
    foc_pi_t speed;
    float positionKp;
    float iqLimitA;
    float speedLimitRadS;
    float speedTargetRadS;
    float iqTargetA;
    unsigned int activeLoops;
    unsigned int tick;
#if defined(F06_FAST_TRACE_BENCH) || defined(F06_Q_STEP_BENCH)
    bool observeCurrent;
    unsigned int currentLimitFlags;
    foc_dq_t observedCurrent;
#endif
} foc_control_t;

typedef struct {
    foc_abc_t currentA;
    float angleSine;
    float angleCosine;
    float speedRadS;
    float positionRad;
    float busV;
} foc_feedback_t;

/*
 * 支持电流、电流+速度、电流+速度+位置。由最外启用环的给定驱动，
 * 外环启用时 Id 给定为零。速度和位置为输出轴量。
 * 全关清除运行状态，非法组合不修改状态。两者均返回 false 且不写 PWM 结果。
 */
bool foc_control_step(foc_control_t *control, const foc_control_command_t *command,
                      const foc_feedback_t *feedback,
                      foc_svpwm_result_t *pwm);

#endif
