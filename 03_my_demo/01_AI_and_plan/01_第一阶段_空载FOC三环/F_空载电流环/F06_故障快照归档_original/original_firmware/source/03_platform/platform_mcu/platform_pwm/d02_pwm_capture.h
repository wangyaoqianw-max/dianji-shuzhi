/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file d02_pwm_capture.h
 * @brief 声明 D02 定时器比较事件诊断接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef D02_PWM_CAPTURE_H
#define D02_PWM_CAPTURE_H

#include <stdint.h>

#define D02_TIMING_CHANNEL_COUNT 6U

void d02_pwm_capture_init(void);
void d02_pwm_on_sample(void);
void d02_pwm_read_timing(uint32_t values[D02_TIMING_CHANNEL_COUNT]);

#endif
