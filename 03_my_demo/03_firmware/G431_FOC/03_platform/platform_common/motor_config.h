/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file motor_config.h
 * @brief 定义 GIM6010-8 24 V 固定参数。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef MOTOR_CONFIG_H
#define MOTOR_CONFIG_H

/* GIM6010-8_24V_关节电机参数.jpg，参数口径见 A04。 */
#define MOTOR_POLE_PAIRS 14U
#define MOTOR_GEAR_RATIO 8.0f  /* 电机轴转速 / 输出轴转速 */
#define MOTOR_NOMINAL_VOLTAGE_V 24.0f
#define MOTOR_RATED_POWER_W 158.4f
#define MOTOR_RATED_OUTPUT_SPEED_RPM 245.0f
#define MOTOR_RATED_OUTPUT_TORQUE_NM 4.85f
/* 图中未明确相电流或母线电流、峰值或有效值。 */
#define MOTOR_RATED_CURRENT_A 6.6f

#endif /* MOTOR_CONFIG_H */
