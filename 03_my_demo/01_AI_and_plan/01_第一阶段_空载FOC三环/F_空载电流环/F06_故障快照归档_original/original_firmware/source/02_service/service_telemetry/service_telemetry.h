/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file service_telemetry.h
 * @brief 声明遥测服务的初始化、采样节拍和后台处理入口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef SERVICE_TELEMETRY_H
#define SERVICE_TELEMETRY_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stdint.h>

/* ============================ 对外接口 ============================== */

/**
 * @brief 配置 B05 的遥测实例。
 * @return 快照、编码与发送回调就绪时返回 true。
 */
bool service_telemetry_init(void);

/**
 * @brief 在 1 ms 节拍中分频发布 B05 快照。
 */
void service_telemetry_on_tick(void);

/**
 * @brief 从主循环推进快照编码和发送。
 */
void service_telemetry_poll(float commandSequence, float commandResult, uint8_t busFault,
                            int32_t commandReadback);

#endif /* SERVICE_TELEMETRY_H */
