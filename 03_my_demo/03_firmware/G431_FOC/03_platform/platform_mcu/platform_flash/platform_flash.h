/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_flash.h
 * @brief 声明固定 Flash 存储区接口。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_FLASH_H
#define PLATFORM_FLASH_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stdint.h>

/* ============================ 对外接口 ============================== */

/**
 * @brief 初始化 Flash 存储接口。
 * @return 成功时返回 true。
 */
bool platform_flash_init(void);

/**
 * @brief 从主循环擦除预留页，要求 PWM 停止且预驱禁能。
 * @return 成功时返回 true。
 */
bool platform_flash_erase(void);

/**
 * @brief 从主循环向已擦除的预留区写入数据，要求 PWM 停止且预驱禁能。
 * @param[in] data 含 length 字节的数据。
 * @param[in] length 字节数，须为 8 的整数倍。
 * @return 成功时返回 true。
 */
bool platform_flash_write(const uint8_t *data, uint32_t length);

/**
 * @brief 从预留区起点读取整块数据。
 * @param[out] data 容量至少为 length 字节的缓冲区。
 * @param[in] length 字节数，须为 8 的整数倍。
 * @return 成功时返回 true。
 */
bool platform_flash_read(uint8_t *data, uint32_t length);

/**
 * @brief 获取预留区起始地址。
 * @return 预留区起始地址。
 */
uint32_t platform_flash_get_address(void);

/**
 * @brief 获取预留区大小。
 * @return 容量，单位为字节。
 */
uint32_t platform_flash_get_size(void);

#endif /* PLATFORM_FLASH_H */
