/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_type.h
 * @brief 集中声明参考工程使用的公共字符和布尔存储类型。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_TYPE_H
#define PLATFORM_TYPE_H

/* ============================ 头文件依赖 ============================ */

#include <stdint.h>

/* ============================ 公共类型 ============================== */

typedef char platform_char_t;
typedef uint8_t platform_uchar_t;
typedef uint8_t platform_bool_t; /**< 8 位布尔存储，取值为 0 或 1。 */

/* ============================ 布尔常量 ============================== */

#define PLATFORM_FALSE (0U)
#define PLATFORM_TRUE  (1U)

#endif /* PLATFORM_TYPE_H */
