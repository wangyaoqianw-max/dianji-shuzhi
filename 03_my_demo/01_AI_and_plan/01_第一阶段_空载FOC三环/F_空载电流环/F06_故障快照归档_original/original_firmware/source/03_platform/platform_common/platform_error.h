/******************************************************************************
 * Copyright (c) 2026 项目作者
 * @file platform_error.h
 * @brief 定义平台通用错误码以及结果判断。
 * @author 项目开发组
 * @date 2026-12-26
 * @version 0.1.0
 ******************************************************************************/

#ifndef PLATFORM_ERROR_H
#define PLATFORM_ERROR_H

/* ============================ 公共类型 ============================== */

typedef enum {
    PLATFORM_OK = 0,                        /**< 操作成功。 */
    PLATFORM_ERR_GENERAL = 1,               /**< 通用错误。 */
    PLATFORM_ERR_TIMEOUT = 2,               /**< 操作超时。 */
    PLATFORM_ERR_INVALID_PARAM = 3,         /**< 参数不符合接口要求。 */
    PLATFORM_ERR_NO_MEMORY = 4,             /**< 内存不足。 */
    PLATFORM_ERR_NO_RESOURCE = 5,           /**< 所需资源不可用。 */
    PLATFORM_ERR_NOT_SUPPORTED = 6,         /**< 操作不受支持。 */
    PLATFORM_ERR_NOT_INITIALIZED = 7,       /**< 模块尚未初始化。 */
    PLATFORM_ERR_ALREADY_INITIALIZED = 8,   /**< 模块已完成初始化。 */
    PLATFORM_ERR_BUSY = 9,                  /**< 模块正忙。 */
    PLATFORM_ERR_FAIL = 10,                 /**< 操作失败。 */
    PLATFORM_ERR_RESERVED = 0x7FFFFFFF,     /**< 保留值。 */
} platform_error_t;

/* ============================ 结果判断 ============================== */

#define PLATFORM_IS_OK(error)  ((error) == PLATFORM_OK)
#define PLATFORM_IS_ERR(error) ((error) != PLATFORM_OK)

#endif /* PLATFORM_ERROR_H */
