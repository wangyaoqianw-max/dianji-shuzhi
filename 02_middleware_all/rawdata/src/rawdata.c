/******************************************************************************
 * Copyright (c) 2026 RawData component contributors
 * @file rawdata.c
 * @brief 校验发送输入并转交原始缓冲区。
 * @author RawData component contributors
 * @date 2026-12-21
 * @version 0.1.0
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "rawdata.h"

/* ============================ 原始字节发送 ========================== */

bool rawdata_send(rawdata_start_fn_t start, void *userContext, const uint8_t *data, size_t length)
{
    if (start == NULL || data == NULL || length == 0U) {
        return false;
    }

    /* 传输层直接借用调用方的缓冲区，数据中的零字节也计入长度。 */
    return start(userContext, data, length);
}
