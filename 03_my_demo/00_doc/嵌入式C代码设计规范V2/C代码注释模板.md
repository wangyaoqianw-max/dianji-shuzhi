# 嵌入式 C 代码注释模板

配合[《嵌入式 C 项目代码规范 V2.0》](嵌入式项目C代码设计规范V2.md)第 6 章使用。采用中文正文和 Doxygen 标签，参考 [`telemetry_tx.h`](../telemetry_tx/include/telemetry_tx.h) 与 [`telemetry_tx.c`](../telemetry_tx/src/telemetry_tx.c) 的现有写法。

## 写法约定

| 位置 | 应说明的内容 |
| --- | --- |
| 文件头 | 保留 `Copyright`、`@file`、`@brief`、`@author`、`@date`、`@version`。有特殊依赖或调用顺序时再加 `@par`。 |
| 功能分区 | 用等号分隔线标出实际存在的区域。头文件可按依赖、常量、回调、类型、对外接口分区。源文件可按依赖、内部声明、私有实现和公开实现分区，公开实现较多时按功能细分。省略空分区。 |
| 公共接口 | 把 Doxygen 放在头文件声明旁，用 `@param[in]`、`@param[out]` 或 `@param[in,out]` 标出方向。按需说明空指针语义、单位、容量、返回值、失败后的状态及调用上下文。 |
| 回调与结构体 | 回调旁说明调用时机、返回值和可否同步回报。成员旁优先说明单位、读写归属、有效期及统计口径。 |
| 实现中的局部注释 | 放在相关代码之前，解释时序、所有权交接、临界区保护的对象或异常分支保留的数据。简单赋值和控制语句读代码即可。 |
| 测试 | 在分区或用例开头写清模拟场景与验收目标。例如“首帧仍在传输，第二次覆盖待发槽时才计跳样”。 |

## 头文件示例

替换文件名、模块前缀、版权、作者、日期和版本。只保留实际适用的标签和分区。

```c
/******************************************************************************
 * Copyright (c) <年份> <权利人>
 * @file module_example.h
 * @brief 声明异步提交字节缓冲区的接口。
 * @author <作者>
 * @date <YYYY-MM-DD>
 * @version <主版本.次版本.修订号>
 ******************************************************************************/

#ifndef MODULE_EXAMPLE_H
#define MODULE_EXAMPLE_H

/* ============================ 头文件依赖 ============================ */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* ============================ 平台接入回调 ========================== */

/**
 * @brief 尝试接收一个字节缓冲区并启动传输。
 * @param[in] context 传输适配层上下文，可为空。
 * @param[in] buffer 含 length 个有效字节的只读缓冲区。
 * @param[in] length 传输长度，单位为字节。
 * @return true 表示已接受。适配层停止读取后须回报一次结果。
 *         false 表示拒绝，适配层不得保留指针或回报本次结果。
 * @note 允许在回调返回前回报结果。
 */
typedef bool (*module_example_start_fn_t)(void *context, const uint8_t *buffer, size_t length);

/* ============================ 对外接口 ============================== */

/**
 * @brief 校验参数并提交一个待发送的缓冲区。
 * @param[in] start 发送启动回调，不能为空。
 * @param[in] context 原样传给 start 的上下文。
 * @param[in] buffer 调用方提供的缓冲区，不能为空。
 * @param[in] length 有效字节数，须大于 0。
 * @return true 表示提交被接受。参数无效或适配层拒绝时返回 false。
 * @note 提交被接受后，缓冲区须保持有效且内容不变，直到适配层回报结果。
 *       调用方须在提交前准备好接收结果。
 */
bool module_example_submit(module_example_start_fn_t start, void *context, const uint8_t *buffer, size_t length);

#endif /* MODULE_EXAMPLE_H */
```

## 源文件示例

```c
/******************************************************************************
 * Copyright (c) <年份> <权利人>
 * @file module_example.c
 * @brief 校验提交参数并调用异步传输适配层。
 * @author <作者>
 * @date <YYYY-MM-DD>
 * @version <主版本.次版本.修订号>
 ******************************************************************************/

/* ============================ 头文件依赖 ============================ */

#include "module_example.h"

/* ============================ 缓冲区提交 ============================ */

bool module_example_submit(module_example_start_fn_t start, void *context, const uint8_t *buffer, size_t length)
{
    if (start == NULL || buffer == NULL || length == 0U) {
        return false;
    }

    /* 适配层直接借用原缓冲区。接受后由适配层回报何时可以复用。 */
    return start(context, buffer, length);
}
```

## 提交前检查

- 分区名称能帮助读者定位功能，每个分区都有实际内容。
- 参数方向、单位、长度和容量定义与真实接口一致。
- 跨任务、中断、DMA 或回调共享数据时，读写方、保护范围和释放时机写清楚。
- 失败分支说明旧状态或缓冲区如何处理，示例标签只保留接口确实需要的内容。
