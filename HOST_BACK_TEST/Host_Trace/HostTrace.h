/** @file HostTrace.h @brief 仅供电脑测试使用，输出实际执行的步骤与断言。 */
#ifndef RM_HOST_TRACE_H
#define RM_HOST_TRACE_H                  /*!< 防止重复包含测试接口。 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#ifdef MC02_BOARD_ROLE
#define HOST_TRACE_ROLE MC02_BOARD_ROLE  /*!< 当前测试镜像使用的板角色。 */
#else
#define HOST_TRACE_ROLE 0                /*!< 用例未按板角色区分。 */
#endif

/** @brief 详细模式下立即记录一条事件。kind 为 STEP、PASS 或 FAIL，file/line 为调用位置，
 * function 为测试函数，message 为步骤名或断言表达式。未启用时只打印失败。 */
static inline void HostTrace_Event(const char *kind, const char *file, int line,
                                   const char *function, const char *message)
{
  if (getenv("RM_HOST_TRACE") != NULL)
  {
    const char *base = strrchr(file, '/');
    fprintf(stderr, "RMTEST\t%s\t%s\t%d\t%d\t%s\t%s\n", kind,
            base ? base + 1 : file, line, HOST_TRACE_ROLE, function, message);
    fflush(stderr);
  }
  else if (strcmp(kind, "FAIL") == 0)
    fprintf(stderr, "FAIL %s:%d %s: %s\n", file, line, function, message);
}

#define HOST_STEP(label) HostTrace_Event("STEP", __FILE__, __LINE__, __func__, (label)) /*!< 记录下一组实际执行的检查。 */
#define HOST_ASSERT(expr) do { \
  if (expr) HostTrace_Event("PASS", __FILE__, __LINE__, __func__, #expr); \
  else { HostTrace_Event("FAIL", __FILE__, __LINE__, __func__, #expr); abort(); } \
} while (0)                              /*!< 条件仅求值一次，失败立即终止本测试程序。 */
#define HOST_CHECK(expr, failures) do { \
  if (expr) HostTrace_Event("PASS", __FILE__, __LINE__, __func__, #expr); \
  else { HostTrace_Event("FAIL", __FILE__, __LINE__, __func__, #expr); ++(failures); } \
} while (0)                              /*!< 条件仅求值一次，失败计数后继续，保留协议测试原行为。 */
#endif
