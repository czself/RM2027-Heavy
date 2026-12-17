#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "yz_runtime.h"
#include "yz_hardware.h"
#include "app/yz_report.h"
#include "board/drive/yz_bmi088.h"
#include "board/drive/yz_io.h"

_Static_assert(configTICK_RATE_HZ == 1000u && YZ_TICK_MS == 4, "R5 timing in milliseconds");
enum {
    CONTROL_PRIORITY = 3, IMU_PRIORITY = 2, LOG_PRIORITY = 1,
    CONTROL_WORDS = 1280, IMU_WORDS = 512, LOG_WORDS = 896
};
typedef struct { YzImuSample sample; bool valid; } ImuMessage;

static StaticTask_t control_tcb, imu_tcb, log_tcb;
static StackType_t control_stack[CONTROL_WORDS], imu_stack[IMU_WORDS], log_stack[LOG_WORDS];
static TaskHandle_t control_handle, imu_handle, log_handle;
static StaticQueue_t rx_queue, imu_queue, log_queue;
static uint8_t rx_store[YZ_RX_DEPTH * sizeof(YzRxFrame)];
static uint8_t imu_store[sizeof(ImuMessage)], log_store[sizeof(YzReport)];
static QueueHandle_t rx, imu, reports;
static YzControl controller;
static volatile uint32_t rx_errors; /* 单一 CAN1 RX0 中断写 */
volatile YzRuntimeStatus yz_runtime_status;

void yz_rx_from_isr(const YzRxFrame *item)
{
    /* 控制任务按 1 ms 节拍读取，不在队列上阻塞。不能覆盖中间的越限帧。 */
    if (xQueueSendFromISR(rx, item, NULL) != pdPASS) ++rx_errors;
}

void yz_rx_error_from_isr(void) { ++rx_errors; }

static void drain(void)
{
    YzRxFrame item;
    UBaseType_t depth = uxQueueMessagesWaiting(rx);
    if (depth > yz_runtime_status.max_rx_depth) yz_runtime_status.max_rx_depth = depth;
    /* 限制单次工作量，后来的帧下一轮再处理。 */
    while (depth-- && xQueueReceive(rx, &item, 0) == pdPASS)
        yz_control_receive(&controller, &item);
}

static void periodic(TickType_t *wake, TickType_t period)
{
    const TickType_t now = xTaskGetTickCount();
    if (now - *wake >= period) *wake = now; /* 过期不连跑 */
    vTaskDelayUntil(wake, period);
}

static void control_task(void *arg)
{
    (void)arg;
    if (!yz_hw_listen()) yz_panic(2);
    TickType_t wake = xTaskGetTickCount();
    controller.last_ms = HAL_GetTick();
    uint32_t previous = controller.last_ms;
    for (;;) {
        periodic(&wake, 1);
        const uint32_t start = yz_hw_cycles();
        drain();
        const uint32_t now = HAL_GetTick();
        const uint32_t elapsed = now - previous;
        previous = now;
        if (elapsed > 1) yz_runtime_status.late_ms += elapsed - 1;
        ++yz_runtime_status.services;
        if (yz_control_poll(&controller, now, rx_errors, yz_hw_bus_off())) {
            ImuMessage latest;
            YzRadio radio;
            const bool have = xQueueReceive(imu, &latest, 0) == pdPASS && latest.valid;
            yz_io_read(&radio);
            /* 先取遥控快照，后读时钟，避免跨毫秒时新遥控帧误判为过期。 */
            yz_control_step(&controller, HAL_GetTick(), &radio, have ? &latest.sample : NULL);
            drain(); /* 核对本拍计算期间新到的电调反馈 */
            yz_control_commit(&controller, HAL_GetTick(), rx_errors, yz_hw_bus_off());
            yz_runtime_status.cycles = controller.ticks;
            if (controller.ticks % 5u == 0) {
                YzReport report;
                yz_report_snapshot(&report, &controller);
                report.peak_cycles = yz_runtime_status.worst_cycles;
                report.peak_rx = yz_runtime_status.max_rx_depth;
                report.drops = yz_runtime_status.report_drops;
                xQueueOverwrite(reports, &report);
            }
        }
        yz_runtime_status.rx_overruns = rx_errors;
        const uint32_t cycles = yz_hw_cycles() - start;
        if (cycles > yz_runtime_status.worst_cycles) yz_runtime_status.worst_cycles = cycles;
    }
}

static void imu_task(void *arg)
{
    (void)arg;
    TickType_t wake = xTaskGetTickCount();
    /* 先错开半拍。正常采样在 2、6、10 ms，运动控制在 4、8、12 ms。 */
    vTaskDelayUntil(&wake, YZ_TICK_MS / 2);
    for (;;) {
        ImuMessage data = {0};
        data.valid = yz_board_imu_read(HAL_GetTick(), &data.sample);
        if (data.valid) ++yz_runtime_status.imu_reads;
        else ++yz_runtime_status.imu_errors;
        xQueueOverwrite(imu, &data);
        periodic(&wake, YZ_TICK_MS);
    }
}

static void log_task(void *arg)
{
    (void)arg;
    YzReport r;
    uint32_t last = 0;
    char line[YZ_REPORT_BYTES];
    for (;;) {
        if (xQueueReceive(reports, &r, portMAX_DELAY) != pdPASS) continue;
        const bool detailed = r.status.ms - last >= 200;
        if (detailed) {
            last = r.status.ms;
            yz_runtime_status.control_free_words = uxTaskGetStackHighWaterMark(control_handle);
            yz_runtime_status.imu_free_words = uxTaskGetStackHighWaterMark(imu_handle);
            yz_runtime_status.report_free_words = uxTaskGetStackHighWaterMark(log_handle);
        }
        const uint16_t len = yz_report_format(line, sizeof line, &r, detailed);
        if (!len) continue;
        if (yz_hw_log(line, len)) ++yz_runtime_status.reports;
        else ++yz_runtime_status.report_drops;
    }
}

void yz_runtime_start(CAN_HandleTypeDef *can1, CAN_HandleTypeDef *can2)
{
    if (!yz_control_init(&controller, can1, can2)) yz_panic(1);
    /* 从首次创建内核对象到启动调度器，不调用依赖 SysTick 轮询的 HAL 函数。 */
    rx = xQueueCreateStatic(YZ_RX_DEPTH, sizeof(YzRxFrame), rx_store, &rx_queue);
    imu = xQueueCreateStatic(1, sizeof(ImuMessage), imu_store, &imu_queue);
    reports = xQueueCreateStatic(1, sizeof(YzReport), log_store, &log_queue);
    configASSERT(rx && imu && reports);
    control_handle = xTaskCreateStatic(control_task, "drive", CONTROL_WORDS, NULL,
                                       CONTROL_PRIORITY, control_stack, &control_tcb);
    imu_handle = xTaskCreateStatic(imu_task, "imu", IMU_WORDS, NULL,
                                   IMU_PRIORITY, imu_stack, &imu_tcb);
    log_handle = xTaskCreateStatic(log_task, "diag", LOG_WORDS, NULL,
                                   LOG_PRIORITY, log_stack, &log_tcb);
    configASSERT(control_handle && imu_handle && log_handle);
    vTaskStartScheduler();
    yz_panic(3);
}
