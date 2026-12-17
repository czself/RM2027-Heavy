/* MPS2 Cortex-M4. Real FreeRTOS port, tasks, queues and control code.
 * Only the peripherals below are simulated. No physical ports are opened. */
#include "FreeRTOS.h"
#include "task.h"
#include "yz_hardware.h"
#include "yz_runtime.h"
#include "board/drive/yz_bmi088.h"
#include "board/drive/yz_io.h"
#include "can.h"
#include "usart.h"
#include <stdio.h>
#include <string.h>

#define REG32(a) (*(volatile uint32_t *)(a))
uint32_t SystemCoreClock = 25000000u;
static volatile uint32_t ms;
static volatile bool running;
static uint8_t *dbus;
static CAN_TypeDef can_hw;
CAN_HandleTypeDef hcan1 = {.Instance = &can_hw}, hcan2;
UART_HandleTypeDef huart3;
static DMA_HandleTypeDef dma;
static unsigned frames, driven, dropped_log, imu_ok, imu_lost, irq, last_frame;
static uint32_t stop_flags;
static bool saw_hold, saw_turn, saw_fallback;

static void semi(unsigned op, const void *arg)
{
    register unsigned r0 __asm("r0") = op;
    register const void *r1 __asm("r1") = arg;
    __asm volatile("bkpt 0xab" : "+r"(r0), "+r"(r1) :: "memory");
}
static void finish(unsigned code) __attribute__((noreturn));
static void finish(unsigned code)
{
    const uint32_t block[] = {0x20026u, code};
    semi(0x20, block);
    for (;;) {}
}
void yz_panic(uint32_t code)
{
    __disable_irq();
    char line[128];
    snprintf(line, sizeof line, "FAIL code=%lu at ms=%lu cycles=%lu stage=%lu reason=%lu\n",
        (unsigned long)code, (unsigned long)ms, (unsigned long)yz_runtime_status.cycles,
        (unsigned long)yz_standalone_status.stage, (unsigned long)yz_standalone_status.reason);
    semi(4, line);
    finish(1);
}
#define CHECK(x) do { if (!(x)) yz_panic(__LINE__); } while (0)

void SysTick_Handler(void);
void SVC_Handler(void);
void PendSV_Handler(void);
static void fault(void) { yz_panic(9); }
static void fake_irq(void);
void Reset_Handler(void);
extern unsigned _estack;
__attribute__((section(".vectors"),used)) const uintptr_t vectors[] = {
    (uintptr_t)&_estack, (uintptr_t)Reset_Handler, (uintptr_t)fault, (uintptr_t)fault,
    (uintptr_t)fault, (uintptr_t)fault, (uintptr_t)fault, 0, 0, 0, 0,
    (uintptr_t)SVC_Handler, 0, 0, (uintptr_t)PendSV_Handler, (uintptr_t)SysTick_Handler,
    (uintptr_t)fake_irq
};

void Reset_Handler(void)
{
    REG32(0xe000ed88) |= 0xfu << 20; /* CP10 + CP11 */
    __asm volatile("dsb\nisb");
    SysTick_Handler();
    CHECK(ms == 1 && xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED);
    CHECK(yz_io_init());
    REG32(0xe000e400) = 0xff;
    char message[48];
    snprintf(message, sizeof message, "NVIC priority mask=%lx\n", (unsigned long)REG32(0xe000e400));
    semi(4, message);
    REG32(0xe000e400) = 0;
    yz_runtime_start(&hcan1, &hcan2);
    yz_panic(10);
}

uint32_t HAL_GetTick(void) { return ms; }
void HAL_IncTick(void)
{
    ++ms;
    if (running) REG32(0xe000e200) = 1; /* IRQ0, higher priority than SysTick. */
    if (ms > 2650) yz_panic(11);
}
void MX_DMA_Init(void) { dma.State = HAL_DMA_STATE_READY; }
void MX_USART3_UART_Init(void) { huart3.hdmarx = &dma; huart3.RxState = HAL_UART_STATE_READY; }
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *u) { return u == &huart3 ? HAL_OK : HAL_ERROR; }
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *u, uint8_t *data, uint16_t len)
{
    CHECK(u == &huart3 && len == 51);
    dbus = data;
    return HAL_OK;
}
unsigned HAL_UARTEx_GetRxEventType(const UART_HandleTypeDef *u) { (void)u; return 0; }
static void remote(bool enabled, int forward, int yaw)
{
    const int raw[] = {1024+yaw, 1024, 1024+forward, 1024, enabled ? 1493 : 151, 151};
    memset(dbus, 0, 25);
    dbus[0] = 0x0f;
    for (unsigned i = 0; i < 6; ++i) {
        for (unsigned j = 0; j < 11; ++j) {
            unsigned bit = i*11+j;
            if (raw[i] & (1u<<j)) dbus[1 + bit/8] |= 1u << (bit%8);
        }
    }
    HAL_UARTEx_RxEventCallback(&huart3, 25);
}
static void fake_irq(void)
{
    const unsigned t = ms;
    ++irq;
    if (t>=1490 && t<1640 && yz_standalone_status.imu_mode == YZ_IMU_HOLD) saw_hold = true;
    if (t>=1730 && t<1870 && yz_standalone_status.imu_mode == YZ_IMU_TURN) saw_turn = true;
    if (t==1660 && !yz_standalone_status.active) stop_flags |= 1;
    if (t==1900 && yz_standalone_status.reason == YZ_LINK) stop_flags |= 2;
    if (t==2120 && yz_standalone_status.trips == 2) stop_flags |= 4;
    if (t==2300 && yz_standalone_status.reason == YZ_RX_FAULT) stop_flags |= 8;
    if (t%10 == 0 && (t < 1780 || t >= 1940)) {
        bool arm = (t>=1450 && t<1640) || (t>=1700 && t<1940) ||
                   (t>=1990 && t<2150) || (t>=2190 && t<2330);
        int fwd = (t>=1490 && t<1640) || (t>=2030 && t<2150) || (t>=2220 && t<2330);
        remote(arm, fwd ? 380 : 0, t>=1730 && t<1940 ? 380 : 0);
    }
    const unsigned count = t == 2280 ? YZ_RX_DEPTH+7 : 4;
    for (unsigned i = 0; i < count; ++i) {
        YzRxFrame item = {.received_ms = t,
            .frame = {.bus = 1, .id = 0x201+(i%4), .dlc = 8, .data = {[6]=32}}};
        if (t == 2100 && i == 1) {
            item.frame.data[6] = 60;
            yz_rx_from_isr(&item);
            item.frame.data[6] = 32; /* The later normal frame must not hide the trip. */
        }
        yz_rx_from_isr(&item);
    }
}
bool yz_hw_listen(void)
{
    CHECK(xTaskGetSchedulerState() == taskSCHEDULER_RUNNING);
    REG32(0xe000e400) = 6u << (8-configPRIO_BITS);
    REG32(0xe000e100) = 1;
    running = true;
    return true;
}
bool yz_hw_bus_off(void) { return false; }
uint32_t yz_hw_cycles(void) { return 0; }
bool yz_board_imu_read(uint32_t now, YzImuSample *out)
{
    if (now >= 1540 && now < 1572) { ++imu_lost; return false; }
    *out = (YzImuSample){.stamp_ms = now, .accel_g = {0,0,1},
        .gyro_radps = {0,0, now >= 1490 && now < 1640 ? .07f : .01f}};
    ++imu_ok;
    return true;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef *c) { (void)c; return 3; }
uint32_t HAL_CAN_IsTxMessagePending(const CAN_HandleTypeDef *c, uint32_t index)
{ (void)c; (void)index; return 0; }
HAL_StatusTypeDef HAL_CAN_AbortTxRequest(CAN_HandleTypeDef *c, uint32_t mask)
{ (void)c; (void)mask; return HAL_OK; }

HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef *can, const CAN_TxHeaderTypeDef *hdr,
                                       const uint8_t *data, uint32_t *mailbox)
{
    CHECK(can == &hcan1 && hdr->StdId == 0x200 && hdr->DLC == 8 && !hdr->RTR && !hdr->IDE);
    bool active = false;
    for (int i = 0; i < 4; ++i) {
        const int16_t value = (int16_t)((data[2*i]<<8) | data[2*i+1]);
        CHECK(value <= 980 && value >= -980);
        active |= value != 0;
    }
    if (active) {
        CHECK((ms>=1490 && ms<1640) || (ms>=1730 && ms<1870) ||
              (ms>=2030 && ms<2100) || (ms>=2220 && ms<2280));
        ++driven;
        if (ms>=1548 && ms<1568) saw_fallback = true;
    }
    CHECK(!last_frame || (ms-last_frame >= 4 && ms-last_frame <= 8));
    last_frame = ms;
    ++frames;
    *mailbox = 1;
    can_hw.TSR = CAN_TSR_TXOK0;
    return HAL_OK;
}

bool yz_hw_log(const char *line, uint16_t length)
{
    CHECK(length && length == strlen(line));
    if (ms>=2400) {
        CHECK(irq > 2350 && frames >= 592 && driven > 70 && saw_hold && saw_turn && saw_fallback);
        CHECK(imu_ok > 580 && imu_lost == 8 && yz_runtime_status.rx_overruns == 7);
        CHECK(yz_runtime_status.control_free_words > 100 && yz_runtime_status.imu_free_words > 100 &&
              yz_runtime_status.report_free_words > 100 && yz_runtime_status.report_drops > 0);
        CHECK(yz_standalone_status.active == 0);
        char result[256];
        snprintf(result, sizeof result,
            "ms=%lu IRQ=%u CAN_TX=%u powered=%u IMU=%u lost=%u drops=%u stops=%lu "
            "stack_free_words=%lu/%lu/%lu\n", (unsigned long)ms, irq, frames, driven, imu_ok,
            imu_lost, dropped_log, (unsigned long)stop_flags,
            (unsigned long)yz_runtime_status.control_free_words,
            (unsigned long)yz_runtime_status.imu_free_words,
            (unsigned long)yz_runtime_status.report_free_words);
        semi(4, result);
        CHECK(stop_flags == 15);
        semi(4, "PASS real Cortex-M4 FreeRTOS scheduling, simulated board inputs and CAN capture\n");
        finish(0);
    }
    if (ms>=1470 && ms<1540) { ++dropped_log; return false; }
    return true;
}
