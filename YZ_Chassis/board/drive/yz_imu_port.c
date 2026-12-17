#include "yz_bmi088.h"

#if YZ_CHASSIS_IMU
#include "spi.h"

#if !YZ_STANDALONE_WHEELS || YZ_DAP_KEYBOARD
#error "The BMI088 port is only integrated with the standalone ET08 chassis."
#endif

/* 只读诊断。任何字段均不用于放行电机。 */
volatile struct {
    uint32_t startup, result, samples, failures, peak_cycles, last_ms;
} yz_imu_io;
static volatile uint32_t edges, edge_ms;
static uint32_t consumed, start_cycles, budget;
static bool online, sampling;

void HAL_GPIO_EXTI_Callback(uint16_t pin)
{
    if (pin == GPIO_PIN_5) {
        edge_ms = HAL_GetTick();
        ++edges;
    }
}

/* SPI1 APB2 / 16。运行中三个事务共用 120 us 时限，绝不逐字节等 HAL 毫秒超时。
 * 即使 SWD 关闭了周期计数器，单字节轮询仍有有限次数。 */
static bool wait_flag(uint32_t mask, uint32_t value)
{
    for (unsigned i = 0; i < 256; ++i) {
        const uint32_t sr = SPI1->SR;
        if ((sr & (SPI_SR_MODF | SPI_SR_OVR)) || DWT->CYCCNT - start_cycles > budget)
            return false;
        if ((sr & mask) == value) return true;
    }
    return false;
}

static bool transfer(bool gyro, uint8_t *bytes, unsigned size)
{
    if (!sampling) start_cycles = DWT->CYCCNT;
    GPIO_TypeDef *port = gyro ? GPIOB : GPIOA;
    const uint16_t cs = gyro ? GPIO_PIN_0 : GPIO_PIN_4;
    port->BSRR = (uint32_t)cs << 16;
    bool ok = true;
    for (unsigned i = 0; i < size; ++i) {
        if (!wait_flag(SPI_SR_TXE, SPI_SR_TXE)) { ok = false; break; }
        *(__IO uint8_t *)&SPI1->DR = bytes[i];
        if (!wait_flag(SPI_SR_RXNE, SPI_SR_RXNE)) { ok = false; break; }
        bytes[i] = *(__IO uint8_t *)&SPI1->DR;
    }
    if (ok) ok = wait_flag(SPI_SR_BSY, 0);
    port->BSRR = cs;
    if (!ok) __HAL_SPI_CLEAR_OVRFLAG(&hspi1);
    return ok;
}

static const YzBmiBus bus = {transfer, HAL_Delay};

void yz_board_imu_init(void)
{
    /* 仅在启动、CAN 和遥控接收尚未开始时执行。 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_GPIOC_CLK_ENABLE();
    GPIOA->BSRR = GPIO_PIN_4;
    GPIOB->BSRR = GPIO_PIN_0;
    GPIO_InitTypeDef gpio = {.Pin = GPIO_PIN_4, .Mode = GPIO_MODE_OUTPUT_PP,
        .Pull = GPIO_NOPULL, .Speed = GPIO_SPEED_FREQ_HIGH};
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_0;
    HAL_GPIO_Init(GPIOB, &gpio);
    MX_SPI1_Init();
    __HAL_SPI_ENABLE(&hspi1);
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    budget = (SystemCoreClock / 1000000u) * 120u;
    const YzBmiResult result = yz_bmi_init(&bus);
    yz_imu_io.startup = result;
    online = result == YZ_BMI_OK;
    if (!online) return;
    gpio.Pin = GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_IT_RISING;
    gpio.Pull = GPIO_PULLDOWN;
    HAL_GPIO_Init(GPIOC, &gpio);
    __HAL_GPIO_EXTI_CLEAR_IT(GPIO_PIN_5);
    HAL_NVIC_SetPriority(EXTI9_5_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(EXTI9_5_IRQn);
    sampling = true;
}

bool yz_board_imu_read(uint32_t now, YzImuSample *out)
{
    if (!online) return false;
    start_cycles = DWT->CYCCNT;
    const uint32_t count = edges;
    const bool fresh = count != consumed && now - edge_ms <= 4u;
    consumed = count;
    const YzBmiResult result = yz_bmi_read(&bus, fresh, now, out);
    const uint32_t cycles = DWT->CYCCNT - start_cycles;
    if (cycles > yz_imu_io.peak_cycles) yz_imu_io.peak_cycles = cycles;
    yz_imu_io.result = result;
    if (result != YZ_BMI_OK) {
        ++yz_imu_io.failures;
        return false;
    }
    ++yz_imu_io.samples;
    yz_imu_io.last_ms = now;
    return true;
}
#endif
