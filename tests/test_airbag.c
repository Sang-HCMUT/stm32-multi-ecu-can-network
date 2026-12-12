#include <stdio.h>
#include <assert.h>
#include "mock_hal.h"

extern void Airbag_Step(void);
extern void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h);

extern uint8_t is_crashed;
extern volatile uint8_t ext_throttle;
extern volatile uint8_t ext_brake;
extern volatile uint32_t ext_rpm;
extern CAN_TxHeaderTypeDef TxHeader;

static void test_airbag_crash_and_sniffer(void)
{
    Mock_Reset();
    TxHeader.StdId = 0x010U;
    TxHeader.DLC = 1U;
    TIM2->CCR1 = 65535U;

    /* 1. Normal 1.0g at 500 ms -> safe heartbeat 0x010[0], buzzer off */
    Mock_SetAccelG(0.0f, 0.0f, 1.0f);
    mock_tick_ms = 500U;
    Airbag_Step();
    assert(is_crashed == 0U);
    assert(TIM2->CCR1 == 65535U);
    assert(mock_can_tx_id == 0x010U);
    assert(mock_can_tx_data[0] == 0U);

    /* 2. I2C error should preserve old Ax/Ay/Az without false crash */
    mock_i2c_ok = false;
    mock_tick_ms = 520U;
    Airbag_Step();
    assert(is_crashed == 0U);
    mock_i2c_ok = true;

    /* 2b. 4.0g on one axis only (below the 5g threshold) -> no crash */
    Mock_SetAccelG(4.0f, 0.0f, 0.0f);
    mock_tick_ms = 540U;
    Airbag_Step();
    assert(is_crashed == 0U);
    assert(mock_can_tx_data[0] == 0U);

    /* 3. Single-axis impact > 5.0g (6.0g, within +/-8g range) -> buzzer ON (0) and 0x010[1] */
    Mock_SetAccelG(6.0f, 0.0f, 0.0f);
    mock_tick_ms = 600U;
    Airbag_Step();
    assert(is_crashed == 1U);
    assert(TIM2->CCR1 == 0U);
    assert(mock_can_tx_id == 0x010U);
    assert(mock_can_tx_data[0] == 1U);

    /* 4. After 5000 ms -> buzzer turns off (65535) while crash stays locked */
    mock_tick_ms = 5700U;
    Airbag_Step();
    assert(TIM2->CCR1 == 65535U);
    assert(mock_can_tx_data[0] == 1U);

    /* 5. Sniffer RX updates ext_throttle/brake from 0x100 and ext_rpm from 0x102 */
    uint8_t eps_d[3] = { 75U, 10U, 200U };
    Mock_InjectCanRx(0x100U, eps_d, 3U);
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
    assert(ext_throttle == 75U);
    assert(ext_brake == 10U);

    uint8_t abs_d[3] = { 0x01U, 0x2CU, 1U }; /* 300 RPM */
    Mock_InjectCanRx(0x102U, abs_d, 3U);
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
    assert(ext_rpm == 300U);

    printf("[PASS] test_airbag_crash_and_sniffer\n");
}

#undef main
int main(void)
{
    test_airbag_crash_and_sniffer();
    printf("All Airbag tests passed.\n");
    return 0;
}
