#include <stdio.h>
#include <assert.h>
#include "mock_hal.h"

extern void EPS_Step(void);
extern void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h);

extern volatile uint16_t adc_values[2];
extern volatile uint8_t log_emergency_pending;
extern volatile uint8_t eps_emergency_stop;
extern uint8_t is_idle_mode;
extern uint32_t last_active_time;
extern CAN_TxHeaderTypeDef TxHeader;

static void inject_airbag(uint8_t crash)
{
    uint8_t d[1] = { crash };
    Mock_InjectCanRx(0x010U, d, 1U);
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
}

static void test_eps_idle_and_crash_override(void)
{
    Mock_Reset();
    TxHeader.StdId = 0x100U;
    TxHeader.DLC = 3U;
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);

    /* 1. Active steering movement transmits 0x100 */
    adc_values[0] = 3000U;
    adc_values[1] = 0U;
    mock_tick_ms = 100U;
    EPS_Step();
    assert(is_idle_mode == 0U);
    assert(mock_can_tx_id == 0x100U);
    assert(mock_can_tx_dlc == 3U);

    /* 2. Crash 0x010[1] stops Servo PWM inside the ISR (no printf there) and forces throttle=0, brake=100 */
    inject_airbag(1U);
    assert(eps_emergency_stop == 1U);
    assert(mock_pwm_running[1][0] == false);
    assert(log_emergency_pending == 1U);   /* log deferred to EPS_Step */

    mock_tick_ms = 200U;
    EPS_Step();
    assert(log_emergency_pending == 0U);
    assert(mock_can_tx_id == 0x100U);
    assert(mock_can_tx_data[0] == 0U);
    assert(mock_can_tx_data[1] == 100U);

    /* 3. Recover 0x010[0] restarts Servo PWM, then 3s inactivity enters idle */
    inject_airbag(0U);
    assert(eps_emergency_stop == 0U);
    assert(mock_pwm_running[1][0] == true);

    last_active_time = 200U;
    mock_tick_ms = 3500U;
    EPS_Step();
    assert(is_idle_mode == 1U);
    assert(mock_pwm_running[1][0] == false);

    printf("[PASS] test_eps_idle_and_crash_override\n");
}

#undef main
int main(void)
{
    test_eps_idle_and_crash_override();
    printf("All EPS tests passed.\n");
    return 0;
}
