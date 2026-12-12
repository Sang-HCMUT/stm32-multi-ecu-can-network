#include <stdio.h>
#include <assert.h>
#include "mock_hal.h"

extern void ABS_Step(void);
extern void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin);
extern void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *h);

extern volatile uint32_t current_rpm_left;
extern volatile uint32_t current_rpm_right;
extern volatile uint8_t flag_emergency;
extern volatile uint8_t throttle_percent;
extern volatile uint8_t brake_percent;
extern volatile uint8_t abs_active;
extern volatile uint32_t last_eps_rx_tick;
extern volatile uint32_t can_rx_dlc_errors;
extern CAN_TxHeaderTypeDef txHeader;

static void reset_abs_state(void)
{
    Mock_Reset();
    txHeader.StdId = 0x102U;
    txHeader.DLC = 3U;
    flag_emergency = 0;
    throttle_percent = 0;
    brake_percent = 0;
    abs_active = 0;
    last_eps_rx_tick = 0;
    current_rpm_left = 0;
    current_rpm_right = 0;
}

static void inject_eps(uint8_t throttle, uint8_t brake)
{
    uint8_t d[3] = { throttle, brake, 128 };
    Mock_InjectCanRx(0x100U, d, 3U);
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
}

static void inject_eps_dlc(uint8_t throttle, uint8_t brake, uint8_t dlc)
{
    uint8_t d[3] = { throttle, brake, 128 };
    Mock_InjectCanRx(0x100U, d, dlc);
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
}

static void inject_airbag(uint8_t crash)
{
    uint8_t d[1] = { crash };
    Mock_InjectCanRx(0x010U, d, 1U);
    HAL_CAN_RxFifo0MsgPendingCallback(&hcan);
}

static void test_abs_can_timeout_and_crash_failsafe(void)
{
    reset_abs_state();

    /* 1. Valid EPS throttle command drives motor PWM > 0 */
    mock_tick_ms = 100U;
    inject_eps(80U, 0U);
    ABS_Step();
    assert(mock_tim3_regs.CCR3 > 0U);
    assert(mock_tim3_regs.CCR1 > 0U);

    /* 2. Stop EPS frames for > 1200 ms -> CAN timeout cuts all 4 PWM channels */
    mock_tick_ms = 1400U;
    ABS_Step();
    assert(mock_tim3_regs.CCR1 == 0U);
    assert(mock_tim3_regs.CCR2 == 0U);
    assert(mock_tim3_regs.CCR3 == 0U);
    assert(mock_tim3_regs.CCR4 == 0U);

    /* 3. Resume EPS, then inject Airbag crash 0x010[1] -> motor cut & recovery */
    mock_tick_ms = 1450U;
    inject_eps(80U, 0U);
    ABS_Step();
    assert(mock_tim3_regs.CCR3 > 0U);

    inject_airbag(1U);
    assert(flag_emergency == 1U);
    mock_tick_ms = 1470U;
    ABS_Step();
    assert(mock_tim3_regs.CCR1 == 0U);
    assert(mock_tim3_regs.CCR3 == 0U);

    inject_airbag(0U);
    assert(flag_emergency == 0U);

    printf("[PASS] test_abs_can_timeout_and_crash_failsafe\n");
}

static void test_abs_stutter_and_encoder_tx(void)
{
    reset_abs_state();

    /* Low RPM (< 100) + heavy brake (> 30%) -> 10 Hz ABS stutter */
    mock_tick_ms = 1520U;
    inject_eps(0U, 80U);
    HAL_GPIO_EXTI_Callback(GPIO_PIN_4);
    ABS_Step();
    /* At 1520 % 100 = 20 < 50 -> left wheel released (0), right wheel released (0) */
    assert(abs_active == 1U);
    assert(mock_tim3_regs.CCR3 == 0U);
    assert(mock_can_tx_id == 0x102U);

    mock_tick_ms = 1570U;
    ABS_Step();
    /* At 1570 % 100 = 70 >= 50 -> brake PWM applied (30%) */
    assert(mock_tim3_regs.CCR3 == (30U * 65535U) / 100U);
    assert(mock_tim3_regs.CCR1 == (30U * 65535U) / 100U);

    printf("[PASS] test_abs_stutter_and_encoder_tx\n");
}

static void test_abs_timeout_boundary(void)
{
    reset_abs_state();

    /* Last EPS frame at t = 3000 ms; timeout is "now - last > 1200" */
    mock_tick_ms = 3000U;
    inject_eps(80U, 0U);
    mock_tick_ms = 3010U;
    ABS_Step();
    assert(mock_tim3_regs.CCR3 > 0U);

    mock_tick_ms = 4199U;            /* 1199 ms of silence: still valid */
    ABS_Step();
    assert(mock_tim3_regs.CCR3 > 0U);

    /* Second scenario: the control loop runs every 10 ms, so use a fresh frame
       and a step that is >= 10 ms after the previous control step.
       Worst-case detection latency is therefore 1200 + 10 ms. */
    mock_tick_ms = 6000U;
    inject_eps(80U, 0U);
    mock_tick_ms = 6010U;
    ABS_Step();
    assert(mock_tim3_regs.CCR3 > 0U);

    mock_tick_ms = 7201U;            /* 1201 ms of silence: fail-safe */
    ABS_Step();
    assert(mock_tim3_regs.CCR1 == 0U && mock_tim3_regs.CCR3 == 0U);

    printf("[PASS] test_abs_timeout_boundary\n");
}

static void test_abs_rejects_bad_dlc_and_restores_primask(void)
{
    reset_abs_state();

    mock_tick_ms = 5000U;
    inject_eps(50U, 0U);
    assert(last_eps_rx_tick == 5000U);

    /* A 2-byte 0x100 frame is malformed: rejected, timeout not refreshed */
    mock_tick_ms = 5100U;
    can_rx_dlc_errors = 0U;
    inject_eps_dlc(90U, 0U, 2U);
    assert(can_rx_dlc_errors == 1U);
    assert(last_eps_rx_tick == 5000U);
    assert(throttle_percent == 50U);

    /* Pulse capture must restore the caller's interrupt mask state */
    mock_primask = 0U;
    mock_tick_ms = 5200U;
    ABS_Step();
    assert(mock_primask == 0U);
    mock_primask = 1U;
    mock_tick_ms = 5300U;
    ABS_Step();
    assert(mock_primask == 1U);
    mock_primask = 0U;

    printf("[PASS] test_abs_rejects_bad_dlc_and_restores_primask\n");
}

#undef main
int main(void)
{
    test_abs_can_timeout_and_crash_failsafe();
    test_abs_stutter_and_encoder_tx();
    test_abs_timeout_boundary();
    test_abs_rejects_bad_dlc_and_restores_primask();
    printf("All ABS tests passed.\n");
    return 0;
}
