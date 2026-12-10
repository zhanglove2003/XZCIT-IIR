/**
 * @file test_control.c
 * @brief Host unit tests for incremental PI, velocity smoother, low-speed
 *        compensation, and the unique Motor_ApplyOutput safety gate.
 *        增量式 PI、速度平滑器、低速非线性补偿及唯一电机 PWM 出口门禁单元测试。
 */

#include "motor_control.h"
#include "motor/bsp_motor.h"

#include <assert.h>
#include <math.h>
#include <stdio.h>

#define EPS 1e-3f

/* Board GPIO instances referenced by the mock pin map in tests/firmware_unit/mocks/main.h.
 * tests/firmware_unit/mocks/main.h 引脚映射引用的板级 GPIO 实例。 */
GPIO_TypeDef iir_test_gpio_a;
GPIO_TypeDef iir_test_gpio_b;
GPIO_TypeDef iir_test_gpio_c;
GPIO_TypeDef iir_test_gpio_d;
GPIO_TypeDef iir_test_gpio_e;

/* Minimal HAL stubs required by the real bsp_motor.c under host test.
 * 宿主机测试下真实 bsp_motor.c 所需的最小 HAL 桩函数。 */
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *htim, uint32_t channel)
{
    (void)htim;
    (void)channel;
    return HAL_OK;
}

void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pin, GPIO_PinState state)
{
    (void)port;
    (void)pin;
    (void)state;
}

GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin)
{
    (void)port;
    (void)pin;
    return GPIO_PIN_SET;
}

/* Capture buffer written by the mock hardware PWM driver callback.
 * 模拟硬件 PWM 驱动回调写入的捕获缓冲区与调用计数。 */
static int16_t s_mock_hw_pwm[IIR_MOTOR_CHANNEL_COUNT] = {0, 0, 0, 0};
static int s_mock_hw_calls = 0;

static void mock_hw_driver(const int16_t pwm[IIR_MOTOR_CHANNEL_COUNT])
{
    s_mock_hw_calls++;
    for (uint32_t i = 0u; i < IIR_MOTOR_CHANNEL_COUNT; ++i) {
        s_mock_hw_pwm[i] = pwm[i];
    }
}

static void test_incremental_pi(void)
{
    const IIR_PiConfig cfg = IIR_Pi_DefaultConfig();
    IIR_PiState st;
    IIR_Pi_Init(&st);

    /* Positive velocity error drives positive PWM and saturates cleanly at output_limit.
     * 正向速度误差驱动正向 PWM 输出，并在 output_limit 处平稳饱和。 */
    float pwm = 0.0f;
    for (int i = 0; i < 80; ++i) {
        pwm = IIR_Pi_Update(&cfg, &st, 1.0f, 0.0f);
    }
    assert(fabsf(cfg.output_limit - (float)IIR_MOTOR_MAX_PWM) <= EPS);
    assert(fabsf(pwm - cfg.output_limit) <= EPS);

    /* Anti-windup check: once saturated, continued positive error must not accumulate excess
     * hidden integral, and a tiny negative error immediately pulls output below the ceiling.
     * 抗饱和测试：输出饱和后继续输入正向误差不得继续累积无用积分，出现微弱负误差时输出应立即回落。 */
    for (int i = 0; i < 50; ++i) {
        pwm = IIR_Pi_Update(&cfg, &st, 1.3f, 0.0f);
        assert(fabsf(pwm - (float)IIR_MOTOR_MAX_PWM) <= EPS);
    }
    const float pulled_back = IIR_Pi_Update(&cfg, &st, 0.5f, 0.6f);
    assert(pulled_back < (float)IIR_MOTOR_MAX_PWM);

    /* Even if a caller supplies output_limit > IIR_MOTOR_MAX_PWM, effective limit stays bounded.
     * 即使调用方传入超出 IIR_MOTOR_MAX_PWM 的上限，有效限幅仍严格受 IIR_MOTOR_MAX_PWM 约束。 */
    IIR_PiConfig over_cfg = cfg;
    over_cfg.output_limit = 25000.0f;
    IIR_Pi_Reset(&st);
    for (int i = 0; i < 80; ++i) {
        pwm = IIR_Pi_Update(&over_cfg, &st, 1.3f, 0.0f);
    }
    assert(fabsf(pwm - (float)IIR_MOTOR_MAX_PWM) <= EPS);

    /* Reset clears accumulated output and previous error.
     * 复位操作必须清除累积输出与上一拍误差记忆。 */
    IIR_Pi_Reset(&st);
    assert(fabsf(st.output) <= EPS && fabsf(st.prev_error) <= EPS);

    /* Negative target drives negative PWM and NaN fails closed to zero.
     * 反向目标产生负向 PWM；遇到 NaN 输入时必须故障安全归零。 */
    pwm = IIR_Pi_Update(&cfg, &st, -0.5f, 0.0f);
    assert(pwm < 0.0f);
    pwm = IIR_Pi_Update(&cfg, &st, NAN, 0.0f);
    assert(fabsf(pwm) <= EPS && fabsf(st.output) <= EPS);
}

static void test_velocity_smoother(void)
{
    IIR_SmootherState sm;
    IIR_Smoother_Reset(&sm);

    /* Rate-limited stepping moves toward target by at most max_step per call.
     * 斜率限幅模式下每次步进不得超过 max_step。 */
    assert(fabsf(IIR_Smoother_Step(&sm, 1.0f, 0.25f, false) - 0.25f) <= EPS);
    assert(fabsf(IIR_Smoother_Step(&sm, 1.0f, 0.25f, false) - 0.50f) <= EPS);
    assert(fabsf(IIR_Smoother_Step(&sm, -1.0f, 0.25f, false) - 0.25f) <= EPS);

    /* Bypass mode jumps directly to target (used during precision IR docking).
     * 旁路模式直接追踪目标速度（用于红外自动回充精对接阶段）。 */
    assert(fabsf(IIR_Smoother_Step(&sm, 0.42f, 0.05f, true) - 0.42f) <= EPS);
}

static void test_low_speed_compensation(void)
{
    const IIR_LowSpeedCompConfig cfg = IIR_Control_DefaultLowSpeedConfig();

    /* Inside stop deadband must return 0.0f.
     * 处于静止死区内时输出必须严格为零。 */
    assert(fabsf(IIR_Control_CompensateLowSpeed(&cfg, 0.0f, 200.0f)) <= EPS);
    assert(fabsf(IIR_Control_CompensateLowSpeed(&cfg, 0.002f, 200.0f)) <= EPS);

    /* Ultra-low speed 0.01 m/s receives full directional stiction feedforward.
     * 0.01 m/s 极低速段应叠加完整的正向静摩擦前馈。 */
    const float pos_comp = IIR_Control_CompensateLowSpeed(&cfg, 0.01f, 100.0f);
    assert(fabsf(pos_comp - (100.0f + cfg.static_ff_pwm)) <= EPS);

    const float neg_comp = IIR_Control_CompensateLowSpeed(&cfg, -0.01f, -100.0f);
    assert(fabsf(neg_comp - (-100.0f - cfg.static_ff_pwm)) <= EPS);

    /* High cruising speed above low_speed_threshold_mps receives zero feedforward offset.
     * 高于低速补偿阈值的巡航速度段不叠加额外前馈。 */
    const float high_comp = IIR_Control_CompensateLowSpeed(&cfg, 0.8f, 2500.0f);
    assert(fabsf(high_comp - 2500.0f) <= EPS);

    /* Saturated output never exceeds output_limit.
     * 补偿叠加后仍必须受限于全局 output_limit。 */
    const float clamped = IIR_Control_CompensateLowSpeed(&cfg, 0.01f, (float)IIR_MOTOR_MAX_PWM - 100.0f);
    assert(fabsf(clamped - cfg.output_limit) <= EPS);
}

static void test_motor_apply_output_gate(void)
{
    Motor_RegisterOutputDriver(mock_hw_driver, 6900);
    s_mock_hw_calls = 0;

    const int16_t req[IIR_MOTOR_CHANNEL_COUNT] = { 1200, -8000, 9000, -450 };
    int16_t readback[IIR_MOTOR_CHANNEL_COUNT] = { 0 };

    /* Fail-Closed check: safety_allow == false must force all 4 PWM channels to 0.
     * 故障安全门控测试：safety_allow 为 false 时必须强制四路 PWM 全为零。 */
    Motor_ApplyOutput(req, false);
    assert(s_mock_hw_calls == 1);
    Motor_GetLastAppliedOutput(readback);
    for (uint32_t i = 0u; i < IIR_MOTOR_CHANNEL_COUNT; ++i) {
        assert(s_mock_hw_pwm[i] == 0);
        assert(readback[i] == 0);
    }

    /* NULL pointer check also fails closed to zero.
     * 传入空指针同样必须故障安全归零。 */
    Motor_ApplyOutput(NULL, true);
    assert(s_mock_hw_calls == 2);
    for (uint32_t i = 0u; i < IIR_MOTOR_CHANNEL_COUNT; ++i) {
        assert(s_mock_hw_pwm[i] == 0);
    }

    /* Authorized output clamps symmetrically within [-6900, +6900].
     * 授权输出时四路 PWM 必须对称限幅在 [-6900, +6900] 范围内。 */
    Motor_ApplyOutput(req, true);
    assert(s_mock_hw_calls == 3);
    assert(s_mock_hw_pwm[0] == 1200);
    assert(s_mock_hw_pwm[1] == -6900);
    assert(s_mock_hw_pwm[2] == 6900);
    assert(s_mock_hw_pwm[3] == -450);

    Motor_GetLastAppliedOutput(readback);
    assert(readback[1] == -6900 && readback[2] == 6900);
}

static void test_motor_slew_rate_and_safety_instant_zero(void)
{
    /* Verify 16000 ceiling, per-tick slew-rate limit during normal acceleration, and instant
     * zeroing bypassing slew limit on safety stop (safety_allow == false).
     * 验证 16000 上限钳位、正常加速受 PWM 单拍斜率限幅约束，以及安全停机时无视斜率限幅瞬间归零。 */
    assert(IIR_MOTOR_MAX_PWM == 16000);
    Motor_RegisterOutputDriver(mock_hw_driver, (int16_t)IIR_MOTOR_MAX_PWM);
    Motor_SetPwmSlewLimit(IIR_MOTOR_DEFAULT_PWM_SLEW_STEP);
    s_mock_hw_calls = 0;

    const int16_t full_step[IIR_MOTOR_CHANNEL_COUNT] = { 18000, -18000, 16000, 350 };
    Motor_ApplyOutput(full_step, true);
    assert(s_mock_hw_calls == 1);
    assert(s_mock_hw_pwm[0] == IIR_MOTOR_DEFAULT_PWM_SLEW_STEP);
    assert(s_mock_hw_pwm[1] == -IIR_MOTOR_DEFAULT_PWM_SLEW_STEP);
    assert(s_mock_hw_pwm[2] == IIR_MOTOR_DEFAULT_PWM_SLEW_STEP);
    assert(s_mock_hw_pwm[3] == 350);

    Motor_ApplyOutput(full_step, true);
    assert(s_mock_hw_pwm[0] == 2 * IIR_MOTOR_DEFAULT_PWM_SLEW_STEP);
    assert(s_mock_hw_pwm[1] == -2 * IIR_MOTOR_DEFAULT_PWM_SLEW_STEP);
    assert(s_mock_hw_pwm[2] == 2 * IIR_MOTOR_DEFAULT_PWM_SLEW_STEP);
    assert(s_mock_hw_pwm[3] == 350);

    /* Ramp all the way up and confirm 16000 ceiling clamp.
     * 继续斜坡加速至满量程并验证严格钳位在 16000 上限。 */
    for (int i = 0; i < 30; ++i) {
        Motor_ApplyOutput(full_step, true);
    }
    assert(s_mock_hw_pwm[0] == 16000);
    assert(s_mock_hw_pwm[1] == -16000);
    assert(s_mock_hw_pwm[2] == 16000);
    assert(s_mock_hw_pwm[3] == 350);

    /* Safety stop / E-stop / SOS must bypass slew-rate limit and zero immediately in one call.
     * 安全停机 / 急停 / SOS 分支必须绕过斜率限幅，单拍瞬间将四路 PWM 归零。 */
    Motor_ApplyOutput(full_step, false);
    int16_t readback[IIR_MOTOR_CHANNEL_COUNT] = { 1, 1, 1, 1 };
    Motor_GetLastAppliedOutput(readback);
    for (uint32_t i = 0u; i < IIR_MOTOR_CHANNEL_COUNT; ++i) {
        assert(s_mock_hw_pwm[i] == 0);
        assert(readback[i] == 0);
    }
}

static void test_motor_ccr_readback_matches_wheel_mapping(void)
{
    TIM_TypeDef tim = {0};
    TIM_HandleTypeDef htim = {0};
    tim.ARR = 16799u;
    htim.Instance = &tim;

    assert(BSP_Motor_Init(&htim, (int16_t)IIR_MOTOR_MAX_PWM));
    Motor_SetPwmSlewLimit(0);

    const int16_t wheel_pwm[IIR_MOTOR_CHANNEL_COUNT] = {100, 200, 300, 400};
    Motor_ApplyOutput(wheel_pwm, true);

    /* Write mapping must stay A=CCR4, B=CCR3, C=CCR2, D=CCR1.
     * 写入映射必须保持 A=CCR4、B=CCR3、C=CCR2、D=CCR1。 */
    assert(tim.CCR4 == 100u);
    assert(tim.CCR3 == 200u);
    assert(tim.CCR2 == 300u);
    assert(tim.CCR1 == 400u);

    /* Readback must preserve the same wheel order instead of raw CCR1..CCR4.
     * 读回必须保持相同轮位顺序，而不是原始 CCR1..CCR4 顺序。 */
    uint16_t readback[IIR_MOTOR_CHANNEL_COUNT] = {0u, 0u, 0u, 0u};
    BSP_Motor_ReadCcr(readback);
    for (uint32_t i = 0u; i < IIR_MOTOR_CHANNEL_COUNT; ++i) {
        assert(readback[i] == (uint16_t)wheel_pwm[i]);
    }

    const int16_t reverse_pwm[IIR_MOTOR_CHANNEL_COUNT] = {-100, -200, -300, -400};
    Motor_ApplyOutput(reverse_pwm, true);
    BSP_Motor_ReadCcr(readback);
    assert(readback[0] == 100u);
    assert(readback[1] == 200u);
    assert(readback[2] == 300u);
    assert(readback[3] == 400u);
}

int main(void)
{
    test_incremental_pi();
    test_velocity_smoother();
    test_low_speed_compensation();
    test_motor_apply_output_gate();
    test_motor_slew_rate_and_safety_instant_zero();
    test_motor_ccr_readback_matches_wheel_mapping();
    printf("test_control: ALL PASSED\n");
    return 0;
}
