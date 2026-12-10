/**
 * @file safety_manager.h
 * @brief Pure-C Fail-Closed chassis safety state machine and audio/visual priority
 *        arbiter (remote SOS, UART watchdog, battery undervoltage).
 *        零 HAL 依赖的纯 C 故障安全（Fail-Closed）底盘安全状态机与声光报警优先级仲裁器。
 */

#ifndef IIR_APP_SAFETY_SAFETY_MANAGER_H
#define IIR_APP_SAFETY_SAFETY_MANAGER_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Default severe battery undervoltage lockout threshold in millivolts (20.5 V).
 *  默认电池严重欠压停机保护阈值（20500 mV）。 */
#define IIR_SAFETY_DEFAULT_UNDERVOLT_MV 20500u


/**
 * @brief Bitmask flags written to status_frame.stop_flag to report local lockout causes.
 *        写入上行状态帧 stop_flag 字段的本地安全停机原因位掩码。
 */
typedef enum {
    /** All local safety invariants satisfied; motor output permitted.
     *  全部本地安全条件满足，允许电机输出。 */
    IIR_SAFETY_STOP_NONE = 0u,

    /** Hardware enable switch (PE4) switched LOW (E-stop active).
     *  硬件使能开关（PE4）拉低触发急停。 */
    IIR_SAFETY_STOP_PE4_ESTOP = (1u << 0),

    /** Physical SOS button (PE5) latched or remote SET_SOS(1) active.
     *  物理 SOS 按钮（PE5）锁存或上位机远程 SET_SOS(1) 报警激活。 */
    IIR_SAFETY_STOP_SOS = (1u << 1),

    /** Host USART3 speed command watchdog exceeded 500 ms timeout.
     *  上位机 USART3 速度指令看门狗超时（> 500 ms）。 */
    IIR_SAFETY_STOP_UART_TIMEOUT = (1u << 2),

    /** Battery voltage dropped below the severe undervoltage lockout threshold.
     *  电池组电压低于严重欠压保护阈值。 */
    IIR_SAFETY_STOP_UNDERVOLT = (1u << 3),

    /** D50A RS485 motor driver reported overcurrent, overtemp, overvoltage, or undervoltage.
     *  D50A 电机驱动器通过 RS485 上报过流、过温、过压或欠压故障。 */
    IIR_SAFETY_STOP_D50A_FAULT = (1u << 4),

    /** Host requested an immediate motor stop.
     *  上位机请求立即切断电机输出。 */
    IIR_SAFETY_STOP_HOST = (1u << 5)
} IIR_SafetyStopReason;

/**
 * @brief RGB indicator display modes arbitrated by the safety manager.
 *        安全管理器仲裁的 RGB 状态指示灯显示模式枚举。
 */
typedef enum {
    /** Normal standby / UART timeout slow heartbeat indicator.
     *  正常待机或串口等待时的常规心跳模式。 */
    IIR_RGB_MODE_NORMAL_HEARTBEAT = 0,

    /** Motion enabled and all safety checks green.
     *  运动使能且全部本地安全门通过时的绿色常亮模式。 */
    IIR_RGB_MODE_GREEN_SOLID = 1,

    /** Recoverable warning (PE4 estop, UART timeout, undervoltage, D50A fault, or remote yellow).
     *  可恢复安全告警（PE4 急停、串口超时、欠压、D50A 故障或远程黄色告警）。 */
    IIR_RGB_MODE_WARN_YELLOW = 2,

    /** Highest-priority SOS high-frequency red strobe alarm.
     *  最高优先级 SOS 报警红灯高频爆闪模式。 */
    IIR_RGB_MODE_SOS_ALARM = 3,

    /** Auto-docking indicator (blue solid/pulse when healthy).
     *  自主回充对接状态蓝色指示模式。 */
    IIR_RGB_MODE_BLUE_DOCK = 4,

    /** Explicit RGB off override commanded via SET_LED_BEEP.
     *  经由 SET_LED_BEEP 显式关闭灯带模式。 */
    IIR_RGB_MODE_ALL_OFF = 5
} IIR_RgbMode;

/**
 * @brief Persistent local safety latch and remote indicator override state.
 *        本地安全锁存状态及上位机声光覆盖配置结构体。
 */
typedef struct {

    /** True while host SET_SOS(1) emergency stop is active.
     *  上位机下发 SET_SOS(1) 远程紧急报警期间为 true。 */
    bool remote_sos_active;

    /** Remote LED mode override (0 = automatic arbitration, 1..5 explicit override).
     *  上位机远程灯效覆盖模式（0 表示自动仲裁，1..5 为显式指定模式）。 */
    uint8_t remote_led_mode;

    /** Remote buzzer request when no higher-priority SOS alarm is active.
     *  上位机请求开启蜂鸣器（仅在未触发更高优先级 SOS 时生效）。 */
    bool remote_beep_active;

    /** Severe undervoltage lockout threshold in mV.
     *  电池严重欠压停机保护阈值（mV）。 */
    uint16_t undervolt_mv;

    /** Strobe/beep toggle half-period in milliseconds for SOS alarm cadence.
     *  SOS 高频声光报警的亮灭闪烁半周期（毫秒）。 */
    uint32_t alarm_blink_period_ms;
} IIR_SafetyState;

/**
 * @brief Per-cycle sampled hardware and link inputs evaluated by the safety manager.
 *        每个控制周期采集的硬件与通信链路安全输入快照。
 */
typedef struct {

    /** True when USART3 command watchdog has exceeded its timeout (> 500 ms).
     *  USART3 上位机指令看门狗已超时（> 500 ms）时为 true。 */
    bool uart_timed_out;

    /** Most recent host motion command is a stop frame.
     *  最近一帧上位机运动命令为锁停帧。 */
    bool host_stopped;

    /** Filtered battery pack voltage in millivolts (mV).
     *  经滑动滤波的当前电池电压，单位为毫伏（mV）。 */
    uint16_t battery_mv;


    /** True when auto-docking IR control is actively executing.
     *  当前正处于 CAN 自动回充红外对接控制态时为 true。 */
    bool docking_active;

    /** Current monotonic tick in milliseconds used to drive alarm cadence.
     *  当前单调毫秒时间戳，用于驱动声光报警闪烁节拍。 */
    uint32_t now_ms;
} IIR_SafetyInputs;

/**
 * @brief Deterministic safety decision output consumed by Motor_ApplyOutput and BSP indicators.
 *        供唯一 PWM 出口 Motor_ApplyOutput 及声光外设消费的确定性安全决策结果。
 */
typedef struct {
    /** True ONLY when every local Fail-Closed invariant passes.
     *  仅当全部本地故障安全红线均满足时为 true；否则必须立即切断电机 PWM。 */
    bool allow_motor_output;

    /** Non-zero bitmask of IIR_SafetyStopReason written directly into stop_flag.
     *  对应 IIR_SafetyStopReason 的停机原因位掩码，直接填入状态帧 stop_flag。 */
    uint8_t stop_reason_mask;

    /** True if physical or remote SOS alarm is currently active.
     *  物理 SOS 或远程 SOS 任一处于激活态时为 true。 */
    bool sos_active;

    /** Normalized safety_flags byte transmitted in the 11-byte extended telemetry frame.
     *  用于 11 字节扩展遥测帧传输的归一化 safety_flags 字节。 */
    uint8_t safety_flags_byte;

    /** Arbitrated RGB indicator mode.
     *  经优先级仲裁后的目标 RGB 指示灯模式。 */
    IIR_RgbMode rgb_mode;

    /** Final RGB red channel output state after strobe modulation.
     *  经过爆闪节拍调制后的红色通道开关输出状态。 */
    bool rgb_red;

    /** Final RGB green channel output state.
     *  经过仲裁与调制后的绿色通道开关输出状态。 */
    bool rgb_green;

    /** Final RGB blue channel output state.
     *  经过仲裁与调制后的蓝色通道开关输出状态。 */
    bool rgb_blue;

    /** Final buzzer output state on PD11 (SOS siren has highest priority).
     *  PD11 蜂鸣器最终输出状态（SOS 报警声音具有最高优先级）。 */
    bool buzzer_active;
} IIR_SafetyDecision;

/**
 * @brief Initialize the safety manager state with Fail-Closed defaults.
 *        以故障安全默认值初始化安全管理器状态。
 */
void IIR_Safety_Init(IIR_SafetyState *state, uint16_t undervolt_mv);

/**
 * @brief Apply remote SET_SOS(active) command from host bridge.
 *        处理上位机下发的远程 SET_SOS(active) 报警置位与复位指令。
 */
void IIR_Safety_SetRemoteSos(IIR_SafetyState *state, bool active);

/**
 * @brief Set remote LED and buzzer indicator override via SET_LED_BEEP.
 *        通过上位机 SET_LED_BEEP 指令设置声光提示覆盖模式（优先级低于 SOS）。
 */
void IIR_Safety_SetLedBeepOverride(IIR_SafetyState *state, uint8_t mode, bool beep_enable);

/**
 * @brief Evaluate all local safety invariants and audio/visual outputs for one tick.
 *        评估单周期全部本地安全红线并生成电机使能与声光控制输出。
 */
IIR_SafetyDecision IIR_Safety_Evaluate(const IIR_SafetyState *state,
                                       const IIR_SafetyInputs *inputs);

/** Target wheel speed tolerance (m/s) considered stationary for ISP entry.
 *  允许进入 ISP 刷写模式的四轮目标速度静止容差（m/s）。 */
#define IIR_SAFETY_ISP_TARGET_ZERO_MPS 0.0001f

/** Measured wheel speed tolerance (m/s) considered stationary for ISP entry.
 *  允许进入 ISP 刷写模式的四轮实测速度静止容差（m/s，容忍 1 脉冲边沿抖动）。 */
#define IIR_SAFETY_ISP_MEAS_ZERO_MPS 0.002f

/**
 * @brief Rejection bitmask returned by IIR_Safety_CheckEnterIsp when chassis is unsafe to reset.
 *        底盘不满足安全进 ISP 条件时由 IIR_Safety_CheckEnterIsp 返回的拒绝原因位掩码。
 */
typedef enum {
    IIR_ISP_REJECT_NONE          = 0u,
    IIR_ISP_REJECT_TARGET_SPEED  = (1u << 0),
    IIR_ISP_REJECT_MEAS_SPEED    = (1u << 1),
    IIR_ISP_REJECT_PWM_NONZERO   = (1u << 2),
    IIR_ISP_REJECT_SOS_ACTIVE    = (1u << 3),
    IIR_ISP_REJECT_DOCK_ACTIVE   = (1u << 4),
    IIR_ISP_REJECT_INVALID_INPUT = (1u << 5)
} IIR_IspRejectReason;

/**
 * @brief Chassis motion and safety snapshot evaluated before soft-resetting into ST ROM ISP.
 *        软复位进入 ST 系统 ROM ISP 前需要校验的底盘运动与安全状态快照。
 */
typedef struct {
    float target_wheel_mps[4];
    float measured_wheel_mps[4];
    uint16_t pwm_counts[4];
    int16_t applied_pwm[4];
    bool sos_active;
    bool docking_motion_active;
} IIR_IspCheckInputs;

/**
 * @brief Verify that the chassis is completely stationary and safe to reset into ROM ISP.
 *        校验底盘是否完全静止且无 SOS/自动回充运动，满足进入系统 ROM ISP 的全部安全条件。
 *
 * @return IIR_ISP_REJECT_NONE (0) if safe to enter ISP; non-zero IIR_IspRejectReason bitmask otherwise.
 *         全部安全条件满足返回 0（IIR_ISP_REJECT_NONE）；否则返回非零拒绝原因位掩码。
 */
uint8_t IIR_Safety_CheckEnterIsp(const IIR_SafetyState *state,
                                 const IIR_IspCheckInputs *inputs);

#ifdef __cplusplus
}
#endif

#endif /* IIR_APP_SAFETY_SAFETY_MANAGER_H */
