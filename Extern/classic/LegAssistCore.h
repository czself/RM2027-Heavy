#ifndef LP_CORE_H
#define LP_CORE_H
#include <stdbool.h>
#include <stdint.h>

/* TASK-025 MC02 无簧蹬腿联合测试核心（纯逻辑，可主机测试）
 * 后腿 CAN3：0=左 ID4，1=右 ID3；DM4340 MIT1 Master0；外部合成力矩：
 * MIT kp=0 kd=0，仅 t_ff（量化后校验），每侧独立硬限幅。
 * 相对水平几何参考（TASK-024/CODEX-024）：左 raw 34196、右 raw 29946；
 * 伸腿正向坐标 xL=(rawL-34196)*25/65535，xR=(29946-rawR)*25/65535（rad）。 */

#define LP_AXES 2u
#define LP_LEFT_ID   4u
#define LP_RIGHT_ID  3u
#define LP_LEFT_HOME_RAW  34196
#define LP_RIGHT_HOME_RAW 29946
#define LP_PMAX_RAD       12.5f
#define LP_COUNTS_PER_RAD 2621.4f /* 65535/(2*12.5) */
#define LP_DEG2RAD        0.017453292519943295f
#define LP_RAD2DEG        57.29577951308232f

#define LP_TEMP_FAULT_C          80u
#define LP_FB_TIMEOUT_US         60000u   /* RID9≈20ms，控制反馈陈旧 60ms 故障 */
#define LP_TX_PERIOD_US          2000u    /* 双腿交替 MIT 2ms（每腿 250Hz） */
#define LP_SPEED_RADPS           0.12f    /* 伸腿基准速度（TASK-025 初值） */
#define LP_LOWER_SPEED_RADPS     0.10f    /* 回落慢速 */
#define LP_ACCEL_RADPS2          0.40f    /* 参考加减速 */
#define LP_PRELOAD_MS            800u     /* 预载：力矩上限 0→设定档 */
#define LP_HOLD_MS               300u     /* 到位短时保持 0.2–0.5s 候选 */
#define LP_SETTLE_US             100000u  /* 到位误差/速度稳定 100ms */
#define LP_SETTLE_POS_RAD        (0.5f * LP_DEG2RAD) /* 到位候选 ≤0.5° */
#define LP_SETTLE_VEL_RADPS      0.05f
#define LP_UNLOAD_MS             500u     /* 平滑卸载力矩 0 */
#define LP_DISABLE_TIMEOUT_US    1000000u /* 双轴失能确认超时 */
#define LP_PRECHECK_TIMEOUT_US   500000u
#define LP_ENABLE_TIMEOUT_US     500000u
#define LP_SYNC_SLOW_RAD         (1.0f * LP_DEG2RAD)
#define LP_SYNC_STOP_RAD         (2.0f * LP_DEG2RAD)
#define LP_SYNC_FAULT_RAD        (3.0f * LP_DEG2RAD)
#define LP_NOPROGRESS_US         800000u  /* 负载上限附近约0.8s无有效位移停推进 */
#define LP_NOPROGRESS_VEL        0.02f
#define LP_LOWER_NOPROG_POS_RAD  0.015f /* 回落跟踪残差阈值约0.86° */
#define LP_SAT_FRAC              0.95f
#define LP_X_MIN_RAD             (-0.10f) /* 约-5.7°，容纳被动回落/机械端 */
#define LP_X_MAX_RAD             (0.85f)  /* 约48.7°，覆盖35°抬腿档 */
#define LP_TORQUE_LIMIT_MIN_NM   1.0f
#define LP_TORQUE_LIMIT_MAX_NM   25.0f    /* DM4340 MIT编码满量程28N·m以下的短时试验软件上限 */
#define LP_TORQUE_LIMIT_DEFAULT_NM 25.0f  /* 上台阶短时试验档，N·m */
#define LP_HIGH_TORQUE_FRAC      0.90f    /* 高力矩阈值=0.9*档位限幅 */
#define LP_HIGH_TORQUE_MS        8000u    /* 高力矩累计时间候选上限 */
#define LP_KP_NM_PER_RAD         120.0f
#define LP_KD_NM_PER_RADPS       6.0f
#define LP_KI_NM_PER_RAD_S       300.0f
#define LP_LOWER_REVERSE_MAX_NM  4.5f     /* 欠压排查档回落反向力矩上限，N·m */
#define LP_FF_BLEND_MS           500u     /* 回落由伸腿拟合前馈平滑过渡到回落拟合前馈(ms) */

enum { LP_ST_IDLE = 0, LP_ST_PRECHECK, LP_ST_ENABLE, LP_ST_PRELOAD, LP_ST_HOME, LP_ST_EXTEND,
       LP_ST_HOLD, LP_ST_LOWER, LP_ST_UNLOAD, LP_ST_DISABLING, LP_ST_DONE, LP_ST_FAULT };
enum { LP_FAULT_NONE = 0, LP_FAULT_FEEDBACK = 1, LP_FAULT_TEMP = 2, LP_FAULT_TORQUE = 3,
       LP_FAULT_SKEW = 4, LP_FAULT_STALL = 5, LP_FAULT_LIMIT = 6, LP_FAULT_ESTOP = 7,
       LP_FAULT_ATTITUDE = 8, LP_FAULT_DISABLE = 9, LP_FAULT_CONFIG = 10,
       LP_FAULT_STATUS = 11 };
enum { LP_END_NONE = 0, LP_END_COMPLETED = 1, LP_END_STOPPED = 2,
       LP_END_NOPROGRESS = 3, LP_END_SYNC = 4, LP_END_FAULT = 5 };
enum { LP_GEAR_COUNT = 8u };

typedef struct {
    uint16_t raw;
    float pos_rad;      /* raw物理角 rad */
    float x_rad;        /* 伸腿正向坐标 rad（相对水平参考） */
    float vel_radps;    /* 伸腿正向速度 rad/s */
    float torque_nm;    /* 反馈力矩（原始符号） */
    uint8_t status, tmos, trotor;
    bool valid;
    uint32_t last_fb_us;
} LpLeg;

typedef struct {
    uint8_t state, fault, end_reason, gear_idx;
    float gear_deg, x_target_rad, x_ref, v_ref, lower_target;
    float torque_limit_nm, eff_limit_nm;
    float ff_applied[2];
    float lower_min_limit_nm;
    uint32_t lower_noprog_us[2];
    uint32_t state_us, last_tick_us;
    float start_x[LP_AXES], x_peak[LP_AXES], v_peak[LP_AXES], torque_peak[LP_AXES];
    float settle_us, hold_us, preload_us, unload_us;
    float end_error_rad[LP_AXES];
    float torque_cmd[LP_AXES];
    float integral[LP_AXES];
    uint32_t torque_cmd_q[LP_AXES]; /* 量化后发送值（unsigned 12bit 编码复制） */
    LpLeg leg[LP_AXES];
    uint32_t no_progress_us[LP_AXES];
    uint32_t high_torque_us[LP_AXES];
    uint32_t disable_sent_mask;
    uint32_t disable_sent_us;
    uint32_t disable_sent_at[LP_AXES];
    bool disabled_ack[LP_AXES];
    bool attitude_valid;
    bool feedforward_enable; /* TASK-025 拟合前馈（默认开启） */
    bool hold_requested; /* 上位机 Shift 当前仍按住；为真时到达目标后保持支撑。 */
    float roll_rad, pitch_rad;
    uint32_t ticks;
} LpCore;

float lp_gear_deg(uint8_t idx);
float lp_raw_to_x(uint8_t side, uint16_t raw);
uint16_t lp_x_to_raw(uint8_t side, float x_rad);
float lp_quantize_torque_nm(float tq_nm);
/* 拟合前馈 N·m：side 0=左/1=右；lower=false 伸腿，true 回落；x_rad=实际伸腿角（相对水平，正向外） */
float lp_feedforward_nm(uint8_t side, bool lower, float x_rad);
void lp_set_feedforward(LpCore *c, bool on);
/** @brief 更新 Shift 持续状态；按下时保持蹬腿目标，松开后由调用方请求回落。
 * @param[in,out] c 已初始化的腿部控制状态。
 * @param[in] on 按住 Shift 时为 true，松开或通信失效时为 false。
 */
void lp_set_hold_requested(LpCore *c, bool on);
/** @brief 在回落阶段立即取消回落并从当前实测位置继续伸腿。
 * @param[in,out] c 已初始化且正在 LOWER 或 UNLOAD 的腿部状态。
 * @param[in] now_us 当前微秒时标。
 * @return 当前处于可反向伸腿阶段并已切换时为 true。
 */
bool lp_resume_raise(LpCore *c, uint32_t now_us);
bool lp_active(const LpCore *c);
const char *lp_state_name(uint8_t st);
const char *lp_fault_name(uint8_t f);

void lp_init(LpCore *c);
bool lp_start(LpCore *c, uint8_t gear_idx, float torque_limit_nm, uint32_t now_us);
void lp_feedback(LpCore *c, uint8_t side, uint16_t raw, float vel_radps, float torque_nm,
                 uint8_t status, uint8_t temp_mos, uint8_t temp_rotor,
                 uint32_t rx_us, uint32_t now_us);
void lp_on_enabled(LpCore *c, uint32_t now_us);
void lp_set_disable_sent(LpCore *c, uint8_t mask, uint32_t now_us);
void lp_request_stop(LpCore *c, uint32_t now_us);
void lp_request_estop(LpCore *c, uint32_t now_us);
bool lp_reset_fault(LpCore *c, uint32_t now_us);
void lp_set_attitude(LpCore *c, bool valid, float roll_rad, float pitch_rad);
void lp_tick(LpCore *c, uint32_t now_us);
#endif
