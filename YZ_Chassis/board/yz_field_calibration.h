#ifndef YZ_FIELD_CALIBRATION_H
#define YZ_FIELD_CALIBRATION_H

/* 本车独立实测值。更换支撑、气弹簧、负载或驱动配置后须重新核对。
 * 不能直接用寄存器编码量程、照片估计或仿真系数填入。所有 0 均未确认。
 * 每行四项按 CAN1 的 5、6、7、8。两项分别为左、右后腿。 */
#define YZ_FIELD_LIMITS { \
    .independent_cutoff=false, .catch_checked=false, .single_axes_checked=false, \
    .sync_checked=false, .load_checked=false, .support_checked=false, \
    .watchdog={0,0,0,0}, .watchdog_min_ms={0,0,0,0}, \
    .watchdog_test_ms={0,0,0,0}, .max_watchdog_ms=0, \
    .rotor_trip_rpm=0, .current_trip=0, .wheel_temp=0, .dm_temp={0,0,0,0}, \
    .torque_trip_nm={0,0,0,0}, .speed_trip_radps={0,0,0,0}, \
    .clearance_rad=0, .pair_travel_rad=0, .hold_drift_rad=0, \
    .load_min_nm={0,0}, .unload_max_nm={0,0}, \
    .release_span_rad={0,0}, .assist_limit_nm={0,0}, .assist_rate_nmps={0,0}, \
    .hold_ms=0, .phase_ms=0, .total_ms=0, .max_lateral_m=0, .max_yaw_rad=0 }
/* 仅先上收试验。未实测回程余量时保持锁定。 */
#define YZ_PAIR_UP_RETURN_MARGIN_RAD 0.0f
#define YZ_FIELD_SKEW_RAD          0.0f
#define YZ_FIELD_CRAWL_MPS         0.0f
#define YZ_FIELD_ACCEL_MPS2        0.0f
#define YZ_FIELD_PULLEY_RADPS      0.0f
#endif
