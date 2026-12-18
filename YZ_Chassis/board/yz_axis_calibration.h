#ifndef YZ_AXIS_CALIBRATION_H
#define YZ_AXIS_CALIBRATION_H
/* 只供专用单轴 SRAM 镜像。每次只编译一个 ID 和方向。
 * 超时、承托、间隙、角范围、短测时间、温度与增益来自该轴实测。
 * 本次未验收。禁止将主机测试向量或电机编码量程用作实车标定。 */
#define YZ_UNVERIFIED_AXIS(n) { \
    .limits={.id=(n),.direction=YZ_DM_DIRECTION,.temp_limit=0, \
        .timeout_raw=0,.duration_ms=0,.lower=0,.upper=0,.travel=0, \
        .max_speed=0,.trip_nm=0,.kp=0,.kd=0}, \
    .cutoff_checked=false,.watchdog_checked=false,.supported=false,.clearance_checked=false, \
    .earliest_ms=0,.latest_ms=0,.safe_exit_ms=0 }
#define YZ_AXIS_5 YZ_UNVERIFIED_AXIS(5)
#define YZ_AXIS_6 YZ_UNVERIFIED_AXIS(6)
#define YZ_AXIS_7 YZ_UNVERIFIED_AXIS(7)
#define YZ_AXIS_8 YZ_UNVERIFIED_AXIS(8)
#endif
