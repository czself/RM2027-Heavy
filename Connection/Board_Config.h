/**
  * @file    Board_Config.h
  * @brief   重装双 MC02 板角色与应用服务周期配置。
  */
#ifndef BOARD_CONFIG_H
#define BOARD_CONFIG_H                   /*!< 防止重复包含。 */

#define RM2027_ROLE_LOWER 1U              /*!< 板1，底盘控制板。 */
#define RM2027_ROLE_UPPER 2U              /*!< 板2，Pitch 与上装控制板。 */

/* 保留已有构建宏，缺少角色配置时由编译器报错。 */
#if !defined(MC02_DUAL_BOARD) || !defined(MC02_BOARD_ROLE)
#error "Define MC02_DUAL_BOARD and MC02_BOARD_ROLE in the build configuration"
#endif

#if MC02_BOARD_ROLE != RM2027_ROLE_LOWER && MC02_BOARD_ROLE != RM2027_ROLE_UPPER
#error "MC02_BOARD_ROLE must be 1 or 2"
#endif

#define RM2027_BOARD_ROLE MC02_BOARD_ROLE /*!< 当前镜像角色，沿用双板路由配置。 */

#define BOARD_CONTROL_PERIOD_US 1000U     /*!< 板级服务最小间隔，us。 */
#define BOARD_REPORT_PERIOD_US 500000U    /*!< 串口摘要最小间隔，us。 */

#ifndef IMU_HEATER_ENABLE
#define IMU_HEATER_ENABLE 0U             /*!< 板1正式镜像实际加热开关，0 只计算，1 允许 TIM3_CH4 输出。 */
#endif
#if IMU_HEATER_ENABLE != 0U && IMU_HEATER_ENABLE != 1U
#error "IMU_HEATER_ENABLE must be 0 or 1"
#endif

#endif /* BOARD_CONFIG_H */
