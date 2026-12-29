# Connection 目录归并与验证记录

2026-12-25，按用户要求将双板通信相关源码集中到项目根目录 `Connection/`。

## 移动范围

| 原位置 | 当前文件 |
| --- | --- |
| Applacation/Board | Connection/HeavyBoard、LowerBoard、UpperBoard 及初始化接口说明 |
| TWO_Borad_Connect | Connection/Two_Board、Two_Board_Service 及 CAN3 协议说明 |
| Letter | Connection/Board_Diagnostics 及诊断字段说明 |
| Core/Inc/Board_Config.h | Connection/Board_Config.h |

原目录在移动完成后删除。公共三路 CAN 收发、设备路由和 UART 缓冲继续保留在 `Extern/Common/`。历史资料仍使用 `Connection_area/`。

## 构建与接口

- CubeIDE 两种配置的源目录和头文件路径均已改为 Connection。
- PlatformIO 两个环境与主机回归脚本均已同步更新路径。
- main 的 USER CODE 区只更新 HeavyBoard 头文件引用，初始化与轮询接口保持不变。
- `.ioc`、外设源码、链接脚本与协议行为未变，所有公共函数名保持不变。
- README、模块说明、工程进度和 AGENTS 约定均已同步。

## 验证

六组主机测试通过。CubeIDE 1.19.0 Debug/板1、Release/板2均为 0 错误、0 警告。PlatformIO 两角色使用本机 ststm32 20.1.0 构建通过，工程锁定的 20.0.0 配置未修改，也未重新验证。

```bash
bash trash_can/HOST_BACK_TEST/Dual_Board/Python/run_host_tests.sh
bash scripts/Python/check.sh --platform ststm32@20.1.0
bash scripts/Python/build_cubeide.sh
```

[构建与检查输出](验证记录/20261225Connection目录归并/)。历史验证记录保持原版本和原路径含义，没有回写旧日志。

本次没有烧录或实板测试，电机运动输出仍关闭。
