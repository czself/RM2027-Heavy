# RoboMaster 2027 重装底盘 · 八电机控制与上阶仿真

一块 STM32F407 C 板通过 CAN1 控制四个麦克纳姆轮、两条前履带和两条后腿。平地移动主要靠四轮，上阶时还要协调履带牵引和后腿支撑。工程提供 [DAP 键鼠版](YZ_Chassis/README.md#dap-键鼠操作)和 ET08 遥控器版。

- **八轴如何协同。** [四连杆几何](YZ_Chassis/yz_geometry.c)描述后腿机构，[串级控制](YZ_Chassis/yz_cascade.c)逐轴处理编码器角度、位置偏差与速度目标。可用[精度对照工具](review/precision.md)比较八台电机的目标与反馈。
- **怎样复核上阶。** [离线仿真](YZ_Chassis/sim/)覆盖 100、150、200 mm 三档台阶。实车已完成八电机静态联检和四轮低速短测，**新版串级控制与带载上阶仍待实车验收**。

[接线与构建](YZ_Chassis/README.md) · [FreeRTOS 调度](YZ_Chassis/RTOS.md) · [上阶复核](review/README.md) · [标定表](YZ_Chassis/board/yz_calibration.h)

## 当前状态

**[重装 200 mm 试验包](YZ_Chassis/tools/step200/README.md)** 已分开单轴方向、双腿空载、承重回落和整车试阶。实车上阶只接受 200 mm，键鼠和遥控各有独立固件。已实测两侧履带分别正反转、后腿分别短距上收及 SA 撤销键鼠许可。下伸、双腿同步、带动力急停和上阶尚未验收。可在仓库根目录运行 `python3 -B YZ_Chassis/tools/step200/build_kit.py build/step200-kit` 离线编译并检查锁定包。

**R5 四轮遥控版** 已接入 [FreeRTOS 调度与调参指南](YZ_Chassis/RTOS.md)。用 `pio run -e cboard_yz_rtos` 编译。R5 保留 R4 的串级控制、IMU 和三档速度，尚未上板。

四轮速度 PI 已在架空和落地[低速短测](YZ_Chassis/tools/wheel_trial/README.md)中核对前进、后退、左转、右转。新版为八台电机分别计算角度纠偏与速度目标，已离线验证平地移动、慢动、绕桩和 100、150、200 mm 三档上阶。新版串级和带载上阶尚未实车验证。

**平地独立驾驶** 使用 [`cboard_yz_standalone`](YZ_Chassis/README.md#四轮独立驾驶)。从板载 Flash 启动，ET08 直接控制四个麦轮，逐轮执行角度 P 外环与速度 PI 内环。此版仅限流，不估算功率，禁用履带、后腿和上阶。

**R4 航向控制** 使用 [`cboard_yz_imu`](YZ_Chassis/IMU.md)。在 ET08 四轮版前增加 BMI088 航向保持和角速度反馈。已完成离线核验，待烧录和实车验证。

**默认静默监听。** 整车标定版的四轮、上阶和达妙共用反馈号三项核验开关均为 0。导轮承重和后轮登顶需要操作手分别确认。打滑时，电机反馈无法独立证明车轮已越过台沿。关停或故障失能会解除电机主动支撑。

## 离线验证

键鼠窗口默认连接本机仿真。窗口获得焦点后按 T 解锁，等到“平地行驶”再按住空格配合 WASD、Q/E 或鼠标右键横移。Esc 关停。键鼠上阶固定为 200 mm，关停时按 5 选档，按 T 解锁，再按住空格推进。导轮承重和后轮登顶各需停稳确认一次。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --target yz_keys -j 2
python3 -B YZ_Chassis/tools/keyboard.py
```

在仓库根目录执行。需要 CMake 3.16 及以上、C11 编译器和 Python 3。以下命令不会连接硬件。

```sh
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j 2
ctest --test-dir build --output-on-failure
./build/yz_sim drive
./build/yz_accuracy
./build/yz_sim --cascade step 200 build/axes.csv
python3 -B review/precision_view.py build/axes.csv build/axes.html
```

打开 `build/axes.html` 查看八台电机的速度与角度误差。下列命令保留原控制器的整车回放，CSV 格式与串级逐轴曲线不同。

```sh
./build/yz_sim drive build/drive.csv
./build/yz_sim slalom build/slalom.csv
for height in 100 150 200
do
    ./build/yz_sim step "$height" "build/$height.csv"
done
python3 -B YZ_Chassis/tools/replay.py build build/replay.html
```

用浏览器打开 `build/replay.html`。可选的三轮上下台试算需要在 Python 环境中安装 MuJoCo，详见[运行与验证](YZ_Chassis/README.md#运行与验证)。

## C 板构建

安装 PlatformIO Core 后，在仓库根目录编译。默认构建静默监听版。

```sh
pio run -e cboard_yz_standalone -j 2
```

| 目标 | 功能 |
| --- | --- |
| `cboard_yz_chassis` | CAN 静默监听，USART1 输出诊断信息 |
| `cboard_yz_standalone` | R3，CAN1 四轮独立驾驶 |
| `cboard_yz_rtos` | R5，FreeRTOS 调度的 ET08 四轮串级与 IMU 航向控制 |
| `cboard_yz_imu` | R4，四轮串级加底盘 IMU 航向和角速度闭环 |
| `cboard_yz_keyboard` | DAP 键鼠四轮低速驾驶，ET08 的 SA 负责关停和联锁 |
| `cboard_yz_manual` | [FreeRTOS 手动键鼠](YZ_Chassis/MANUAL.md)，四轮与履带分档，后腿只读观测 |
| `cboard_yz_pair_free` | DAP 双腿空载同步试验，仅允许后腿输出，未标定锁定 |
| `cboard_yz_pair_load` | DAP 双腿承重与回落试验，未标定锁定 |
| `cboard_yz_keyboard_full` | DAP 键鼠 200 mm 整车试验版，带 ET08 SA 联锁，当前标定下保持静默 |
| `cboard_yz_drive` | 整车标定版，含上阶状态机与输出保护，当前标定下保持静默 |

## 代码入口

| 模块 | 文件 |
| --- | --- |
| R5 启动与调度 | [F407 入口](YZ_Chassis/board/rtos/yz_f407.c)、[三个任务](YZ_Chassis/rtos/yz_runtime.c)、[控制周期](YZ_Chassis/app/yz_control.c) |
| 其余目标主循环 | [yz_main.c](YZ_Chassis/board/yz_main.c) |
| 遥控和上阶控制 | [yz_radio.c](YZ_Chassis/motion/yz_radio.c)、[yz_motion.c](YZ_Chassis/motion/yz_motion.c) |
| 麦轮控制与四连杆几何 | [yz_chassis.c](YZ_Chassis/yz_chassis.c)、[yz_geometry.c](YZ_Chassis/yz_geometry.c) |
| 编码器展开、角度跟踪及逐轴对照 | [yz_cascade.c](YZ_Chassis/yz_cascade.c)、[accuracy.c](review/accuracy.c) |
| 仿真和异常回归 | [sim](YZ_Chassis/sim)、[tests](YZ_Chassis/tests) |

## 来源与许可

R5 采用 [FreeRTOS Kernel V10.3.1](third_party/freertos_kernel/README.md)，保留 [MIT 许可](third_party/freertos_kernel/LICENSE)。

C 板基础工程和复用模块来自 [CZY-06/RM2027](https://github.com/CZY-06/RM2027/tree/c070af2538c8294bad0ffea61423631253e7f5c7/RM2027_CBorad)。本仓库只保留重装底盘及其构建依赖，另设独立的 PlatformIO 配置和离线验证入口。原工程的许可见 [LICENSE](LICENSE)。[CMSIS](Drivers/CMSIS/LICENSE.txt)、[STM32F4 设备文件](Drivers/CMSIS/Device/ST/STM32F4xx/LICENSE.txt) 和 [STM32F4 HAL](Drivers/STM32F4xx_HAL_Driver/LICENSE.txt) 保留各自许可。
