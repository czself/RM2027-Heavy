# 四轮短测与回放

2026-12-16 在同一块 C 板上进行了四轮悬空和落地短测。现场只在 SRAM 运行临时程序，遥控器触发，CAN1 只发送 `0x200`。达妙保持失能。现场使用的是轮速 PI。后续新增的串级控制需要重新验证。

按右前、左前、左后、右后排列。数字是每段出力记录后半段的逐轮转子转速中位数，单位 rpm。车身方向由现场操作手核对。轮速不能直接证明车身位移和航向精度。

| 方向 | 悬空 | 落地 |
| --- | --- | --- |
| 前进 | −208，205，209，−195 | −293.5，262，278，−243.5 |
| 后退 | 251，−264，−260，242 | 334，−331，−344，318 |
| 左转 | −358，−365，−360，−350 | −409，−415，−421，−398 |
| 右转 | 288，259，286，278 | 297，286，278，290 |

第一轮落地记录为四次前进、一次后退和一次左转，达到六次限额。表中前进取第一段。右转单独复测。两轮落地共提交 12,641 帧，其中 1,567 帧有非零电流指令，发送失败计数为 0。最后四轮静止，程序锁停并回到静默状态。最高电流指令绝对值为 980，转子速度给定上限 430 rpm，实测瞬时峰值达 532 rpm。给定限幅不保证实际转速没有超调。原始逐帧日志未持久化，表中汇总数据用于[方向回归](../../tests/test_drive.c)。

## 离线复核

在仓库根目录运行。以下命令没有下载或使能步骤。

```sh
cmake -S . -B build
cmake --build build --target yz_trial_test yz_trial_cascade_test yz_drive_test -j 2
ctest --test-dir build -R 'wheel_trial|drive_profile' --output-on-failure
bash YZ_Chassis/tools/wheel_trial/build.sh build/ram-trial
bash YZ_Chassis/tools/wheel_trial/build.sh --cascade build/ram-trial
```

`bench.c` 包含单方向、单次至多 1.5 s、必须重新回中的试验逻辑，每次启动最多执行六段。它独立于正常连续驾驶程序。主机用合成反馈检查速度版 30 个场景和串级版 34 个场景。串级版在四轮原限幅内加入角度校正，额外检查单轮堵转、编码器跳变及时间回绕。两版均需静止、遥控就绪和人工请求，均不控制达妙。独立链接的 `main.c` 依赖此前的 RAM 监听环境、时钟、DWT、USART3 和 CAN 过滤器设置，不能用作从 Flash 上电的固件。

现场短测镜像长度为 17,792 字节，SHA-256 为 `fe5b372af4df262ead5f51ee039d13d5050ca34fbf671d444bedd41ba1f85c4f`。复现该镜像须使用[加入串级前的源码](https://github.com/czself/RM2027-Heavy/tree/efbbafb/YZ_Chassis/tools/wheel_trial)及相同工具链。当前两个镜像仅做了离线验证。

## 保留逐轮数据

将一次完整的 `logbuf` 快照按原始字节保存，保留二进制原件。以下命令仅用主机模拟样本演示解码。

```sh
./build/yz_trial_cascade_test --sample > build/synthetic.bin
python3 -B YZ_Chassis/tools/wheel_trial/decode.py build/synthetic.bin > build/synthetic.csv
```

| 镜像 | 格式 | 单条大小 | 内容 |
| --- | --- | ---: | --- |
| `bench.bin` | `0x595A4631` | 40 字节 | 四轮转子目标、实际 rpm、电流指令和反馈 |
| `bench-cascade.bin` | `0x595A4632` | 48 字节 | 另存四轮的输出轴角度误差，单位 µrad |

[解码器](decode.py)按每 16 ms 一组、每组四轮展开。方向 1～4 对应前、后、左转、右转。阶段 5 为出力窗口，3、4、6 分别为回中、等待触发、输出零电流。速度版及串级滑行期的误差列留空。角度误差受外环限幅，记录字段再限至 ±32767 µrad。短测数据只用于检查方向和电机跟踪，地面位移和转角仍须独立测量。
