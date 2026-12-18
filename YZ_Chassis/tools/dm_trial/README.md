# 重装 · C 板架空测试固件

适用本车 F407、CAN1、四台 C620 和四台达妙。所有镜像均在 SRAM 运行，不能写进 Flash。当前包只包含输入记录、只读查询和对已经失能的电机发送失能帧的检查。没有驱动履带、后腿或车轮的运动输出，不修改寄存器、不保存、不设零。

## 离线构建

在仓库根目录运行。需要 GNU Arm Embedded 工具链和 Python 3。输出目录须为新目录，以保留之前的记录。构建、校验、解码均不连接设备。

```sh
python3 -B YZ_Chassis/tools/dm_trial/build.py build/bench-f407
(cd build/bench-f407 && sha256sum -c SHA256SUMS)
```

每个子目录含 ram.bin 和 ram.elf。manifest.json 列出轴号、方向、入口、长度和摘要。构建器检查 SRAM 向量、越界、未解析符号和各目标的禁用符号。单轴方向目录的 link-check.txt 是额外链接控制器及板端发送代码的检查记录。生成交付镜像时不链接该发送器。重新上电后，旧记录中的超时寄存器、工装位置和联锁状态均不可沿用。

| 目录 | 能检查什么 | 取回文件 |
| --- | --- | --- |
| 00-pose | 八台联检、四台达妙的模式、量程、超时和 16 组静态姿态 | report.bin |
| 01-input | 30 秒 ET08 的 SA、DAP 输入和失联事件，两路 CAN 保持复位 | log.bin |
| stop-5 至 stop-8 | 只向指定且已经失能的一台发送一次 FD，再独立查询 16 次 | report.bin、stop.bin |
| pair-stop | 依次向已失能的 7、8 号发送 FD，用同一时钟记录 16 轮交错查询 | report.bin、stop.bin |
| 02-pair | 先读左右后腿再读履带，256 组，共用微秒时钟 | report.bin、trace.bin |
| observe-5-plus 等八项 | 优先读指定轴，按所选方向记录净位移，另三轴同时轮询 | report.bin、trace.bin |

plus 和 minus 分别表示希望核对电机码增加和减小。它们只影响观察顺序和位移报告。5、6 是左、右履带，履带下段相对车架的方向仍需从实物核对。7 号左腿伸出时编码器码增加，8 号右腿伸出时减小。两腿的收回方向与伸出相反。

## 数据复核

同一次运行的文件保存在独立目录，禁止拼接不同轮次。输入日志在 0x20010000，长度 27060 字节。其余镜像的 report.bin 在 0x20004000，长度 3132 字节。stop.bin 和 trace.bin 共用 0x20006000。单轴 stop.bin 为 364 字节，双腿为 728 字节，trace.bin 为 16428 字节。每次运行都要先确认主报告完成。额外记录可能因前置检查未通过而缺失。

```sh
python3 -B YZ_Chassis/tools/dm_trial/decode.py 01-input records/input
python3 -B YZ_Chassis/tools/dm_trial/decode.py 00-pose records/pose
python3 -B YZ_Chassis/tools/dm_trial/decode.py stop-5 records/stop-5
python3 -B YZ_Chassis/tools/dm_trial/decode.py pair-stop records/pair-stop
python3 -B YZ_Chassis/tools/dm_trial/decode.py 02-pair records/pair --legs-csv records/legs.csv
python3 -B YZ_Chassis/tools/dm_review/review.py legs records/legs.csv
python3 -B YZ_Chassis/tools/dm_trial/field_check.py before.json after.json --motor 7
```

最后一条命令使用 dm_id 工具产生的两次同车 pose JSON，仅适用于同一坐标基准且未跨周的短行程。连续记录使用每帧的接收时刻，单轴间隔超过 4000 微秒直接判失败。trace.bin 中故障码 1 至 6 依次代表前置检查、总线或残帧、查询失败、反馈来源或状态、同轴间隔、整组超期。失能时静止无法证明带动力制动、失联退出或受载回落。

## 带动力测试的边界

单轴控制代码要求本次上电核实独立动力切断、驱动器失联保护、支撑和机械间隙，并取得该轴可用行程、速度、时间、增益及力矩反馈门槛。反馈门槛不能替代驱动器限流。当前试验表缺少这些实测值，不能通过拨杆、键盘或调试器邮箱解锁本包。

单轴试验设计为 SA 和 SD 先关停，再分别许可和保持。共享反馈 ID 为 0，按载荷来源号核对。只接受成功发送后独立查询的样本。失能应答与连续 16 次低速、低位移样本分别记录。先核对两侧履带，再逐腿核对收伸和停机。双腿同步承重、回落及 200 mm 上阶需要前序实车证据，整车标定锁保持关闭。
