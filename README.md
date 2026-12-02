# 二轮站赛：视觉、控制与模型识别

本目录是当前工作工程。一轮目录不再修改。修改依据为`二轮站赛/新增官方文件等`中的二轮细则、规则v2.0、模型训练手册和官方model接口。按用户补充，本次重点为视觉与控制；蜂鸣器只输出类别对应响声次数，未新增蜂鸣器硬件驱动。

## 已接入的行为

1. 物理`KEY_BEGIN`按键发车，保留2秒等待。比赛模式拒绝网页START、STOP、自动停车开关与无线复位，运行期间也拒绝运动调参。物理复位键仅在停止后生效。
2. 第一个圆环停车后读取`model_image_receive/model_image_1.jpg`，第二个读取`model_image_2.jpg`。每轮最多执行两次模型任务，同一圆环仍按多帧确认、离开与重触发间隔去重。
3. 输出零PWM后，默认等待编码器连续零速至少150ms及原滑行等待，再执行板卡本地NCNN推理。模型在独立线程运行，主循环继续更新摄像头；成功后才允许恢复。停车超时、推理失败/超时均保持故障停车。
4. 模型结果带轮次和圆环编号；取消、复位后返回的旧结果不会恢复新一轮运动。输出类别、置信度、图像编号、时间戳、推理耗时及`beeps`次数。`beeps`目前为输出数据，不代表已经实际驱动蜂鸣器。
5. 黑色实心障碍连续两帧确认后选择较宽白色通道，保持绕行侧、提前偏移并降低目标。空心圆环、窄条斑马线、与背景相连的黑区会被排除；不足以通行时停止。绕行阶段不执行跨区域十字补线。
6. 终点仍采用第二次斑马线确认后的定时接近和停车，新增零速确认。尚未用距离标定保证停在1.5m内，也不能仅凭代码保证圆环前轴停点，必须在实车上测量。

## 目录与关键文件

- `校内赛图像控制代码-new/app/src/obstacle.cpp`、`app/inc/obstacle.h`：黑块确认、通道选择和局部轨迹。
- `app/src/image.cpp`、`app/inc/image.h`：把障碍处理接入原搜线、十字与中线计算。
- `app/src/parking.cpp`、`app/inc/parking.h`：两次任务、轮次编号、静止确认、任务完成门槛和故障锁存。
- `app/src/model.cpp`、`app/inc/model.h`：适配官方接口，固定64×64 RGB输入和三类顺序，读取板卡本地图片。
- `app/src/control.cpp`、`app/inc/control.h`：物理发车联锁、异步任务完成消息、障碍降速/停机、比赛命令限制。
- `app/src/main.cpp`、`app/src/init.cpp`：模型初始化、异步调度和状态输出。推理不在5ms控制回调中执行。
- `driver/src/lq_ncnn.cpp`：显式FP32推理，检查输入节点错误；保留单线程NCNN。
- `driver/inc/board_config.h`：比赛、模型、编码器静止确认、避障开关与阈值。
- `图传上位机-new/web.html`：比赛模式只读运动按钮、图片就绪状态和两次模型结果。原停车事件留图继续生效。
- `模型训练`：数据准备、训练、导出、模型文件、指标和协议兼容的赛前练习发图工具。
- `tools/analyze_encoder_log.py`：分析 5ms 编码器采样 CSV，输出方向、死区、时间常数和闭环参数建议。

## 开环采集模式（本轮先用它采数据）

`校内赛图像控制代码-new/driver/inc/board_config.h` 当前默认
`ENCODER_ENABLE=1 / MOTOR_CLOSED_LOOP=1 / ENCODER_LOG_ENABLE=ENCODER_ENABLE`：
电机走原开环 `Control_MotorByPwm`，编码器每 5ms 采一次，并把 PWM、目标、速度一起记录。

- 车端：运行目录下 `enc_log.csv`，可用 `scp` 取回；
- 上位机：`图传上位机-new/encoder_logs/enc_<时间>.csv`（`run.js` 只落盘，不转发网页，避免刷屏）；
- 分析：`python tools/analyze_encoder_log.py <csv 或目录>`；
- 完整采集步骤与闭环校核清单见 `docs/5.md`。
- **出发即报左轮负方向/锁死这一轮的排查与修复见 `docs/6.md`**（编码器符号按开环实测改正、发车方向自检、陈旧固件识别）。

闭环默认已打开；再采开环数据时把 `MOTOR_CLOSED_LOOP` 显式改 0。正式比赛前可把 `ENCODER_LOG_ENABLE` 改 0 关闭采样日志。

## 赛前部署

车端必须重新编译，不能上传原来的旧`build/project`。源码根目录已放入训练好的`model.ncnn.param`和`model.ncnn.bin`。

在具备原龙芯交叉工具链/OpenCV环境的机器上：

```bash
cd 校内赛图像控制代码-new
bash build.sh --build-only
```

确认`build.sh`中的板卡IP、上传用户和目录后，可执行`bash build.sh`编译上传。脚本现在同时上传模型、启动脚本和官方图片接收程序；本次没有执行真实车辆上传。

**发车前先看板端第一行 `[Build] ...`**：它会打印编译日期时间、编码器 scale 和电机极性。
时间不是刚编译出来的、或 scale 不是 `L=+2.0 R=-2.0`，就说明烧的是旧程序（仓库里的 `build/project`
是 2026-11-27 22:29 的旧产物，直接 scp 它就会出现"改了代码现象一点没变"，见 `docs/6.md` 2.1 节）。

板卡两个终端都进入同一部署目录，例如原脚本的`/home/root`：

```bash
# 终端1：保持官方接收程序运行，先接收裁判图片。
cd /home/root
chmod +x tcp_image_server
./tcp_image_server

# 终端2：加载同目录模型并运行车辆。
cd /home/root
bash run_on_board.sh
```

必须检查`model_image_receive/model_image_1.jpg`、`model_image_2.jpg`为本轮接收的图片；程序只检查可解码，不能辨别是否为裁判本轮新发送的内容。不要启动两个接收服务占用同一端口。

### 启动报错：fopen model.ncnn.param failed

必须同时上传`model.ncnn.param`（11702字节）与`model.ncnn.bin`（3690944字节），不能只上传`project`。两文件已在本项目车端源码根目录和`模型训练/artifacts`中生成，无需因缺文件重新训练。

`build.sh`默认上传目录为`/home/root`；如果实际在`~/project`运行，先执行`pwd`确认是否运行了另一目录的副本。旧程序按当前工作目录找模型，补齐两文件到该目录即可先运行。

本次启动修复后，Linux默认按`project`可执行文件所在目录读取模型和`model_image_receive`。缺失、不可读或空模型会打印完整路径并在启动通信线程前退出，避免这条失败路径的`terminate called without an active exception`。代码修复需重新编译并上传新`project`才生效。

模型和图片必须放到其他目录时，新程序支持显式指定共同资源目录，例如：

```bash
CAR_ASSET_DIR=/home/root ./project
```

此时两份模型与`model_image_receive`均从`/home/root`读取；官方图片接收程序也应在该目录运行。

上位机运行本目录的`图传上位机-new/run.js`，刷新网页。二轮副本中原本空的`node_modules/ws`已使用其本地pnpm缓存修复。若迁移到其他机器缺依赖，可重新安装`ws`后启动。

比赛模式在按实体发车键前逐条设置参数，例如：

```text
MOTOR_PID,20,10,0
MOTOR_BASE,10
MOTOR_DIFF,3
SERVO_PID,3.9,0,1.6
MOTOR_STATUS
```

以上仅为调试起点。`MOTOR_BASE`是原编码器速度单位，范围0～100，默认0；不能沿用旧记录的3500。舵机3.9/0/1.6来自目录原调参记录，不保证适合当前速度。等待网页提示两张模型图片就绪，再按物理发车键。不要在比赛模式发送STOP/START，它们会被拒绝。赛前参数暂不保存，程序重启要重新设置。

## 宏定义与需要实测的参数

| 位置/宏 | 默认 | 作用 |
|---|---:|---|
| board_config.h / ROUND2_COMPETITION_MODE | 1 | 比赛模式，拒绝网页运动干预 |
| ROUND2_MODEL_ENABLE | 跟随比赛模式 | 两次圆环模型任务；要求PARKING_ENABLE=1 |
| OBSTACLE_AVOID_ENABLE | 1 | 黑块通道选择、轨迹调整 |
| ROUND2_STOP_FEEDBACK_ENABLE | 比赛且有编码器时1 | 用连续零速确认停车 |
| ROUND2_STOP_TIMEOUT_MS | 3000 | 超时未静止则故障 |
| ROUND2_MODEL_TASK_TIMEOUT_MS | 5000 | 已静止后等待模型完成的时限 |
| OBSTACLE_MARGIN_PX | 5 | 黑块侧向余量，需要按相机位置、车宽实测 |
| OBSTACLE_SPEED_RATIO | 0.55 | 绕障速度/PWM比例 |

仅用于台架或赛前调试时，可把比赛模式改0重新编译，网页START/STOP及停车开关才恢复。`ROUND2_MODEL_ENABLE`可单独设1测试任务。不能用关闭比赛模式的配置冒充正式赛配置。

先检查编码器两轮向前均为正，停止后回零。当前原驱动是周期寄存器测速；如果停轮后寄存器仍保留旧值，本版会进入`wheel_stop_timeout`，需要检查硬件捕获的零速更新，不能靠提高模型超时掩盖。静止确认关闭时只能按原定时停车，不能当作已测得静止。

调试编码器时先架空车轮、断开电机电源，保留板卡和编码器供电。在停止状态分别向前拨左右轮，上位机对应轮的读数应为正，停轮应回到0。手拨向前却显示负数时，检查接线或调整对应的 `ENCODER_LEFT_SPEED_SCALE` / `ENCODER_RIGHT_SPEED_SCALE` 符号。实际电机带动轮子向后转时，检查对应的 `MOTOR_CLOSED_LOOP_LEFT_POLARITY` / `MOTOR_CLOSED_LOOP_RIGHT_POLARITY`。

`MOTOR_BASE` 使用整数编码器单位（实测可持续区约 25~40，低于约 1100 PWM 基本不转）。闭环按实测对象做前馈：`FF = CONTROL_MOTOR_FF_BASE_PWM + CONTROL_MOTOR_FF_PWM_PER_SPEED × 目标`，起转阶段另加不低于 `CONTROL_MOTOR_START_PWM` 的补偿。首次发车会用连续 3 拍反馈**自动标定反馈符号**，换线/接反不会变成正反馈（单侧接反仍报 `encoder_reverse_*` 停机）。检测到反向、明显超速或 2 秒无反馈时两轮立即归零并打印 `[Motor] fault=...`；故障不再永久锁存，停稳后再次发车会自动清除并重试。

避障基于160×97算法图像中的连通域和白色通道，不是车宽与地面距离标定。黑块贴边、阴影连接背景、曝光变化可能影响检测。需要用实际障碍录像验证余量、提前量及转向速度；无通道的保护停止并不等于完成绕行。

## 验证结果与边界

- 模型：304张官方原图，244训练、30验证、30测试；验证29/30、测试28/30。来源固定且测试量小，不代表赛场识别准确率。
- 同一批304张图，PyTorch、ONNX和NCNN的类别输出全部一致；NCNN最大logit误差约0.000211。详见`模型训练/artifacts/verification.json`。
- C++主机检查：两次圆环任务、静止确认、成功后恢复、取消轮次旧结果、超时/错误故障、实体按键、比赛命令拒绝、左右黑块绕行、圆环/斑马线排除和宏组合。
- 已有103帧上车图像回放：没有新增障碍触发，中线未进入黑色区域，十字修复结果保持。叠加图去色为近似处理，不能替代实车验证。
- Node检查：上位机状态、比赛按钮限制、两次结果显示、旧结果过滤、指令转发和原留图功能。
- 未完成板卡整车链接、上传、实际障碍轨迹验证、停车距离标定或蜂鸣器硬件接入。本次按用户要求聚焦视觉与控制。

复核命令（各工程目录下执行）：

```text
python tests/run_parking_tests.py
python tests/run_round2_tests.py
node --test tests/parking_test.js
```


