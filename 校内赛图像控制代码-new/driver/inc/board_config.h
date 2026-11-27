#ifndef DRIVER_BOARD_CONFIG_H
#define DRIVER_BOARD_CONFIG_H

/* camera */
#define CAMERA_DEVICE_NAME              "/dev/video0"
#define CAMERA_FRAME_WIDTH              160
#define CAMERA_FRAME_HEIGHT             120
#define CAMERA_FPS                      60
#define CAMERA_ROI_X                    30
#define CAMERA_ROI_Y                    20
#define CAMERA_ROI_WIDTH                100
#define CAMERA_ROI_HEIGHT               69

#define IMAGE_CENTER_X                 80
#ifndef IMAGE_OVERLAY_ENABLE
#define IMAGE_OVERLAY_ENABLE             1 // 0传未叠加灰度JPEG，便于更可靠地离线回放
#endif

/* servo */
#define SERVO_MAX_VALUE                 1450
#define SERVO_MIN_VALUE                 1160
#define SERVO_MID_VALUE                 1300
#define SERVO_PWM_DEVICE                "/dev/zf_device_pwm_servo"

/* motor */
#define MOTOR_PWM_PERIOD_NS             50000
#define MOTOR_PWM_MID_DUTY              25000
#define MOTOR_MAX_VALUE                 10000
#define MOTOR_MIN_VALUE                 0
#define MOTOR_LEFT_PWM_PIN              2
#define MOTOR_RIGHT_PWM_PIN             1
// 与开环 Motor_SetPwm(pwmL, -pwmR) 保持一致的默认前进极性；台架确认若某侧反转则只翻转对应侧符号。
#ifndef MOTOR_CLOSED_LOOP_LEFT_POLARITY
#define MOTOR_CLOSED_LOOP_LEFT_POLARITY  1
#endif
#ifndef MOTOR_CLOSED_LOOP_RIGHT_POLARITY
#define MOTOR_CLOSED_LOOP_RIGHT_POLARITY (-1)
#endif

/* encoder */
// 已安装编码器：恢复初始化、5ms采集和电机速度闭环；设0可退回无编码器开环。
#ifndef ENCODER_ENABLE
#define ENCODER_ENABLE                  1
#endif
#ifndef MOTOR_CLOSED_LOOP
// 开环采集阶段已结束（数据见 docs/5.md 第 9/10 节），有编码器时默认闭环；
// 没有编码器自动退回开环（否则会触发 control.cpp 的 #error 保护）。
// 需要再采开环数据时显式改 0（或编译时 -DMOTOR_CLOSED_LOOP=0）。
#if ENCODER_ENABLE
#define MOTOR_CLOSED_LOOP               1
#else
#define MOTOR_CLOSED_LOOP               0
#endif
#endif
#define ENCODER_LEFT_PWM_PIN            0
#define ENCODER_LEFT_DIR_GPIO_PIN       62
#define ENCODER_RIGHT_PWM_PIN           3
#define ENCODER_RIGHT_DIR_GPIO_PIN      61
#define ENCODER_PPR                     100
// 保留原速度接口的换算：反馈单位为编码器轴转/秒乘以此倍率，尚非m/s。
// 实车日志（encoder_logs，2026-11-27）确认：两轮编码器镜像安装，向前走时
// **raw_l < 0、raw_r > 0**（两路符号必然相反）。故 scale 必须一负一正：
// 左 −2、右 +2，才能做到“向前 = 两侧 feedback 都为正”。
// 两个 scale 取同号会让一侧变成正反馈（闭环会直接把那侧顶到 PWM 上限）。
#define ENCODER_LEFT_SPEED_SCALE        (-2.0)
#define ENCODER_RIGHT_SPEED_SCALE       (2.0)
// 上电首拍/寄存器异常时 full 可能给出极小值，raw 会冲到上百（实测 666）。
// 正常行驶 |raw| 约 20~40，这里限到 60，既保留有效数据又避免闭环被单拍尖峰打崩。
#define ENCODER_MAX_ABS_RAW             60.0

/* 编码器采样记录（开环标定 / 闭环校验用）。
 * 打开后每 CONTROL_PERIOD_MS × ENCODER_LOG_PERIOD 记录一行 CSV：
 *   ENC,seq,ts_ms,run,road,speed_l,speed_r,raw_l,raw_r,pwm_l,pwm_r,ref,servo,fault
 * 采样只写入控制线程内的环形缓冲，再由独立线程每 50ms 落盘并批量上传，
 * 5ms 周期内不做磁盘/网络 I/O。 */
#ifndef ENCODER_LOG_ENABLE
#define ENCODER_LOG_ENABLE              ENCODER_ENABLE   /* 有编码器才默认开采样 */
#endif
#ifndef ENCODER_LOG_PERIOD
#define ENCODER_LOG_PERIOD              1     // 1=每5ms一条，2=每10ms一条
#endif
#ifndef ENCODER_LOG_TO_FILE
#define ENCODER_LOG_TO_FILE             1     // 车端写 ENCODER_LOG_PATH（可用 scp 取回）
#endif
#ifndef ENCODER_LOG_UPLINK_ENABLE
#define ENCODER_LOG_UPLINK_ENABLE       1     // 批量发给上位机，run.js 落盘到 encoder_logs/
#endif
#define ENCODER_LOG_PATH                "enc_log.csv"

#define PWM_BASE_ADDR                   0x1611B000u
#define PWM_OFFSET                      0x10u
#define LOW_BUFFER_OFFSET               0x4u
#define FULL_BUFFER_OFFSET              0x8u
#define CONTROL_REG_OFFSET              0xCu
#define CNTR_ENABLE_BIT                 (1u << 0)
#define MEASURE_PULSE_BIT               (1u << 8)
#define INT_ENABLE_BIT                  (1u << 5)
#define COUNTER_RESET_BIT               (1u << 7)

/* keys and switches */
#define SWITCH_1                        "/dev/zf_driver_gpio_switch_1"
#define SWITCH_2                        "/dev/zf_driver_gpio_switch_2"
#define SWITCH_3                        "/dev/zf_driver_gpio_switch_3"
#define SWITCH_4                        "/dev/zf_driver_gpio_switch_4"
#define KEY_BEGIN                       "/dev/zf_driver_gpio_key_begin"
#define KEY_RESET                       "/dev/zf_driver_gpio_key_reset"

/* battery voltage ADC */
#define ADC_REG_PATH                    "/sys/bus/iio/devices/iio:device0/in_voltage4_raw"
#define ADC_SCALE_PATH                  "/sys/bus/iio/devices/iio:device0/in_voltage_scale"
#define BATTERY_VOLTAGE_DIVIDER_RATIO   11.2

#define UPPER_COMPUTER_IP               "192.168.3.99"   // 上位机电脑 IP,连接 USTBSMARTCAR 后在命令提示符里输入 ipconfig 查看无线局域网适配器 WLAN 的 IPv4 地址
#define UPPER_COMPUTER_PORT             3000
#define CONTROL_PERIOD_MS               5

/* 二轮赛：比赛模式仅允许物理按键发车，网页保持图传和赛前调参。 */
#ifndef ROUND2_COMPETITION_MODE
#define ROUND2_COMPETITION_MODE          0
#endif
#ifndef ROUND2_MODEL_ENABLE
#define ROUND2_MODEL_ENABLE              ROUND2_COMPETITION_MODE
#endif
#define ROUND2_MODEL_TASK_COUNT          2
#define ROUND2_MODEL_TASK_TIMEOUT_MS     5000
#define MODEL_NCNN_PARAM_PATH            "model.ncnn.param"
#define MODEL_NCNN_BIN_PATH              "model.ncnn.bin"
#define MODEL_IMAGE_PATH                 "model_image_receive/model_image_"
#define MODEL_IMAGE_WIDTH                64
#define MODEL_IMAGE_HEIGHT               64
#ifndef ROUND2_STOP_FEEDBACK_ENABLE
#define ROUND2_STOP_FEEDBACK_ENABLE      (ROUND2_COMPETITION_MODE && ENCODER_ENABLE)
#endif
#define ROUND2_STOP_SPEED_MAX            0 // 原始反馈单位；连续零速后才开始模型任务。
#define ROUND2_STOP_CONFIRM_MS           150
#define ROUND2_STOP_TIMEOUT_MS           3000
#ifndef OBSTACLE_AVOID_ENABLE
#define OBSTACLE_AVOID_ENABLE            1
#endif
#define OBSTACLE_CONFIRM_FRAMES          2
#define OBSTACLE_CLEAR_FRAMES            8
#define OBSTACLE_MIN_AREA                60
#define OBSTACLE_MARGIN_PX               5
#define OBSTACLE_SPEED_RATIO             0.55f

/* 十字：双侧开口或受入口/出口约束的白区；0仅停止新补线，保留白块配对修复。 */
#ifndef CROSSING_REPAIR_ENABLE
#define CROSSING_REPAIR_ENABLE          1
#endif
#define CROSSING_CORNER_JUMP            8
#define CROSSING_MAX_BRIDGE_ROWS        72 // 仅在可靠出口已恢复时允许跨越大面积白区
#define CROSSING_MAX_ACTIVE_FRAMES      45

/* 停车仍使用视觉确认 + 单调时钟定时；编码器距离停车旧版见app/disabled。 */
#ifndef PARKING_ENABLE
#define PARKING_ENABLE                  1
#endif
#ifndef PARKING_RUNTIME_DEFAULT
#define PARKING_RUNTIME_DEFAULT         1 // 每次进程重启恢复；PARKING,0/1临时覆盖
#endif
#ifndef PARKING_RING_ENABLE
#define PARKING_RING_ENABLE             1
#endif
#ifndef PARKING_FINISH_ENABLE
#define PARKING_FINISH_ENABLE           1
#endif
#if 0 // 原编码器距离/静止标定参数，当前整段停用
#ifndef PARKING_CALIBRATED
#define PARKING_CALIBRATED               0
#endif
// 已知直线距离(mm) / 对左右轮平均速度接口值的时间积分(unit*s)。不是轮周长。
#ifndef PARKING_ENCODER_MM_PER_UNIT_SECOND
#define PARKING_ENCODER_MM_PER_UNIT_SECOND 0.0
#endif
// 在下述参考行检测到斑马线时，后轴到计时参考线的前向地面距离(mm)。
#ifndef PARKING_ZEBRA_REF_TO_AXLE_MM
#define PARKING_ZEBRA_REF_TO_AXLE_MM      0.0
#endif
// 从巡航速度输出零 PWM 到实际静止的保守滑行距离(mm)，必须实测。
#ifndef PARKING_COAST_MM
#define PARKING_COAST_MM                 0.0
#endif
#endif
#define PARKING_ZEBRA_REFERENCE_ROW      12  // 算法坐标：0为图像底行
#define PARKING_CONFIRM_FRAMES           3
#define PARKING_CLEAR_FRAMES             8
#define PARKING_FRAME_TIMEOUT_MS         250
#define PARKING_MAX_FRAME_GAP_MS         100
#define PARKING_MAX_CONTROL_GAP_MS       100
#ifndef PARKING_COAST_WAIT_MS
#define PARKING_COAST_WAIT_MS            300 // 零PWM后预留滑行等待，需实测
#endif
#ifndef PARKING_HOLD_MS
#define PARKING_HOLD_MS                  500 // 滑行等待结束后额外停留，非静止反馈
#endif
#define PARKING_RESUME_MS                500
#define PARKING_RING_REARM_MS            1500
#define PARKING_RING_MAX_ROW_STEP        15
#define PARKING_RING_MAX_COL_STEP        20
#define PARKING_RING_MAX_RADIUS_STEP     10
#define PARKING_MIN_LAP_MS               5000
#ifndef PARKING_FINISH_DRIVE_MS
#define PARKING_FINISH_DRIVE_MS          300 // 终点确认后继续行驶时间，低速实测后调整
#endif
#ifndef PARKING_DIAGNOSTICS_ENABLE
#define PARKING_DIAGNOSTICS_ENABLE       1 // 事件输出和对应图像留证
#endif
#define PARKING_DIAGNOSTIC_SAMPLE_MS     500 // 持续识别的采样间隔

#if ROUND2_MODEL_ENABLE && !PARKING_ENABLE
#error "ROUND2_MODEL_ENABLE requires PARKING_ENABLE=1"
#endif

#endif /* DRIVER_BOARD_CONFIG_H */


