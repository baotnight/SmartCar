#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <vector>
#include <deque>
#include <string>
#include <set>
#include <utility>
#include <iostream>
#include "zf_common_headfile.h"
#include "lq_ncnn.h"
#include <opencv2/opencv.hpp>
#include "board_config.h"
#include "control.h"
#include "image.h"
#include "init.h"
#include "motor_driver.h"
#include "protocol.h"
#include "vehicle_comm.h"
#include "voltage_driver.h"
#if ROUND2_MODEL_ENABLE
#include "model.h"
#include <future>
#include <chrono>
#endif

static volatile int g_program_running = 1; // 主函数运行标志

static volatile int g_transmit_fps = 10; // 图传目标帧率，单位 fps。默认 10，可由 SET_FPS 指令修改

#if ROUND2_MODEL_ENABLE
static std::future<ModelResult> g_model_future;
static unsigned g_model_submitted_run=0,g_model_submitted_ring=0;
static bool g_model_images_ready=false;
static void UpdateModelTask()
{
    if(g_model_future.valid() && g_model_future.wait_for(std::chrono::milliseconds(0))==std::future_status::ready) {
        const ModelResult result=g_model_future.get();
        ParkingStatus current;Control_GetParkingStatus(&current);
        // 旧轮次/取消后的异步结果只能留日志，不能影响新的比赛。
        const bool current_task=current.run_id==result.run && current.ring_count==result.ring &&
                                current.state==PARKING_RING_HOLD;
        char text[512];
        snprintf(text,sizeof(text),"MODEL_EVENT;run_id=%u;ring=%u;image=%d;category=%d;label=%s;confidence=%.5f;"
                 "beeps=%d;ok=%d;stale=%d;elapsed_ms=%u;timestamp_ms=%llu",
                 result.run,result.ring,result.image_index,result.category,Model_CategoryName(result.category),
                 result.confidence,result.ok ? result.category+1 : 0,result.ok,!current_task,
                 result.elapsed_ms,(unsigned long long)Parking_MonotonicMs());
        printf("%s\n",text);VehicleComm_SendText(text);
        if(current_task) Control_CompleteModelTask(result.run,result.ring,result.ok);
    }
    ParkingStatus status;Control_GetParkingStatus(&status);
    if(status.state==PARKING_RING_HOLD && !status.model_done && !g_model_future.valid() &&
       (g_model_submitted_run!=status.run_id || g_model_submitted_ring!=status.ring_count)) {
        g_model_submitted_run=status.run_id;g_model_submitted_ring=status.ring_count;
        g_model_future=std::async(std::launch::async,Model_InferTask,status.run_id,status.ring_count);
    }
}
#endif

#if PARKING_ENABLE
struct ParkingFrameCache {
    ParkingVision vision;
    CrossingStatus crossing;
    ObstacleStatus obstacle;
    int threshold = 0;
    int center = 0, fps = 0;
    std::vector<unsigned char> jpeg;
};
static std::deque<ParkingFrameCache> g_parking_frames; // 最多32帧，关联控制事件的原始帧号

static std::string BuildParkingMeta(const ParkingFrameCache &frame, const ParkingEvent *event = NULL)
{
    ParkingStatus status;
    Control_GetParkingStatus(&status);
    if(event) status = event->status;
    char meta[1024];
    const int n = snprintf(meta, sizeof(meta),
        "type=IMAGE;mid=%d;fps=%d;frame_id=%llu;capture_ms=%llu;ring=%d;zebra=%d;"
        "zebra_reference=%d;ring_row=%d;ring_col=%d;ring_radius=%d;parking_enabled=%d;"
        "state=%s;state_frame_id=%llu;evidence=%d;event=%s;event_timestamp_ms=%llu;"
        "ring_hits=%d;zebra_hits=%d;cross=%d;cross_candidate=%d;cross_repaired=%d;cross_start=%d;cross_end=%d;threshold=%d;"
        "obstacle=%d;obstacle_blocked=%d;avoid_side=%d;obstacle_rows=%d",
        frame.center, frame.fps, (unsigned long long)frame.vision.frame_id,
        (unsigned long long)frame.vision.timestamp_ms, frame.vision.ring_found, frame.vision.zebra,
        frame.vision.zebra_at_reference, frame.vision.ring_row, frame.vision.ring_col, frame.vision.ring_radius,
        status.enabled, Parking_StateName(status.state), (unsigned long long)status.frame_id,
        event != NULL, event ? event->event : "", (unsigned long long)(event ? status.timestamp_ms : 0),
        status.ring_hits, status.zebra_hits, frame.crossing.active, frame.crossing.candidate,
        frame.crossing.repaired_rows, frame.crossing.start_row, frame.crossing.end_row, frame.threshold,
        frame.obstacle.active,frame.obstacle.blocked,frame.obstacle.side,frame.obstacle.repaired_rows);
    return n > 0 && (size_t)n < sizeof(meta) ? std::string(meta) : std::string();
}

static void FlushParkingEvents()
{
    ParkingEvent event;
    std::set<uint64_t> sent;
    while(Control_PopParkingEvent(&event)) {
        char text[1024];
        if(Parking_FormatEvent(event, text, sizeof(text)) >= 0) {
            printf("[%llu ms] %s\n", (unsigned long long)event.status.timestamp_ms, text);
            VehicleComm_SendText(text);
        }
#if PARKING_DIAGNOSTICS_ENABLE
        if(!event.status.frame_id || sent.count(event.status.frame_id)) continue;
        for(auto it = g_parking_frames.rbegin(); it != g_parking_frames.rend(); ++it) {
            if(it->vision.frame_id != event.status.frame_id) continue;
            const std::string meta = BuildParkingMeta(*it, &event);
            if(!meta.empty()) VehicleComm_SendImage(it->jpeg.data(), it->jpeg.size(), meta.c_str());
            sent.insert(event.status.frame_id);
            break;
        }
#endif
    }
}
#endif

/**
 * @brief Ctrl+C 信号处理函数。
 * @param signal_number 信号编号，本函数中不使用。
 * @retval 无。
 */
static void OnSignal(int signal_number)
{
    (void)signal_number;
    g_program_running = 0; // 主函数停止运行
    Control_SetRunState(0);
}

/**
 * @brief 上位机指令处理函数。
 * @param text 上位机发送的文本指令，格式为 TYPE, 参数1, 参数2, ...。
 */
static void OnCommand(const char *text)
{
    ProtocolCommand command;
    if(Protocol_ParseCommand(text, &command) != 0)
    {
        return; // 指令解析失败，不处理
    }

    printf("[Command] %s\n", text); // 打印接收到的指令

#if ROUND2_COMPETITION_MODE
    if(strcmp(command.type,"START")==0 || strcmp(command.type,"STOP")==0) {
        VehicleComm_SendText("RACE_REJECT;reason=competition_physical_keys_only");return;
    }
#endif

    if(strcmp(command.type, "START") == 0) // 发车指令
    {
        Control_SetRunState(1);
    }
    else if(strcmp(command.type, "STOP") == 0) // 停车指令
    {
        Control_SetRunState(0);
    }
    else if(strcmp(command.type, "PING") == 0) // 上位机连接测试指令
    {
        VehicleComm_SendText("PONG");
    }
    else if(strcmp(command.type, "BATTERY") == 0) // 电池电压查询指令
    {
        char msg[20] = {};
        sprintf(msg, "battery: %.2f", Voltage_Read());
        VehicleComm_SendText(msg);
    }
    else if(strcmp(command.type, "SET_FPS") == 0 && command.param_count >= 1) // 图传帧率设置指令
    {
        int fps = atoi(command.params[0]); // 字符串 -> 整数
        if (fps < 1)
        {
            fps = 1;
        }
        if (fps > 60)
        {
            fps = 60;
        }
        g_transmit_fps = fps;
    }
#if !PARKING_ENABLE
    else if(strcmp(command.type, "PARKING") == 0 || strcmp(command.type, "PARKING_STATUS") == 0 ||
            strcmp(command.type, "PARKING_RESET") == 0)
    {
        VehicleComm_SendText("PARKING_EVENT;compiled=0;enabled=0;event=command_rejected;reason=macro_disabled");
    }
#endif
    else if(Control_HandleCommand(&command) != 0) // 处理与控制相关的指令
    {
        // Control_HandleCommand 已处理
    }
    else // 未知指令
    {
        VehicleComm_SendText("ERROR,UNKNOWN_COMMAND");
    }
}

/**
 * @brief 车端主函数。
 * @retval 0 正常退出。
 * @retval 1 初始化失败。
 */
int main(void)
{
    signal(SIGINT, OnSignal);

    if(systemInit(OnCommand, &g_program_running) != 0) // 系统初始化，包括开启控制中断和两个通信线程
    {
        printf("systemInit failed\n");
        return 1;
    }
    Control_SetServoPid(6, 0, 2);  // 设置舵机 PID
#if MOTOR_CLOSED_LOOP
    Control_SetMotorBaseSpeed(CONTROL_SPEED_DEFAULT); // 默认0，等待上位机设置编码器速度目标。
#else
    Control_SetMotorBasePwm(2000);
#endif

    int frame_index = 0; // 帧索引
    uint64_t last_motor_status_ms=0;
    while(g_program_running != 0) // 主循环，受 g_program_running 控制
    {
        const uint64_t motor_now_ms=Parking_MonotonicMs();
        if(motor_now_ms-last_motor_status_ms>=500) {
            char text[768];
            if(Control_FormatMotorStatus(text,sizeof(text))>=0) VehicleComm_SendText(text);
#if ROUND2_MODEL_ENABLE
            // 只在未运行时检查赛前图片；模型推理异步执行，不阻塞图像更新。
            if(!Control_IsRunning()) {
                g_model_images_ready=Model_ImagesReady();
                Control_SetModelImagesReady(g_model_images_ready);
            }
#endif
            unsigned race_run=0;
#if PARKING_ENABLE
            ParkingStatus race_status;Control_GetParkingStatus(&race_status);race_run=race_status.run_id;
#endif
            snprintf(text,sizeof(text),"RACE_STATUS;competition=%d;model_enabled=%d;model_images_ready=%d;tasks=%d;run_id=%u",
                     ROUND2_COMPETITION_MODE,ROUND2_MODEL_ENABLE,
#if ROUND2_MODEL_ENABLE
                     g_model_images_ready,
#else
                     0,
#endif
                     ROUND2_MODEL_TASK_COUNT,race_run);
            VehicleComm_SendText(text);
            last_motor_status_ms=motor_now_ms;
        }
#if ROUND2_MODEL_ENABLE
        UpdateModelTask();
#endif
#if PARKING_ENABLE
        FlushParkingEvents();
#endif
        if(Image_Update() != 0) // 图像处理
        {
            usleep(1000); // 处理失败则 1ms 后重试
            continue;
        }

        Control_SetTurningCenter(Image_GetTurningCenter()); // 将图像处理得到的转向中心传递给控制算法
#if PARKING_ENABLE
        ParkingVision parking_vision;
        Image_GetParkingVision(&parking_vision);
        Control_SetParkingVision(parking_vision);
#endif

        // 应用 FPS 并传输图像到上位机
        int fps = g_transmit_fps;
        if(fps < 1)
        {
            fps = 1;
        }
        if(fps > 60)
        {
            fps = 60;
        }
        int divider = CAMERA_FPS / fps;
        if(divider < 1)
        {
            divider = 1;
        }
        const bool transmit_frame = (frame_index % divider) == 0;
        if(transmit_frame
#if PARKING_ENABLE && PARKING_DIAGNOSTICS_ENABLE
           || true // 留存小尺寸JPEG到有界缓存；事件按帧号取证，不误用后续图像
#endif
           )
        {
#if IMAGE_OVERLAY_ENABLE
            Image_DrawOverlay();
            const cv::Mat *img = Image_GetOverlayFrame(); // 传输叠加绘制了图像算法信息的图像
#else
            const cv::Mat *img = Image_GetGrayFrame();
#endif
            // const cv::Mat *img = Image_GetGrayFrame(); // 传输原始灰度图
            // const cv::Mat *img = Image_GetGrayFrame(); // 传输二值化图像
            if(img != NULL && !img->empty())
            {
                std::vector<unsigned char> jpeg;
                cv::imencode(".jpg", *img, jpeg);
#if PARKING_ENABLE
                ParkingFrameCache cached;
                cached.vision = parking_vision; cached.center = Image_GetTurningCenter(); cached.fps = fps;
                cached.crossing = Image_GetCrossingStatus();
                cached.obstacle = Image_GetObstacleStatus();
                cached.threshold = binary_threshold;
                cached.jpeg = std::move(jpeg);
                if(transmit_frame) {
                    const std::string meta = BuildParkingMeta(cached);
                    if(!meta.empty()) VehicleComm_SendImage(cached.jpeg.data(), cached.jpeg.size(), meta.c_str());
                }
#if PARKING_DIAGNOSTICS_ENABLE
                g_parking_frames.push_back(std::move(cached));
                if(g_parking_frames.size() > 32) g_parking_frames.pop_front();
#endif
#else
                char meta[128];
                if(Protocol_BuildImageMeta(Image_GetTurningCenter(), fps, meta, sizeof(meta)) >= 0)
                {
                    VehicleComm_SendImage(jpeg.data(), jpeg.size(), meta);
                }
#endif
            }
        }
#if PARKING_ENABLE
        FlushParkingEvents();
#endif

        frame_index++;
        usleep(1000);
    }

    Motor_Stop();
    Image_Release();
    // VehicleComm_Stop(); // 有 bug
    std::exit(1);
    return 0;
}


// 二轮模型识别已接入圆环停车流程，不再需要替换main进行模型测试。
