// 真实control.cpp回放：固定左+/右-；正例必须向前，反相/堵转/超速必须停机锁存。
// 中段对象点来自两份开环SHARP的独立左右220ms稳态窗。
// 低端死区/起转阈值/惯性/负载是合成假设，回放通过不等于实车已验证。
#include "control.h"
#include "board_config.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
static uint64_t now_ms=1000,frame_id=0;
static int cmd_l=0,cmd_r=0,feedback[2]={},max_pwm=0;
static double raw[2]={},velocity[2]={};
static bool rolling[2]={},inject=true;
static unsigned polarity_errors=0,cap_errors=0;
static const char *scenario_name="normal";
uint64_t Parking_MonotonicMs() { return now_ms; }
void Encoder_Update() {}
int Encoder_GetLeftSpeed() { return feedback[0]; }
int Encoder_GetRightSpeed() { return feedback[1]; }
double Encoder_GetLeftRaw() { return raw[0]; }
double Encoder_GetRightRaw() { return raw[1]; }
void Motor_Stop() { cmd_l=cmd_r=0; }
void Motor_SetPwm(int l,int r) {
    cmd_l=l;cmd_r=r;
    // 检查每次硬件写入，不能只看控制周期末状态而漏掉自动换极性探针。
    if(l<0 || r>0) ++polarity_errors;
    const int peak=std::max(std::abs(l),std::abs(r));max_pwm=std::max(max_pwm,peak);
    if(peak>CONTROL_MOTOR_PWM_LIMIT) ++cap_errors;
}
void Servo_SetPulse(unsigned int) {}
uint8_t gpio_get_level(const char *) { return 1; }
int VehicleComm_SendText(const char *) { return 0; }
struct Scenario {
    const char *name,*fault;
    double motor_l=1,motor_r=1,encoder_l=1,encoder_r=-1;
    double gain_l=1,gain_r=1,threshold_delta=0,tau_l=.15,tau_r=.18;
    int blocked=-1,overspeed=-1; // 0左/1右/2双轮
};
static const Scenario cases[]={
    {"normal","none"},
    {"tight_curve","none"},
    {"light_load","none",1,1,1,-1,1.10,1.08,-20,.12,.14},
    {"heavy_load","none",1,1,1,-1,.92,.90,0,.22,.28},
    {"left_blocked","encoder_no_motion_left",1,1,1,-1,1,1,0,.15,.18,0},
    {"right_blocked","encoder_no_motion_right",1,1,1,-1,1,1,0,.15,.18,1},
    {"blocked","encoder_no_motion_left",1,1,1,-1,1,1,0,.15,.18,2},
    {"left_motor","encoder_reverse_left",-1,1},
    {"right_motor","encoder_reverse_right",1,-1},
    {"pair_inverted","encoder_reverse_left",-1,-1},
    {"left_encoder","encoder_reverse_left",1,1,-1,-1},
    {"right_encoder","encoder_reverse_right",1,1,1,1},
    {"overspeed_left","encoder_overspeed_left",1,1,1,-1,1,1,0,.15,.18,-1,0},
    {"overspeed_right","encoder_overspeed_right",1,1,1,-1,1,1,0,.15,.18,-1,1},
    {"legacy_scale","encoder_reverse_left"}, // 仅由脚本编译旧-2/+2时运行。
};
static Scenario plant={"normal","none"};
static int track_center_offset=0;
static bool fast_track=false,track_special=false;
static double PlantTarget(int wheel,double pwm) {
    // 直接观测点；不是把control的反模型公式原样抄回对象模型。
    const double v0=wheel ? 24.67 : 25.18,v1=wheel ? 34.92 : 36.0;
    if(pwm<=1100) return 0; // 假设，真实逐档死区尚未测量。
    if(pwm<1253) return (pwm-1100)*v0/153;
    if(fast_track && pwm>=1346) {
        // 12-01 落地日志高段窗口约为 45、50，轮间差异和 50 以上是模拟假设。
        const double pwm45=wheel ? 1550 : 1535;
        const double pwm50=wheel ? 1640 : 1615;
        if(pwm<pwm45) return v1+(45-v1)*(pwm-1346)/(pwm45-1346);
        if(pwm<pwm50) return 45+5*(pwm-pwm45)/(pwm50-pwm45);
        return 50+(pwm-pwm50)*(wheel ? .072 : .080);
    }
    return v0+(pwm-1253)*(v1-v0)/93; // 1346以上是合成外推。
}
static void PlantStep() {
    const int cmd[2]={cmd_l,-cmd_r};
    const double motor[2]={plant.motor_l,plant.motor_r},phase[2]={plant.encoder_l,plant.encoder_r};
    const double gain[2]={plant.gain_l,plant.gain_r},tau[2]={plant.tau_l,plant.tau_r};
    const double scale[2]={ENCODER_LEFT_SPEED_SCALE,ENCODER_RIGHT_SPEED_SCALE};
    for(int i=0;i<2;++i) {
        const double u=std::abs(cmd[i]);const bool blocked=plant.blocked==i || plant.blocked==2;
        if(!rolling[i] && u>=(i ? 1250 : 1280)+plant.threshold_delta) rolling[i]=true;
        const double target=!blocked && rolling[i] ? PlantTarget(i,u)*gain[i]*(cmd[i]>=0 ? 1 : -1)*motor[i] : 0;
        velocity[i]+=(target-velocity[i])*(1-std::exp(-.005/tau[i]));
        if(blocked) velocity[i]=0;
        if(u<1100 && std::fabs(velocity[i])<.5) rolling[i]=false;
        // 启动完成后持续90速度=45raw，属于可信域，不能用无效尖峰666来冒充超速验证。
        if(inject && plant.overspeed==i && now_ms>=6000) velocity[i]=90;
        raw[i]=phase[i]*velocity[i]*.5;feedback[i]=(int)std::lround(raw[i]*scale[i]);
    }
}
static ControlDriveStatus Status() { ControlDriveStatus s;Control_GetDriveStatus(&s);return s; }
static void ControlTick(int elapsed_ms) {
    const uint64_t previous_ms=now_ms;
    now_ms+=elapsed_ms;
    if(now_ms/20!=previous_ms/20) {
        Control_SetTurningCenter(IMAGE_CENTER_X+track_center_offset);
#if PARKING_ENABLE
        ParkingVision v;v.frame_id=++frame_id;v.timestamp_ms=now_ms;
        v.cross_candidate=track_special;Control_SetParkingVision(v);
#endif
    }
    Control_Update5ms();
}
static void Tick(int ms=5) {
    for(int t=0;t<ms;t+=5) {
        PlantStep();
        ControlTick(5);
    }
}
static bool Check(bool value,const char *message) {
    if(!value) std::fprintf(stderr,"ASSERT %s: %s (t=%llu)\n",scenario_name,message,(unsigned long long)now_ms);
    return value;
}
static bool CheckLatched(const std::string &fault,int ms) {
    bool ok=true;
    for(int t=0;t<ms;t+=5) {
        Tick();const auto s=Status();
        if(cmd_l || cmd_r || Control_IsRunning() || fault!=s.motor_fault) {ok=false;break;}
    }
    return Check(ok,"fault must remain latched with both outputs zero");
}
static int ReplayBenchOverspeed(const char *path) {
    FILE *input=std::fopen(path,"r");
    if(!input) {std::perror(path);return 2;}
    track_center_offset=55;
    Control_Init();
    Control_SetServoPid(5,0,0);
    Control_SetMotorDiff(3);
    Control_SetMotorBaseSpeed(35);
    Tick(40);
    Control_SetRunState(1);
    for(int wait=0;!Control_IsRunning() && wait<2500;wait+=5) Tick();
    bool ok=Check(Control_IsRunning(),"bench replay launch failed");
    int elapsed=0, samples=0, before_l=0, before_r=0;
    while(std::fscanf(input,"%d %lf %lf",&elapsed,&raw[0],&raw[1])==3) {
        velocity[0]=raw[0]*ENCODER_LEFT_SPEED_SCALE;
        velocity[1]=raw[1]*ENCODER_RIGHT_SPEED_SCALE;
        feedback[0]=(int)std::lround(velocity[0]);
        feedback[1]=(int)std::lround(velocity[1]);
        before_l=cmd_l;before_r=-cmd_r;
        ControlTick(elapsed);
        ++samples;
    }
    std::fclose(input);
    const auto peak=Status();
    ok=Check(samples>100 && peak.left_speed==22 && peak.right_speed==34 &&
             std::fabs(peak.right_target-21.93)<.1f,"bench peak or steering target not reproduced") && ok;
    ok=Check(before_l>0 && cmd_l>=before_l-20,"mild right overspeed cut the left motor") && ok;
    ok=Check(before_r>0 && -cmd_r>0 && -cmd_r<before_r,"mild overspeed did not reduce only the right PWM") && ok;
    const int limited_l=cmd_l,limited_r=-cmd_r;
    // 从清零前的实测转速切换到轮子模型，避免把旧代码断电后的转速当作新版响应。
    rolling[0]=rolling[1]=true;
    Tick(1600);
    const auto recovered=Status();
    ok=Check(Control_IsRunning() && std::strcmp(recovered.motor_fault,"none")==0 &&
             recovered.left_speed>5 && recovered.right_speed>5 &&
             recovered.left_pwm>0 && recovered.right_pwm>0,"did not recover from mild single-wheel overspeed") && ok;
    ok=Check(polarity_errors==0 && cap_errors==0,"unsafe output during bench replay") && ok;
    std::printf("RESULT scenario=%s speed=%d/%d pwm=%d/%d->%d/%d recovered=%d/%d fault=%s\n",
                scenario_name,peak.left_speed,peak.right_speed,before_l,before_r,limited_l,limited_r,
                recovered.left_speed,recovered.right_speed,recovered.motor_fault);
    std::printf("%s: %s\n",ok ? "PASS" : "FAIL",scenario_name);
    return ok ? 0 : 1;
}

static bool CheckSpeedStage(ControlRoadMode road,float goal,const char *message) {
    const auto status=Status();
    return Check(Control_IsRunning() && std::strcmp(status.motor_fault,"none")==0 &&
                 status.road_mode==road && std::fabs(status.speed_goal-goal)<.1f &&
                 std::fabs(status.target_speed-goal)<.1f && velocity[0]>5 && velocity[1]>5,message);
}

static int ReplayFastTrack() {
    fast_track=true;
    Control_Init();
    Control_SetServoPid(5,0,0);
    Tick(40);
    bool ok=Check(Status().base_speed==70,"default launch must request twice the previous speed");
    Control_SetRunState(1);

    bool saw_start_assist=false, jumped=false, stayed_bounded=true;
    uint64_t ready_at=0;
    int direct_ms=-1, rise_l=0, rise_r=0;
    for(int wait=0;!jumped && wait<4500;wait+=5) {
        const auto previous=Status();
        Tick();
        const auto status=Status();
        if(!Control_IsRunning() || status.road_mode!=CONTROL_ROAD_STRAIGHT) continue;
        if(status.left_start_assist || status.right_start_assist) {
            saw_start_assist=true;
            stayed_bounded=stayed_bounded && status.target_speed<=CONTROL_SPEED_CURVE_MAX;
            continue;
        }
        if(!ready_at) ready_at=now_ms;
        if(std::fabs(status.target_speed-70)<.1f) {
            jumped=true;
            direct_ms=(int)(now_ms-ready_at);
            rise_l=status.left_pwm-previous.left_pwm;
            rise_r=status.right_pwm-previous.right_pwm;
        }
    }
    ok=Check(saw_start_assist && stayed_bounded,"straight launch must wait for both wheels to start") && ok;
    ok=Check(jumped && direct_ms<=5,"straight target must step to 70 within one tick of both wheels starting") && ok;
    ok=Check(rise_l>=20 && rise_r>=20 && rise_l<=30 && rise_r<=30,
             "both PWM outputs must use the faster straight limit") && ok;

    Tick(500);
    const auto short_straight=Status();
    const double short_l=velocity[0],short_r=velocity[1];
    ok=Check(short_straight.target_speed>=67 && short_l>=53 && short_r>=53,
             "short straight did not track the step target on both wheels") && ok;
    Tick(1000);
    ok=CheckSpeedStage(CONTROL_ROAD_STRAIGHT,70,"straight did not request speed 70") && ok;
    const double straight_l=velocity[0],straight_r=velocity[1];
    ok=Check(straight_l>=64 && straight_r>=64,"both wheels must track the increased straight speed") && ok;

    track_center_offset=12;
    Tick(1000);
    ok=CheckSpeedStage(CONTROL_ROAD_CURVE,45,"straight-to-curve transition must settle at 45") && ok;
    track_center_offset=55;
    Tick(1000);
    ok=CheckSpeedStage(CONTROL_ROAD_SHARP,38,"sharp curve must hold the capped target of 38") && ok;
#if PARKING_ENABLE
    track_center_offset=0;
    track_special=true;
    Tick(1000);
    ok=CheckSpeedStage(CONTROL_ROAD_SPECIAL,42,"special section must hold the capped target of 42") && ok;
#endif
    ok=Check(polarity_errors==0 && cap_errors==0 && max_pwm<=2000,
             "high-speed run exceeded the PWM limit or changed wiring") && ok;
    Control_SetRunState(0);Tick();
    ok=Check(!Control_IsRunning() && cmd_l==0 && cmd_r==0,"STOP failed after high-speed test") && ok;
    std::printf("RESULT scenario=%s direct_ms=%d pwm_step=%d/%d short_goal=%.2f short_speed=%.2f/%.2f "
                "straight_speed=%.2f/%.2f max_pwm=%d\n",
                scenario_name,direct_ms,rise_l,rise_r,short_straight.target_speed,short_l,short_r,
                straight_l,straight_r,max_pwm);
    std::printf("%s: %s\n",ok ? "PASS" : "FAIL",scenario_name);
    return ok ? 0 : 1;
}

int main(int argc,char **argv) {
    scenario_name=argc>1 ? argv[1] : "normal";
    if(std::strcmp(scenario_name,"bench_overspeed")==0)
        return argc==3 ? ReplayBenchOverspeed(argv[2]) : 2;
    if(std::strcmp(scenario_name,"fast_track")==0) return ReplayFastTrack();
    const double seconds=argc>2 ? std::atof(argv[2]) : 8;
    const int base=argc>3 ? std::atoi(argv[3]) : CONTROL_SPEED_DEFAULT;
    const Scenario *chosen=nullptr;
    for(const auto &s:cases) if(std::strcmp(s.name,scenario_name)==0) chosen=&s;
    if(!chosen || seconds<6 || seconds>60) {std::fprintf(stderr,"invalid scenario/duration\n");return 2;}
    plant=*chosen;
    bool ok=Check(MOTOR_CLOSED_LOOP_LEFT_POLARITY==1 && MOTOR_CLOSED_LOOP_RIGHT_POLARITY==-1,"fixed +1/-1 wiring required");
    ok=Check(CONTROL_MOTOR_PWM_LIMIT<=2000,"configured PWM cap must not exceed 2000") && ok;
    FILE *trace=argc>4 ? std::fopen(argv[4],"w") : nullptr;
    if(argc>4 && !trace) {std::perror("trace");return 2;}
    if(trace) std::fprintf(trace,"t,goal,target_l,target_r,v_l,v_r,raw_l,raw_r,feedback_l,feedback_r,pwm_l,pwm_r,fault\n");
    const bool tight_curve=std::strcmp(scenario_name,"tight_curve")==0;
    track_center_offset=tight_curve ? 55 : 0;
    Control_Init();
    Control_SetServoPid(tight_curve ? 5 : 0,0,0);
    Control_SetMotorDiff(tight_curve ? 20 : 3);
    Control_SetMotorBaseSpeed(base);Tick(40);Control_SetRunState(1);
    const uint64_t requested_ms=now_ms;
    std::string first_fault="none";double fault_t=-1,error_l=0,error_r=0;
    int samples=0,limit_samples=0,late_samples=0;
    for(int step=0;step<(int)((seconds+2)*200);++step) {
        Tick();const auto s=Status();const double t=(now_ms-requested_ms)*.001;
        if(trace) std::fprintf(trace,"%.3f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%d,%d,%d,%d,%s\n",t,
            s.speed_goal,s.left_target,s.right_target,velocity[0],velocity[1],raw[0],raw[1],feedback[0],feedback[1],cmd_l,cmd_r,s.motor_fault);
        if(std::strcmp(s.motor_fault,"none")!=0) {first_fault=s.motor_fault;fault_t=t;break;}
        if(t>=seconds) {error_l+=std::fabs(s.left_target-velocity[0]);error_r+=std::fabs(s.right_target-velocity[1]);++samples;}
        if(t>=4) {++late_samples;if(std::max(std::abs(cmd_l),std::abs(cmd_r))>=CONTROL_MOTOR_PWM_LIMIT-1) ++limit_samples;}
    }
    if(trace) std::fclose(trace);
    const auto before=Status();const double physical_l=velocity[0],physical_r=velocity[1];
    const bool abnormal=std::strcmp(chosen->fault,"none")!=0;
    const double mae_l=samples ? error_l/samples : -1,mae_r=samples ? error_r/samples : -1;
    ok=Check(first_fault==chosen->fault,"unexpected first fault (or required fault missing)") && ok;
    ok=Check(polarity_errors==0,"controller changed fixed motor polarity") && ok;
    ok=Check(cap_errors==0,"an output exceeded PWM cap") && ok;
    if(!abnormal) {
        ok=Check(Control_IsRunning() && velocity[0]>5 && velocity[1]>5,"both physical wheels must keep moving FORWARD") && ok;
        ok=Check(samples>0 && mae_l<5 && mae_r<5,"both wheels must track within mean error 5") && ok;
        ok=Check(late_samples>0 && limit_samples<late_samples/10,"persistent PWM saturation") && ok;
        if(tight_curve) {
            ok=Check(before.road_mode==CONTROL_ROAD_SHARP &&
                     std::min(before.left_target,before.right_target)<10,
                     "the inner wheel must be tested at the low curve target") && ok;
        }
        Control_SetRunState(0);Tick();ok=Check(!Control_IsRunning() && !cmd_l && !cmd_r,"STOP failed") && ok;
    } else if(first_fault!="none") {
        ok=Check(!Control_IsRunning() && !cmd_l && !cmd_r,"fault did not immediately stop both motors") && ok;
        Control_SetRunState(1);ok=CheckLatched(first_fault,2300) && ok;
        Control_SetRunState(0);Tick();Control_SetRunState(1);ok=CheckLatched(first_fault,2300) && ok;
        // 明确修复模拟硬件后，只有显式RESET可清锁存，START无此权限。
        plant=cases[0];inject=false;Tick(500);
#if PARKING_ENABLE
        Control_ResetParking();Tick(40);
        ok=Check(std::strcmp(Status().motor_fault,"none")==0,"explicit reset did not clear fault") && ok;
        // 历史编译故意保留错误scale，显式复位也不能修好此配置，不期待重新驱动成功。
        if(std::strcmp(scenario_name,"legacy_scale")!=0) {
            Control_SetRunState(1);Tick(5000);
            ok=Check(Control_IsRunning() && std::strcmp(Status().motor_fault,"none")==0 && velocity[0]>5 && velocity[1]>5,
                     "fixed hardware did not restart after explicit reset") && ok;
        }
#endif
        ok=Check(polarity_errors==0 && cap_errors==0,"unsafe output during fault/recovery checks") && ok;
    }
    std::printf("RESULT scenario=%s base=%d expected=%s fault=%s fault_t=%.3f v_l=%.2f v_r=%.2f feedback_l=%d feedback_r=%d goal=%.2f "
                "max_pwm=%d mean_err_l=%.3f mean_err_r=%.3f polarity_errors=%u cap_errors=%u\n",scenario_name,base,chosen->fault,
                first_fault.c_str(),fault_t,physical_l,physical_r,before.left_speed,before.right_speed,before.speed_goal,max_pwm,mae_l,mae_r,polarity_errors,cap_errors);
    std::printf("%s: %s\n",ok ? "PASS" : "FAIL",scenario_name);return ok ? 0 : 1;
}
