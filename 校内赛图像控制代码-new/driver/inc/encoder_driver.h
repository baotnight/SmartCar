#ifndef DRIVER_ENCODER_DRIVER_H
#define DRIVER_ENCODER_DRIVER_H


int Encoder_DriverInit(void);
void Encoder_Update(void);
int Encoder_GetLeftSpeed(void);
int Encoder_GetRightSpeed(void);
/* 未乘 ENCODER_*_SPEED_SCALE 的原始读数（仅方向已由 DIR 引脚决定），用于上车标定与日志。 */
double Encoder_GetLeftRaw(void);
double Encoder_GetRightRaw(void);

#endif /* DRIVER_ENCODER_DRIVER_H */
