#ifndef __MOTOR_H__
#define __MOTOR_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "tim.h"
#include "pid.h"
#include <stdbool.h>

#define MOTOR_ID_1    0
#define MOTOR_ID_2    1
#define MOTOR_ID_3    2
#define MOTOR_ID_4    3
#define MOTOR_COUNT   4

#define MOTOR_LEFT_FRONT   MOTOR_ID_1
#define MOTOR_LEFT_REAR    MOTOR_ID_3
#define MOTOR_RIGHT_FRONT  MOTOR_ID_2
#define MOTOR_RIGHT_REAR   MOTOR_ID_4

#define MOTOR_DIR_FORWARD   1
#define MOTOR_DIR_REVERSE  -1
#define MOTOR_DIR_STOP      0

typedef enum {
    MOTOR_MODE_OPEN_LOOP = 0,
    MOTOR_MODE_SPEED,
} Motor_Mode;

typedef struct {

    TIM_HandleTypeDef *htim_encoder;
    TIM_HandleTypeDef *htim_pwm;
    uint32_t           pwm_channel;

    uint16_t encoder_ppr;
    int32_t  encoder_cnt_per_rev;
    int8_t   direction_sign;

    int32_t  raw_count;
    int32_t  prev_raw_count;
    int32_t  count_delta;
    int64_t  total_count;
    float    speed_rpm;
    float    position;

    Motor_Mode mode;
    PID_Controller pid_speed;
    float    duty;
    float    target_speed_rpm;

    uint32_t pwm_period;

    float    gear_ratio;
    bool     invert_dir;

    GPIO_TypeDef *in1_port;
    uint16_t      in1_pin;
    GPIO_TypeDef *in2_port;
    uint16_t      in2_pin;
} Motor_Handle;

extern Motor_Handle g_motor[MOTOR_COUNT];

void Motor_InitAll(void);

void Motor_Init(uint8_t id, uint16_t ppr, float gear_ratio, int8_t dir_sign, bool invert);

void Motor_Update(uint8_t id, float dt);

void Motor_UpdateAll(float dt);

void Motor_SetDuty(uint8_t id, float duty);

void Motor_SetSpeed(uint8_t id, float rpm);

void Motor_SetMode(uint8_t id, Motor_Mode mode);

void Motor_Stop(uint8_t id);

int32_t Motor_GetEncoderCount(uint8_t id);

int32_t Motor_GetEncoderDelta(uint8_t id);

float Motor_GetSpeed(uint8_t id);

float Motor_GetPosition(uint8_t id);

void Motor_SetSpeedPID(uint8_t id, float Kp, float Ki, float Kd);

void Motor_StopAll(void);

void Motor_SetLeftRightSpeed(float left_rpm, float right_rpm);

void Motor_SetAllSpeeds(float rpm1, float rpm2, float rpm3, float rpm4);

#ifdef __cplusplus
}
#endif

#endif
