#ifndef __PID_H__
#define __PID_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>

typedef struct {
    float Kp;
    float Ki;
    float Kd;

    float setpoint;
    float prev_error;
    float prev2_error;

    float prev_output;
    float out_min;
    float out_max;

    float output;
} PID_Controller;

void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float out_min, float out_max);

void PID_SetSetpoint(PID_Controller *pid, float setpoint);

void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd);

void PID_Reset(PID_Controller *pid, float measurement);

float PID_Compute(PID_Controller *pid, float measure, float dt);

#ifdef __cplusplus
}
#endif

#endif
