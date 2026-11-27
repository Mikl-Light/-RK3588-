#include "pid.h"
#include <string.h>

void PID_Init(PID_Controller *pid, float Kp, float Ki, float Kd,
              float out_min, float out_max)
{

    memset(pid, 0, sizeof(PID_Controller));

    pid->Kp      = Kp;
    pid->Ki      = Ki;
    pid->Kd      = Kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
}

void PID_SetSetpoint(PID_Controller *pid, float setpoint)
{

    pid->setpoint = setpoint;
}

void PID_SetTunings(PID_Controller *pid, float Kp, float Ki, float Kd)
{
    pid->Kp = Kp;
    pid->Ki = Ki;
    pid->Kd = Kd;
}

void PID_Reset(PID_Controller *pid, float measurement)
{

    pid->prev_output = pid->output;

    float error = pid->setpoint - measurement;

    pid->prev_error  = error;
    pid->prev2_error = error;
}

float PID_Compute(PID_Controller *pid, float measure, float dt)
{

    if (dt < 0.000001f) {
        return pid->output;
    }

    float error = pid->setpoint - measure;

    float p_term = pid->Kp * (error - pid->prev_error);

    float i_term = pid->Ki * error * dt;

    float d_term = pid->Kd * (error - 2.0f * pid->prev_error + pid->prev2_error) / dt;

    float output = pid->prev_output + p_term + i_term + d_term;

    if (output > pid->out_max) {
        output = pid->out_max;
    } else if (output < pid->out_min) {
        output = pid->out_min;
    }

    pid->prev2_error = pid->prev_error;
    pid->prev_error  = error;
    pid->prev_output = output;
    pid->output      = output;

    return output;
}
