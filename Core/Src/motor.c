#include "motor.h"
#include "debug.h"
#include <string.h>
#include <math.h>

Motor_Handle g_motor[MOTOR_COUNT];

typedef struct {
    TIM_HandleTypeDef *htim_encoder;
    TIM_HandleTypeDef *htim_pwm;
    uint32_t           pwm_channel;
    uint32_t           pwm_period;
} Motor_HW_Map;

static const Motor_HW_Map motor_hw[MOTOR_COUNT] = {

    { &htim1, &htim2, TIM_CHANNEL_1, 99 },

    { &htim3, &htim2, TIM_CHANNEL_2, 99 },

    { &htim4, &htim2, TIM_CHANNEL_3, 99 },

    { &htim8, &htim2, TIM_CHANNEL_4, 99 },
};

static const struct {
    GPIO_TypeDef *in1_port;  uint16_t in1_pin;
    GPIO_TypeDef *in2_port;  uint16_t in2_pin;
} motor_dir_pins[MOTOR_COUNT] = {

    { GPIOB, GPIO_PIN_0,  GPIOB, GPIO_PIN_1  },

    { GPIOB, GPIO_PIN_2,  GPIOB, GPIO_PIN_10 },

    { GPIOB, GPIO_PIN_11, GPIOB, GPIO_PIN_12 },

    { GPIOB, GPIO_PIN_13, GPIOB, GPIO_PIN_14 },
};

void Motor_InitAll(void)
{

    GPIO_InitTypeDef gpio_dir = {0};
    gpio_dir.Mode  = GPIO_MODE_OUTPUT_PP;
    gpio_dir.Pull  = GPIO_NOPULL;
    gpio_dir.Speed = GPIO_SPEED_FREQ_LOW;

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        gpio_dir.Pin = motor_dir_pins[i].in1_pin;
        HAL_GPIO_Init(motor_dir_pins[i].in1_port, &gpio_dir);
        gpio_dir.Pin = motor_dir_pins[i].in2_pin;
        HAL_GPIO_Init(motor_dir_pins[i].in2_port, &gpio_dir);

        HAL_GPIO_WritePin(motor_dir_pins[i].in1_port, motor_dir_pins[i].in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(motor_dir_pins[i].in2_port, motor_dir_pins[i].in2_pin, GPIO_PIN_SET);
    }
    DBG_DEBUG(TAG_MOTOR, "TB6612 direction pins configured: PB0/1/2/10/11/12/13/14");

    Motor_Init(MOTOR_ID_1, 13, 30.0f, MOTOR_DIR_REVERSE, false);
    Motor_Init(MOTOR_ID_2, 13, 30.0f, MOTOR_DIR_FORWARD, false);
    Motor_Init(MOTOR_ID_3, 13, 30.0f, MOTOR_DIR_REVERSE, true);
    Motor_Init(MOTOR_ID_4, 13, 30.0f, MOTOR_DIR_FORWARD, true);

    HAL_TIM_Encoder_Start(&htim1, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim3, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim4, TIM_CHANNEL_ALL);
    HAL_TIM_Encoder_Start(&htim8, TIM_CHANNEL_ALL);
    DBG_DEBUG(TAG_MOTOR, "Encoder timers started: TIM1,TIM3,TIM4,TIM8");

    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_4);
    DBG_DEBUG(TAG_MOTOR, "PWM outputs started: TIM2 CH1~CH4");

    DBG_INFO(TAG_MOTOR, "All 4 motors ready (13PPR, x4=52cnt/rev, IncPID Kp=0.001 Ki=0.015 Kd=0.00001)");
}

void Motor_Init(uint8_t id, uint16_t ppr, float gear_ratio, int8_t dir_sign, bool invert)
{
    if (id >= MOTOR_COUNT) {
        DBG_ERROR(TAG_MOTOR, "Motor_Init: invalid id=%d", id);
        return;
    }

    Motor_Handle *m = &g_motor[id];
    memset(m, 0, sizeof(Motor_Handle));

    m->htim_encoder  = motor_hw[id].htim_encoder;
    m->htim_pwm      = motor_hw[id].htim_pwm;
    m->pwm_channel   = motor_hw[id].pwm_channel;
    m->pwm_period    = motor_hw[id].pwm_period;

    m->in1_port = motor_dir_pins[id].in1_port;
    m->in1_pin  = motor_dir_pins[id].in1_pin;
    m->in2_port = motor_dir_pins[id].in2_port;
    m->in2_pin  = motor_dir_pins[id].in2_pin;

    m->encoder_ppr  = ppr;
    m->encoder_cnt_per_rev = (int32_t)ppr * 4;
    m->gear_ratio   = (gear_ratio > 0.0f) ? gear_ratio : 1.0f;
    m->direction_sign = (dir_sign >= 0) ? 1 : -1;
    m->invert_dir   = invert;

    m->raw_count      = (int32_t)__HAL_TIM_GET_COUNTER(m->htim_encoder);
    m->prev_raw_count = m->raw_count;

    PID_Init(&m->pid_speed, 0.001f, 0.015f, 0.00001f, -1.0f, 1.0f);

    m->mode = MOTOR_MODE_OPEN_LOOP;
    m->duty = 0.0f;
    m->target_speed_rpm = 0.0f;

    DBG_DEBUG(TAG_MOTOR, "M%d init: PPR=%d, gear=%.0f:1, cnt/rev=%ld, dir=%d, invert=%d, PWM_period=%lu",
              id + 1, ppr, (double)m->gear_ratio, (long)m->encoder_cnt_per_rev,
              dir_sign, invert, (unsigned long)m->pwm_period);
}

static int32_t Motor_ReadEncoder(Motor_Handle *m)
{

    int32_t raw = (int32_t)(uint16_t)__HAL_TIM_GET_COUNTER(m->htim_encoder);

    int32_t delta = raw - m->prev_raw_count;

    if (delta > 32767) {
        delta -= 65536;
    } else if (delta < -32767) {
        delta += 65536;
    }

    m->prev_raw_count = raw;
    m->raw_count = raw;
    m->count_delta = delta;
    m->total_count += delta;

    return delta;
}

void Motor_Update(uint8_t id, float dt)
{
    if (id >= MOTOR_COUNT) return;
    if (dt <= 0.0f) return;

    Motor_Handle *m = &g_motor[id];

    int32_t delta = Motor_ReadEncoder(m);

    float speed_counts_per_sec = (float)delta / dt;
    float motor_shaft_rpm = (speed_counts_per_sec * 60.0f) / (float)m->encoder_cnt_per_rev
                            * m->direction_sign;
    m->speed_rpm = motor_shaft_rpm / m->gear_ratio;

    m->position = (float)m->total_count / (float)m->encoder_cnt_per_rev
                  * m->direction_sign;

    if (m->mode == MOTOR_MODE_SPEED) {
        PID_SetSetpoint(&m->pid_speed, m->target_speed_rpm);
        m->duty = PID_Compute(&m->pid_speed, m->speed_rpm, dt);
    }

    float abs_duty = fabsf(m->duty);
    if (abs_duty > 1.0f) abs_duty = 1.0f;

    uint32_t pulse = (uint32_t)(abs_duty * (float)m->pwm_period);

    if (m->duty > 0.001f) {

        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, m->invert_dir ? GPIO_PIN_RESET : GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, m->invert_dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
    } else if (m->duty < -0.001f) {

        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, m->invert_dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, m->invert_dir ? GPIO_PIN_RESET : GPIO_PIN_SET);
    } else {

        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
        pulse = 0;
    }

    __HAL_TIM_SET_COMPARE(m->htim_pwm, m->pwm_channel, pulse);
}

void Motor_UpdateAll(float dt)
{

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        Motor_Update(i, dt);
    }
}

void Motor_SetDuty(uint8_t id, float duty)
{
    if (id >= MOTOR_COUNT) return;
    Motor_Handle *m = &g_motor[id];

    if (duty > 1.0f)  duty = 1.0f;
    if (duty < -1.0f) duty = -1.0f;

    m->duty = duty;
    m->mode = MOTOR_MODE_OPEN_LOOP;
}

void Motor_SetSpeed(uint8_t id, float rpm)
{
    if (id >= MOTOR_COUNT) return;
    Motor_Handle *m = &g_motor[id];

    bool need_reset = (m->mode != MOTOR_MODE_SPEED) || (m->target_speed_rpm == 0.0f);

    m->target_speed_rpm = rpm;
    m->mode = MOTOR_MODE_SPEED;

    PID_SetSetpoint(&m->pid_speed, rpm);

    if (need_reset) {
        PID_Reset(&m->pid_speed, m->speed_rpm);
    }
}

void Motor_SetMode(uint8_t id, Motor_Mode mode)
{
    if (id >= MOTOR_COUNT) return;
    g_motor[id].mode = mode;
}

void Motor_Stop(uint8_t id)
{
    if (id >= MOTOR_COUNT) return;
    Motor_Handle *m = &g_motor[id];

    m->duty = 0.0f;
    m->target_speed_rpm = 0.0f;
    m->mode = MOTOR_MODE_OPEN_LOOP;
    __HAL_TIM_SET_COMPARE(m->htim_pwm, m->pwm_channel, 0);
    PID_Reset(&m->pid_speed, m->speed_rpm);

    HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
}

int32_t Motor_GetEncoderCount(uint8_t id)
{
    if (id >= MOTOR_COUNT) return 0;
    return g_motor[id].raw_count;
}

int32_t Motor_GetEncoderDelta(uint8_t id)
{
    if (id >= MOTOR_COUNT) return 0;
    return g_motor[id].count_delta;
}

float Motor_GetSpeed(uint8_t id)
{
    if (id >= MOTOR_COUNT) return 0.0f;
    return g_motor[id].speed_rpm;
}

float Motor_GetPosition(uint8_t id)
{
    if (id >= MOTOR_COUNT) return 0.0f;
    return g_motor[id].position;
}

void Motor_SetSpeedPID(uint8_t id, float Kp, float Ki, float Kd)
{
    if (id >= MOTOR_COUNT) return;

    PID_SetTunings(&g_motor[id].pid_speed, Kp, Ki, Kd);
}

void Motor_StopAll(void)
{

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        Motor_Handle *m = &g_motor[i];
        m->duty = 0.0f;
        m->target_speed_rpm = 0.0f;
        m->mode = MOTOR_MODE_OPEN_LOOP;
        __HAL_TIM_SET_COMPARE(m->htim_pwm, m->pwm_channel, 0);
        PID_Reset(&m->pid_speed, m->speed_rpm);
    }

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        Motor_Handle *m = &g_motor[i];
        HAL_GPIO_WritePin(m->in1_port, m->in1_pin, GPIO_PIN_SET);
        HAL_GPIO_WritePin(m->in2_port, m->in2_pin, GPIO_PIN_SET);
    }
}

void Motor_SetAllSpeeds(float rpm1, float rpm2, float rpm3, float rpm4)
{

    float targets[4] = { rpm1, rpm2, rpm3, rpm4 };
    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        Motor_Handle *m = &g_motor[i];
        m->target_speed_rpm = targets[i];
        m->mode = MOTOR_MODE_SPEED;
        PID_SetSetpoint(&m->pid_speed, targets[i]);
    }
}

void Motor_SetLeftRightSpeed(float left_rpm, float right_rpm)
{

    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
        Motor_Handle *m = &g_motor[i];

        float target = (i == MOTOR_LEFT_FRONT || i == MOTOR_LEFT_REAR) ? left_rpm : right_rpm;
        m->target_speed_rpm = target;
        m->mode = MOTOR_MODE_SPEED;
        PID_SetSetpoint(&m->pid_speed, target);
    }
}
