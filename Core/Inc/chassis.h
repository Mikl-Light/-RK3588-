#ifndef __CHASSIS_H__
#define __CHASSIS_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include <stdbool.h>
#define CHASSIS_HB_PERIOD_MS    200u
#define CHASSIS_HB_TIMEOUT_MS   600u

typedef enum {
    CHASSIS_STATE_IDLE = 0,
    CHASSIS_STATE_TURNING,
    CHASSIS_STATE_MOVING,
    CHASSIS_STATE_MANUAL,
    CHASSIS_STATE_DONE,
    CHASSIS_STATE_LOST,
} Chassis_State;

typedef struct {
    float wheel_diameter;
    float wheel_base_x;
    float wheel_base_y;
    float max_speed;
    float max_angular;
    float heading_tolerance;
    float distance_tolerance;
} Chassis_Config;

void Chassis_Init(const Chassis_Config *cfg);

void Chassis_GetDefaultConfig(Chassis_Config *cfg);

void Chassis_Update(float dt);

void Chassis_MoveMecanum(float vx, float vy, float omega);

bool Chassis_GoDirection(float heading_deg, float speed_mps, float distance_m);

void Chassis_MoveManual(float linear_mps, float angular_degps);

void Chassis_SetWheelSpeed(uint8_t wheel_id, float rpm);

void Chassis_SetWheelDuty(uint8_t wheel_id, float duty);

void Chassis_StopWheel(uint8_t wheel_id);

void Chassis_Stop(void);

Chassis_State Chassis_GetState(void);

float Chassis_GetCurrentHeading(void);

float Chassis_GetTraveledDistance(void);

float Chassis_GetRemainingDistance(void);

void Chassis_HeartbeatTask(void);

void Chassis_OnHeartbeatAck(uint16_t seq);

bool Chassis_IsLinkLost(void);

void Chassis_SetFailsafeEnabled(bool en);

bool Chassis_IsFailsafeEnabled(void);

const char *Chassis_GetStateName(void);

#ifdef __cplusplus
}
#endif

#endif
