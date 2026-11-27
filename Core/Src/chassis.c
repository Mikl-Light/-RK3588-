#include "chassis.h"
#include "debug.h"
#include "motor.h"
#include "ahrs.h"
#include "pid.h"
#include "uart_io.h"
#include <math.h>
#include <string.h>

#define DEFAULT_WHEEL_DIAMETER   0.080f
#define DEFAULT_WHEEL_BASE_X     0.075f
#define DEFAULT_WHEEL_BASE_Y     0.075f
#define DEFAULT_MAX_SPEED        1.0f
#define DEFAULT_MAX_ANGULAR      3.0f
#define DEFAULT_HEADING_TOL      3.0f
#define DEFAULT_DISTANCE_TOL     0.02f

#ifndef M_PI
#define M_PI 3.14159265f
#endif

static struct {
    Chassis_State state;
    Chassis_Config cfg;

    float target_heading;
    float target_speed;
    float target_distance;
    float traveled_distance;

    float cmd_vx;
    float cmd_vy;
    float cmd_omega;

    PID_Controller pid_heading;

    float prev_pos[4];

    uint32_t hb_last_tx_ms;
    uint16_t hb_seq;
    uint32_t ack_last_rx_ms;
    bool     ack_ever_rx;
    bool     link_lost;
    uint32_t lost_since_ms;
    bool     failsafe_en;

} chassis;

static float Clamp(float val, float min, float max)
{
    if (val > max) return max;
    if (val < min) return min;
    return val;
}

static float MpsToRPM(float mps)
{
    if (chassis.cfg.wheel_diameter <= 0.0f) return 0.0f;
    return mps * 60.0f / (M_PI * chassis.cfg.wheel_diameter);
}

static float RevToMeters(float rev)
{
    return rev * M_PI * chassis.cfg.wheel_diameter;
}

static void UpdateDistance(void)
{
    float sum_delta = 0.0f;
    for (int i = 0; i < 4; i++) {
        float pos = Motor_GetPosition((uint8_t)i);
        float delta = RevToMeters(pos - chassis.prev_pos[i]);
        sum_delta += fabsf(delta);
        chassis.prev_pos[i] = pos;
    }

    chassis.traveled_distance += sum_delta / 4.0f;
}

static void ResetDistance(void)
{
    chassis.traveled_distance = 0.0f;
    for (int i = 0; i < 4; i++) {
        chassis.prev_pos[i] = Motor_GetPosition((uint8_t)i);
    }
}

static void SetMecanumDrive(float vx, float vy, float omega)
{
    float R = chassis.cfg.wheel_diameter / 2.0f;
    float L = chassis.cfg.wheel_base_x + chassis.cfg.wheel_base_y;

    if (R <= 0.0f || L <= 0.0f) return;

    vx    = Clamp(vx,    -chassis.cfg.max_speed,   chassis.cfg.max_speed);
    vy    = Clamp(vy,    -chassis.cfg.max_speed,   chassis.cfg.max_speed);
    omega = Clamp(omega, -chassis.cfg.max_angular, chassis.cfg.max_angular);

    float w[4];
    w[0] = ( vx - vy - omega * L) / R;
    w[1] = ( vx + vy + omega * L) / R;
    w[2] = ( vx + vy - omega * L) / R;
    w[3] = ( vx - vy + omega * L) / R;

    float rpm[4];
    float max_rpm = MpsToRPM(chassis.cfg.max_speed);
    for (int i = 0; i < 4; i++) {
        rpm[i] = w[i] * 60.0f / (2.0f * M_PI);
        rpm[i] = Clamp(rpm[i], -max_rpm, max_rpm);
    }

    Motor_SetAllSpeeds(rpm[0], rpm[1], rpm[2], rpm[3]);
}

static void StopAllMotors(void)
{
    Motor_StopAll();
}

static void Chassis_FailsafeStop(void)
{
    chassis.cmd_vx    = 0.0f;
    chassis.cmd_vy    = 0.0f;
    chassis.cmd_omega = 0.0f;
    chassis.state     = CHASSIS_STATE_LOST;
    StopAllMotors();
}

void Chassis_HeartbeatTask(void)
{
    uint32_t now = HAL_GetTick();

    if (now - chassis.hb_last_tx_ms >= CHASSIS_HB_PERIOD_MS) {
        chassis.hb_last_tx_ms = now;
        chassis.hb_seq++;
        UART_IO_Printf("$HB,%u\r\n", chassis.hb_seq);
    }

    if (!chassis.failsafe_en || !chassis.ack_ever_rx) return;

    if (!chassis.link_lost &&
        now - chassis.ack_last_rx_ms > CHASSIS_HB_TIMEOUT_MS) {
        chassis.link_lost    = true;
        chassis.lost_since_ms = now;
        DBG_WARN(TAG_CHASSIS, "LINK LOST: no ACK for %ums -> failsafe STOP",
                 CHASSIS_HB_TIMEOUT_MS);
        Chassis_FailsafeStop();
    }
}

void Chassis_OnHeartbeatAck(uint16_t seq)
{
    uint32_t now = HAL_GetTick();

    (void)seq;

    if (!chassis.ack_ever_rx) {
        chassis.ack_ever_rx   = true;
        chassis.ack_last_rx_ms = now;
        DBG_INFO(TAG_CHASSIS, "Heartbeat armed (first ACK, seq=%u)", seq);
        return;
    }

    chassis.ack_last_rx_ms = now;
    if (chassis.link_lost) {
        chassis.link_lost = false;
        chassis.state     = CHASSIS_STATE_IDLE;
        DBG_INFO(TAG_CHASSIS, "LINK RECOVERED after %.1fs",
                 (double)(now - chassis.lost_since_ms) / 1000.0);
    }
}

bool Chassis_IsLinkLost(void)
{
    return chassis.link_lost;
}

void Chassis_SetFailsafeEnabled(bool en)
{
    chassis.failsafe_en = en;
    if (!en) {
        if (chassis.link_lost) {
            chassis.link_lost = false;
            chassis.state     = CHASSIS_STATE_IDLE;
            DBG_WARN(TAG_CHASSIS, "LINK LOST latch cleared by HB,OFF");
        }
        DBG_WARN(TAG_CHASSIS, "Failsafe DISABLED by command!");
    }
}

bool Chassis_IsFailsafeEnabled(void)
{
    return chassis.failsafe_en;
}

void Chassis_GetDefaultConfig(Chassis_Config *cfg)
{
    if (cfg == NULL) return;
    cfg->wheel_diameter    = DEFAULT_WHEEL_DIAMETER;
    cfg->wheel_base_x      = DEFAULT_WHEEL_BASE_X;
    cfg->wheel_base_y      = DEFAULT_WHEEL_BASE_Y;
    cfg->max_speed         = DEFAULT_MAX_SPEED;
    cfg->max_angular       = DEFAULT_MAX_ANGULAR;
    cfg->heading_tolerance = DEFAULT_HEADING_TOL;
    cfg->distance_tolerance = DEFAULT_DISTANCE_TOL;
}

void Chassis_Init(const Chassis_Config *cfg)
{
    memset(&chassis, 0, sizeof(chassis));

    if (cfg != NULL) {
        chassis.cfg = *cfg;
    } else {
        Chassis_GetDefaultConfig(&chassis.cfg);
    }

    PID_Init(&chassis.pid_heading, 2.0f, 0.1f, 0.05f, -5.0f, 5.0f);

    chassis.state = CHASSIS_STATE_IDLE;

    chassis.hb_last_tx_ms = HAL_GetTick();
    chassis.failsafe_en   = true;
    DBG_INFO(TAG_CHASSIS,
             "Chassis init (Mecanum): wheel=%.0fmm, Lx=%.0fmm, Ly=%.0fmm, "
             "max_spd=%.1fm/s, max_ang=%.1frad/s, hdg_tol=%.1f°, dist_tol=%.2fm",
             chassis.cfg.wheel_diameter * 1000.0f,
             chassis.cfg.wheel_base_x * 1000.0f,
             chassis.cfg.wheel_base_y * 1000.0f,
             chassis.cfg.max_speed, chassis.cfg.max_angular,
             chassis.cfg.heading_tolerance, chassis.cfg.distance_tolerance);
}

void Chassis_MoveMecanum(float vx, float vy, float omega)
{

    if (chassis.link_lost) return;

    if (chassis.state == CHASSIS_STATE_TURNING ||
        chassis.state == CHASSIS_STATE_MOVING) {
        Motor_StopAll();
    }

    chassis.cmd_vx    = vx;
    chassis.cmd_vy    = vy;
    chassis.cmd_omega = omega;
    chassis.state = CHASSIS_STATE_MANUAL;
    DBG_DEBUG(TAG_CHASSIS, "Mecanum: Vx=%.3f Vy=%.3f ωz=%.3f", (double)vx, (double)vy, (double)omega);
}

bool Chassis_GoDirection(float heading_deg, float speed_mps, float distance_m)
{
     if (chassis.link_lost) return false;

    if (chassis.state != CHASSIS_STATE_IDLE &&
        chassis.state != CHASSIS_STATE_DONE) {
        return false;
    }

    if (distance_m <= 0.0f) return false;
    speed_mps = Clamp(fabsf(speed_mps), 0.01f, chassis.cfg.max_speed);

    while (heading_deg < 0.0f)    heading_deg += 360.0f;
    while (heading_deg >= 360.0f) heading_deg -= 360.0f;

    chassis.target_heading  = heading_deg;
    chassis.target_speed    = speed_mps;
    chassis.target_distance = distance_m;

    ResetDistance();
    {

        float hdg_err = AHRS_AngleDiff(heading_deg, AHRS_GetHeading());
        PID_Reset(&chassis.pid_heading, -hdg_err);
    }

    chassis.state = CHASSIS_STATE_TURNING;
    DBG_INFO(TAG_CHASSIS, "GoDirection: heading=%.0f°, speed=%.2fm/s, dist=%.2fm",
             heading_deg, speed_mps, distance_m);
    return true;
}

void Chassis_MoveManual(float linear_mps, float angular_degps)
{

    float omega_radps = angular_degps * M_PI / 180.0f;
    Chassis_MoveMecanum(linear_mps, 0.0f, omega_radps);
}

void Chassis_Stop(void)
{
    DBG_INFO(TAG_CHASSIS, "STOP requested");
    chassis.state = CHASSIS_STATE_IDLE;
    chassis.cmd_vx = 0.0f;
    chassis.cmd_vy = 0.0f;
    chassis.cmd_omega = 0.0f;
    StopAllMotors();
}

void Chassis_SetWheelSpeed(uint8_t wheel_id, float rpm)
{
    if (chassis.link_lost) return;
    if (wheel_id < 1 || wheel_id > 4) return;
    Motor_SetSpeed(wheel_id - 1, rpm);
}

void Chassis_SetWheelDuty(uint8_t wheel_id, float duty)
{
    if (chassis.link_lost) return;
    if (wheel_id < 1 || wheel_id > 4) return;
    Motor_SetDuty(wheel_id - 1, duty);
}

void Chassis_StopWheel(uint8_t wheel_id)
{
    if (wheel_id < 1 || wheel_id > 4) return;
    Motor_Stop(wheel_id - 1);
}

void Chassis_Update(float dt)
{
    if (dt <= 0.0f) return;

    switch (chassis.state) {

    case CHASSIS_STATE_IDLE:
    case CHASSIS_STATE_DONE:
    case CHASSIS_STATE_LOST:
        break;

    case CHASSIS_STATE_MANUAL:
        SetMecanumDrive(chassis.cmd_vx, chassis.cmd_vy, chassis.cmd_omega);
        break;

    case CHASSIS_STATE_TURNING: {
        float current_heading = AHRS_GetHeading();
        float heading_error = AHRS_AngleDiff(chassis.target_heading, current_heading);

        if (fabsf(heading_error) < chassis.cfg.heading_tolerance) {
            DBG_INFO(TAG_CHASSIS, "Heading aligned (err=%.1f°), start moving", heading_error);
            chassis.state = CHASSIS_STATE_MOVING;
            ResetDistance();
            SetMecanumDrive(chassis.target_speed, 0.0f, 0.0f);
            break;
        }

        PID_SetSetpoint(&chassis.pid_heading, 0.0f);
        float omega_radps = PID_Compute(&chassis.pid_heading, -heading_error, dt);
        SetMecanumDrive(0.0f, 0.0f, omega_radps);
        break;
    }

    case CHASSIS_STATE_MOVING: {
        float current_heading = AHRS_GetHeading();
        float heading_error = AHRS_AngleDiff(chassis.target_heading, current_heading);

        UpdateDistance();

        if (chassis.traveled_distance >=
            chassis.target_distance - chassis.cfg.distance_tolerance) {
            DBG_INFO(TAG_CHASSIS, "Distance reached (%.2fm/%.2fm), stopping",
                     chassis.traveled_distance, chassis.target_distance);
            chassis.state = CHASSIS_STATE_DONE;
            StopAllMotors();
            break;
        }

        PID_SetSetpoint(&chassis.pid_heading, 0.0f);
        float omega_radps = PID_Compute(&chassis.pid_heading, -heading_error, dt);
        SetMecanumDrive(chassis.target_speed, 0.0f, omega_radps);
        break;
    }

    default:
        break;
    }
}

Chassis_State Chassis_GetState(void)
{
    return chassis.state;
}

float Chassis_GetCurrentHeading(void)
{
    return AHRS_GetHeading();
}

float Chassis_GetTraveledDistance(void)
{
    return chassis.traveled_distance;
}

float Chassis_GetRemainingDistance(void)
{
    if (chassis.state == CHASSIS_STATE_IDLE) return 0.0f;
    return chassis.target_distance - chassis.traveled_distance;
}

const char *Chassis_GetStateName(void)
{
    switch (chassis.state) {
        case CHASSIS_STATE_IDLE:    return "IDLE";
        case CHASSIS_STATE_TURNING: return "TURNING";
        case CHASSIS_STATE_MOVING:  return "MOVING";
        case CHASSIS_STATE_MANUAL:  return "MANUAL";
        case CHASSIS_STATE_DONE:    return "DONE";
        case CHASSIS_STATE_LOST:    return "LOST";
        default:                    return "UNKNOWN";
    }
}
