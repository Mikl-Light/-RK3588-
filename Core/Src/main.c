/* USER CODE BEGIN Header */

/* USER CODE END Header */

#include "main.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* USER CODE BEGIN Includes */

#include "debug.h"
#include "pid.h"
#include "motor.h"
#include "uart_io.h"
#include "mpu9250.h"
#include "ahrs.h"
#include "chassis.h"
#include "odometry.h"
#include "telemetry.h"
#include "ota.h"
#include <string.h>
#include <stdlib.h>
#include <stdio.h>

#define ZARU_STATIONARY_RPM  1.0f

static char cmd_buf[128];
static uint8_t cmd_idx = 0;
/* USER CODE END PV */

void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void ParseCommand(const char *cmd);
static void ReportStatus(void);
/* USER CODE END PFP */

/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

int main(void)
{

  /* USER CODE BEGIN 1 */

  __enable_irq();

  /* USER CODE END 1 */

  HAL_Init();

  SystemClock_Config();

  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_TIM8_Init();
  MX_USART2_UART_Init();
  MX_I2C1_Init();

  /* USER CODE BEGIN 2 */
  UART_IO_Init();
  Debug_Init(DEBUG_LEVEL_INFO);

  UART_IO_Printf("\r\n=== STM32F407 Motor Control System ===\r\n");
  UART_IO_Printf("Firmware: " FIRMWARE_VERSION " (" FIRMWARE_DATE ", ROS kinematics: Vx=fwd Vy=left)\r\n");
  UART_IO_Printf("System Clock: 168MHz\r\n");

  DBG_INFO(TAG_MAIN,  "All peripherals initialized.");
  DBG_INFO(TAG_GPIO,  "GPIO initialized (PA/PB/PC/PD/PH)");
  DBG_INFO(TAG_TIM,   "TIM1 initialized (Encoder M1)");
  DBG_INFO(TAG_TIM,   "TIM2 initialized (PWM all motors)");
  DBG_INFO(TAG_TIM,   "TIM3 initialized (Encoder M2)");
  DBG_INFO(TAG_TIM,   "TIM4 initialized (Encoder M3)");
  DBG_INFO(TAG_TIM,   "TIM8 initialized (Encoder M4)");
  DBG_INFO(TAG_USART, "USART2 initialized (PD5=TX, PD6=RX, 460800 8N1, TX DMA)");
  DBG_INFO(TAG_I2C,   "I2C1 initialized (PB8=SCL, PB9=SDA, 100kHz)");

  DBG_INFO(TAG_SYSTEM, "HCLK=%lu Hz, PCLK1=%lu Hz, PCLK2=%lu Hz",
           (unsigned long)HAL_RCC_GetHCLKFreq(),
           (unsigned long)HAL_RCC_GetPCLK1Freq(),
           (unsigned long)HAL_RCC_GetPCLK2Freq());

  DBG_INFO(TAG_MOTOR, "Initializing 4 motors...");
  Motor_InitAll();
  DBG_INFO(TAG_MOTOR, "Motors OK: 4 motors (TIM1/3/4/8 enc + TIM2 PWM)");
  UART_IO_Printf("Motors initialized: 4 motors (TIM1/3/4/8 encoder + TIM2 PWM)\r\n");

  UART_IO_Printf("Initializing MPU9250...\r\n");
  DBG_INFO(TAG_MPU, "Starting MPU9250 init (Gyro:250dps, Accel:2G, DLPF:42Hz, Mag:100Hz)...");
  int mpu_ret = MPU9250_Init(GYRO_FS_250, ACCEL_FS_2G, DLPF_42HZ, MAG_MODE_CONT_100HZ);
  if (mpu_ret == 0) {
    DBG_INFO(TAG_MPU, "MPU9250 init OK (Accel+Gyro+Mag)");
    UART_IO_Printf("MPU9250 OK! (Accel+Gyro+Mag)\r\n");

    DBG_INFO(TAG_MPU, "Calibrating gyroscope (500 samples, keep sensor still)...");
    UART_IO_Printf("Calibrating gyro (keep still)...\r\n");
    MPU9250_Calib calib;
    MPU9250_CalibrateGyro(500, &calib);
    UART_IO_Printf("Gyro offsets: X=%.3f Y=%.3f Z=%.3f\r\n",
                   calib.gyro_offset_x, calib.gyro_offset_y, calib.gyro_offset_z);
  } else if (mpu_ret == -1) {

    DBG_ERROR(TAG_MPU, "I2C communication error! Check wiring (PB8=SCL, PB9=SDA)");
    UART_IO_Printf("MPU9250: I2C communication error!\r\n");
  } else if (mpu_ret == -2) {
    DBG_ERROR(TAG_MPU, "Wrong WHO_AM_I (expected 0x71)! Check MPU9250 chip");
    UART_IO_Printf("MPU9250: Wrong device ID (expected 0x71)!\r\n");
  } else if (mpu_ret == -3) {
    DBG_ERROR(TAG_MPU, "AK8963 magnetometer I2C error!");
    UART_IO_Printf("MPU9250: AK8963 magnetometer not found!\r\n");
  } else {
    DBG_ERROR(TAG_MPU, "AK8963 WIA mismatch (expected 0x48)!");
    UART_IO_Printf("MPU9250: AK8963 ID mismatch (expected 0x48)!\r\n");
  }

  DBG_INFO(TAG_AHRS, "Initializing AHRS...");
  AHRS_Init();
  DBG_INFO(TAG_AHRS, "AHRS initialized (complementary filter, alpha=0.98)");
  UART_IO_Printf("AHRS initialized.\r\n");

  DBG_INFO(TAG_CHASSIS, "Initializing chassis controller...");
  Chassis_Init(NULL);
  DBG_INFO(TAG_CHASSIS, "Chassis OK (Mecanum: Lx=75mm, Ly=75mm, max_spd=1.0m/s, max_ang=3.0rad/s)");
  UART_IO_Printf("Chassis initialized. (Mecanum: wheel=65mm, base=150x150mm)\r\n");

  DBG_INFO(TAG_MAIN, "Initializing odometry...");
  Odom_Init(NULL);
  DBG_INFO(TAG_MAIN, "Odometry OK (encoder+IMU dead reckoning)");

  DBG_INFO(TAG_MAIN, "Initializing telemetry...");
  Telemetry_Init(NULL);
  DBG_INFO(TAG_MAIN, "Telemetry OK (50Hz, disabled by default)");

  DBG_INFO(TAG_MAIN, "=== System ready ===");
  UART_IO_Printf("System ready.\r\n");
  UART_IO_Printf("=== Mecanum Velocity Control (continuous, use STOP to end) ===\r\n");
  UART_IO_Printf("  V,<Vx>,<Vy>,<Wz>  — Mecanum velocity vector (ROS convention)\r\n");
  UART_IO_Printf("  Vx=forward, Vy=left (m/s), Wz=CCW (rad/s)\r\n");
  UART_IO_Printf("  V,0.3,0.0,0.0   → forward 0.3m/s\r\n");
  UART_IO_Printf("  V,0.0,0.3,0.0   → strafe left 0.3m/s\r\n");
  UART_IO_Printf("  V,0.0,0.0,1.0   → rotate CCW 1.0rad/s\r\n");
  UART_IO_Printf("=== Individual Wheel Control ===\r\n");
  UART_IO_Printf("  W1,<RPM> ~ W4,<RPM>   WALL,<RPM>\r\n");
  UART_IO_Printf("  W1,DUTY,<-1..1>       W1,STOP\r\n");
  UART_IO_Printf("=== Navigation (auto-stop at distance) ===\r\n");
  UART_IO_Printf("  N,<m/s>,<m>   E,<m/s>,<m>   S,<m/s>,<m>   W,<m/s>,<m>\r\n");
  UART_IO_Printf("  DIR,<deg>,<m/s>,<m>\r\n");
  UART_IO_Printf("=== Motor Control (legacy) ===\r\n");
  UART_IO_Printf("  M1,<RPM> ~ M4,<RPM>   MALL,<RPM>\r\n");
  UART_IO_Printf("  M1,DUTY,<-1..1> (open loop)\r\n");
  UART_IO_Printf("  M1,STOP\r\n");
  UART_IO_Printf("=== Telemetry & Debug ===\r\n");
  UART_IO_Printf("  TELEM,ON     → enable 50Hz telemetry stream\r\n");
  UART_IO_Printf("  TELEM,OFF    → disable telemetry\r\n");
  UART_IO_Printf("  TELEM,<ms>   → set interval (0=fastest, 20=50Hz, 100=10Hz)\r\n");
  UART_IO_Printf("  TELEM,BIN    → binary frame (0xAA55+CRC8, 112B, raw IMU + ODOM diag)\r\n");
  UART_IO_Printf("  TELEM,ASCII  → text frame $T (default, for debugging)\r\n");
  UART_IO_Printf("  TELEM,NOW    → send one frame immediately\r\n");
  UART_IO_Printf("  ODORST       → reset odometry (x=0, y=0)\r\n");
  UART_IO_Printf("  ODOSET,<x>,<y>,<hdg> → set odometry pose\r\n");
  UART_IO_Printf("  MAGCAL,<ms> → magnetometer calibration (rotate 360°)\r\n");
  UART_IO_Printf("  ENCVAL       → read raw encoder counter values\r\n");
  UART_IO_Printf("  PIDTUNE,?    → query current PID parameters\r\n");
  UART_IO_Printf("  PWMSCAN,...  → PWM dead-zone scan\r\n");
  UART_IO_Printf("=== System ===\r\n");
  UART_IO_Printf("  STOP   STATUS   DEBUG   DEBUG,<0-5>\r\n\r\n");
  /* USER CODE END 2 */

  /* USER CODE BEGIN WHILE */

  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

    while (UART_IO_Available() > 0) {
        uint8_t ch;
        if (UART_IO_GetChar(&ch)) {
            if (ch == '\r' || ch == '\n') {

                if (cmd_idx > 0) {
                    cmd_buf[cmd_idx] = '\0';
                    ParseCommand(cmd_buf);
                    cmd_idx = 0;
                }
            } else if (cmd_idx < (int)sizeof(cmd_buf) - 1) {

                cmd_buf[cmd_idx++] = (char)ch;
            }
        }
    }

    {
        static uint32_t last_loop_tick = 0;
        uint32_t now_tick = HAL_GetTick();
        float actual_dt = 0.01f;
        if (last_loop_tick > 0) {
            uint32_t elapsed_ms = now_tick - last_loop_tick;
            if (elapsed_ms > 0 && elapsed_ms < 500) {
                actual_dt = (float)elapsed_ms * 0.001f;
            }
        }
        last_loop_tick = now_tick;

        {
            int stationary = 1;
            for (int i = 0; i < 4; i++) {
                float rpm = Motor_GetSpeed((uint8_t)i);
                if (rpm > ZARU_STATIONARY_RPM || rpm < -ZARU_STATIONARY_RPM) {
                    stationary = 0;
                    break;
                }
            }
            AHRS_SetStationary(stationary != 0);
        }
        AHRS_Update(actual_dt);

        Odom_Update(actual_dt);

        Chassis_Update(actual_dt);

        Chassis_HeartbeatTask();

        Motor_UpdateAll(actual_dt);
    }

    Telemetry_Update();

    {
        static uint32_t report_tick = 0;
        report_tick++;
        if (report_tick >= 50) {
            report_tick = 0;
            ReportStatus();
        }
    }

    {
        static uint32_t heartbeat_tick = 0;
        static uint32_t last_heartbeat_ms = 0;
        heartbeat_tick++;
        if (heartbeat_tick >= 100) {
            heartbeat_tick = 0;
            uint32_t now = HAL_GetTick();
            uint32_t elapsed = now - last_heartbeat_ms;
            last_heartbeat_ms = now;
            DBG_DEBUG(TAG_MAIN, "Heartbeat alive | t=%lu ms | dt=%lu ms | heading=%.1f° | state=%s",
                      (unsigned long)now, (unsigned long)elapsed,
                      Chassis_GetCurrentHeading(), Chassis_GetStateName());
        }
    }

    {
        static uint32_t led_tick = 0;
        led_tick++;
        if (led_tick >= 50) {
            led_tick = 0;
            HAL_GPIO_TogglePin(GPIOC, GPIO_PIN_13);
        }
    }

    HAL_Delay(10);
  }
  /* USER CODE END 3 */
}

void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

static void ParseCommand(const char *cmd)
{

    while (*cmd == ' ') cmd++;
    if (*cmd == '\0') return;

    if (strncmp(cmd, "$ACK,", 5) == 0) {
        unsigned seq = 0;
        if (sscanf(cmd, "$ACK,%u", &seq) == 1) {
            Chassis_OnHeartbeatAck((uint16_t)seq);
        }
        return;
    }

    if (OTA_HandleCommand(cmd)) {
        return;
    }

    if (Debug_ParseCommand(cmd)) {
        return;
    }

    if (strncmp(cmd, "AHRSMAG", 7) == 0) {
        const char *arg = cmd + 7;
        while (*arg == ',' || *arg == ' ') arg++;
        if (strncmp(arg, "ON", 2) == 0 || strncmp(arg, "on", 2) == 0) {
            AHRS_SetMagFusion(true);
            UART_IO_Printf("OK AHRS MAG ON\r\n");
        } else if (strncmp(arg, "OFF", 3) == 0 || strncmp(arg, "off", 3) == 0) {
            AHRS_SetMagFusion(false);
            UART_IO_Printf("OK AHRS MAG OFF\r\n");
        } else {
            UART_IO_Printf("AHRS MAG: %s\r\n",
                           AHRS_IsMagFusionEnabled() ? "ON" : "OFF (default)");
        }
        return;
    }

    if (strncmp(cmd, "HB", 2) == 0) {
        const char *arg = cmd + 2;
        while (*arg == ',' || *arg == ' ') arg++;
        if (strncmp(arg, "ON", 2) == 0 || strncmp(arg, "on", 2) == 0) {
            Chassis_SetFailsafeEnabled(true);
            UART_IO_Printf("OK HB FAILSAFE ON\r\n");
        } else if (strncmp(arg, "OFF", 3) == 0 || strncmp(arg, "off", 3) == 0) {
            Chassis_SetFailsafeEnabled(false);
            UART_IO_Printf("OK HB FAILSAFE OFF\r\n");
        } else {
            UART_IO_Printf("HB failsafe: %s, link: %s\r\n",
                           Chassis_IsFailsafeEnabled() ? "ON" : "OFF",
                           Chassis_IsLinkLost() ? "LOST" : "OK");
        }
        return;
    }

    if (strncmp(cmd, "VERSION", 7) == 0) {
        UART_IO_Printf("Firmware: " FIRMWARE_VERSION " (" FIRMWARE_DATE ")\r\n");
        return;
    }

    if (strncmp(cmd, "V,", 2) == 0) {

        if (Chassis_IsLinkLost()) {
            UART_IO_Printf("ERR LINK LOST (no heartbeat ACK)\r\n");
            return;
        }
        float vx, vy, omega;
        if (sscanf(cmd, "%*[^,],%f,%f,%f", &vx, &vy, &omega) == 3) {
            Chassis_MoveMecanum(vx, vy, omega);
            UART_IO_Printf("OK Vx=%.3f Vy=%.3f Wz=%.3f\r\n", (double)vx, (double)vy, (double)omega);
        } else {
            UART_IO_Printf("ERR V,<Vx>,<Vy>,<Wz>  e.g. V,0.2,0.0,0.5\r\n");
        }
        return;
    }

    if (strncmp(cmd, "TELEM", 5) == 0) {
        if (cmd[5] == ',' || cmd[5] == '\0' || cmd[5] == ' ') {
            const char *arg = cmd + 5;
            while (*arg == ',' || *arg == ' ') arg++;
            if (strncmp(arg, "ON", 2) == 0 || strncmp(arg, "on", 2) == 0) {
                Telemetry_SetEnabled(true);
                UART_IO_Printf("OK TELEM ON (50Hz)\r\n");
            } else if (strncmp(arg, "OFF", 3) == 0 || strncmp(arg, "off", 3) == 0) {
                Telemetry_SetEnabled(false);
                UART_IO_Printf("OK TELEM OFF\r\n");
            } else if (strncmp(arg, "NOW", 3) == 0 || strncmp(arg, "now", 3) == 0) {
                Telemetry_SendNow();
                UART_IO_Printf("OK TELEM sent one frame\r\n");
            } else if (strncmp(arg, "BIN", 3) == 0 || strncmp(arg, "bin", 3) == 0) {
                Telemetry_SetMode(TELEMETRY_MODE_BINARY);
                Telemetry_SetEnabled(true);
                UART_IO_Printf("OK TELEM BIN (0xAA55+CRC8, 112B, raw + ODOM diag)\r\n");
            } else if (strncmp(arg, "ASCII", 5) == 0 || strncmp(arg, "ascii", 5) == 0) {
                Telemetry_SetMode(TELEMETRY_MODE_ASCII);
                Telemetry_SetEnabled(true);
                UART_IO_Printf("OK TELEM ASCII ($T text)\r\n");
            } else {
                int interval;
                if (sscanf(arg, "%d", &interval) == 1) {
                    Telemetry_SetInterval((uint16_t)interval);
                    Telemetry_SetEnabled(true);
                    UART_IO_Printf("OK TELEM interval=%dms\r\n", interval);
                } else {
                    UART_IO_Printf("ERR TELEM,ON|OFF|<ms>|NOW\r\n");
                }
            }
        } else {
            UART_IO_Printf("ERR TELEM,ON|OFF|<ms>|NOW\r\n");
        }
        return;
    }

    if (strncmp(cmd, "ODORST", 6) == 0) {
        Odom_Reset();
        UART_IO_Printf("OK Odometry reset (x=0, y=0)\r\n");
        return;
    }
    if (strncmp(cmd, "ODOSET,", 7) == 0) {
        float x, y, hdg;
        if (sscanf(cmd, "%*[^,],%f,%f,%f", &x, &y, &hdg) == 3) {
            Odom_SetPose(x, y, hdg);
            UART_IO_Printf("OK Odometry set: x=%.3f y=%.3f hdg=%.1f\r\n", (double)x, (double)y, (double)hdg);
        } else {
            UART_IO_Printf("ERR ODOSET,<x_m>,<y_m>,<heading_deg>\r\n");
        }
        return;
    }

    if (strncmp(cmd, "MAGCAL", 6) == 0) {
        uint32_t duration_ms = 10000;
        if (cmd[6] == ',') {
            int dur = 0;
            if (sscanf(cmd + 7, "%d", &dur) == 1 && dur >= 3000 && dur <= 60000) {
                duration_ms = (uint32_t)dur;
            }
        }

        UART_IO_Printf("=== Magnetometer 2D Calibration ===\r\n");
        UART_IO_Printf("Duration: %lu ms\r\n", (unsigned long)duration_ms);
        UART_IO_Printf("Place robot on LEVEL surface.\r\n");
        UART_IO_Printf("SLOWLY rotate robot >= 360° in horizontal plane.\r\n");
        UART_IO_Printf("Calibrating... (LED will blink)\r\n");
        UART_IO_FlushTx();

        MPU9250_Calib calib;
        MPU9250_CalibrateMag(duration_ms, &calib);

        UART_IO_Printf("\r\n=== Calibration Results ===\r\n");
        UART_IO_Printf("Samples: many (min-max method)\r\n");
        UART_IO_Printf("Hard Iron:  X=%.1f  Y=%.1f uT\r\n",
                       (double)calib.mag_offset_x, (double)calib.mag_offset_y);
        UART_IO_Printf("Soft Iron:  X=%.3f  Y=%.3f\r\n",
                       (double)calib.mag_scale_x, (double)calib.mag_scale_y);
        UART_IO_Printf("OK MAG calibration applied!\r\n");
        return;
    }

    if (strncmp(cmd, "GYROCAL", 7) == 0) {
        uint16_t samples = 1000;
        if (cmd[7] == ',') {
            int n = 0;
            if (sscanf(cmd + 8, "%d", &n) == 1 && n > 0 && n <= 5000) {
                samples = (uint16_t)n;
            }
        }
        UART_IO_Printf("=== Gyro Z offset calibration ===\r\n");
        UART_IO_Printf("Keep robot COMPLETELY STILL.\r\n");
        UART_IO_Printf("Samples: %u (~%u ms)\r\n", (unsigned int)samples, (unsigned int)samples);
        UART_IO_FlushTx();

        AHRS_RecalibrateGyro(samples);

        UART_IO_Printf("OK GYROCAL done\r\n");
        return;
    }

    if (cmd[0] == 'W' || cmd[0] == 'w') {
        int wheel_id = -1;
        const char *sub = NULL;

        if      (strncmp(cmd, "W1,", 3) == 0 || strncmp(cmd, "w1,", 3) == 0) { wheel_id = 1; sub = cmd + 3; }
        else if (strncmp(cmd, "W2,", 3) == 0 || strncmp(cmd, "w2,", 3) == 0) { wheel_id = 2; sub = cmd + 3; }
        else if (strncmp(cmd, "W3,", 3) == 0 || strncmp(cmd, "w3,", 3) == 0) { wheel_id = 3; sub = cmd + 3; }
        else if (strncmp(cmd, "W4,", 3) == 0 || strncmp(cmd, "w4,", 3) == 0) { wheel_id = 4; sub = cmd + 3; }
        else if (strncmp(cmd, "WALL,", 5) == 0 || strncmp(cmd, "wall,", 5) == 0) { wheel_id = -1; sub = cmd + 5; }

        if (sub != NULL) {

            if (strncmp(sub, "STOP", 4) == 0) {
                if (wheel_id > 0) {
                    Chassis_StopWheel((uint8_t)wheel_id);
                    UART_IO_Printf("OK W%d STOP\r\n", wheel_id);
                } else {
                    Motor_StopAll();
                    UART_IO_Printf("OK WALL STOP\r\n");
                }
            } else if (strncmp(sub, "DUTY,", 5) == 0) {
                float duty;
                if (sscanf(sub, "%*[^,],%f", &duty) == 1) {
                    if (wheel_id > 0) {
                        Chassis_SetWheelDuty((uint8_t)wheel_id, duty);
                        UART_IO_Printf("OK W%d DUTY=%.2f\r\n", wheel_id, (double)duty);
                    } else {
                        for (uint8_t i = 1; i <= 4; i++)
                            Chassis_SetWheelDuty(i, duty);
                        UART_IO_Printf("OK WALL DUTY=%.2f\r\n", (double)duty);
                    }
                } else {
                    UART_IO_Printf("ERR Wx,DUTY,<-1..1>\r\n");
                }
            } else {
                float rpm;
                if (sscanf(sub, "%f", &rpm) == 1) {
                    if (wheel_id > 0) {
                        Chassis_SetWheelSpeed((uint8_t)wheel_id, rpm);
                        UART_IO_Printf("OK W%d RPM=%.0f\r\n", wheel_id, (double)rpm);
                    } else {
                        for (uint8_t i = 1; i <= 4; i++)
                            Chassis_SetWheelSpeed(i, rpm);
                        UART_IO_Printf("OK WALL RPM=%.0f\r\n", (double)rpm);
                    }
                } else {
                    UART_IO_Printf("ERR Wx,<RPM>\r\n");
                }
            }
            return;
        }

    }

    if (strncmp(cmd, "STOP", 4) == 0 && (cmd[4] == '\0' || cmd[4] == '\r' || cmd[4] == ' ')) {
        Chassis_Stop();
        UART_IO_Printf("OK STOP\r\n");
        return;
    }

    if (strncmp(cmd, "STATUS", 6) == 0) {
        ReportStatus();
        return;
    }

    if (strncmp(cmd, "ENCVAL", 6) == 0) {
        UART_IO_Printf("=== Encoder Raw Counter Values ===\r\n");
        for (int i = 0; i < 4; i++) {
            uint16_t cnt = (uint16_t)__HAL_TIM_GET_COUNTER(g_motor[i].htim_encoder);
            uint32_t pulse = __HAL_TIM_GET_COMPARE(g_motor[i].htim_pwm, g_motor[i].pwm_channel);
            UART_IO_Printf("M%d (TIM%d): CNT=%5u, delta=%6ld, speed=%.0f RPM, duty=%.3f, pulse=%lu/%lu, mode=%s\r\n",
                           i + 1,
                           (g_motor[i].htim_encoder == &htim1) ? 1 :
                           (g_motor[i].htim_encoder == &htim3) ? 3 :
                           (g_motor[i].htim_encoder == &htim4) ? 4 : 8,
                           cnt,
                           (long)g_motor[i].count_delta,
                           (double)g_motor[i].speed_rpm,
                           (double)g_motor[i].duty,
                           (unsigned long)pulse, (unsigned long)g_motor[i].pwm_period,
                           g_motor[i].mode == MOTOR_MODE_SPEED ? "SPEED" : "OPEN");
        }
        return;
    }

    if (strncmp(cmd, "PWMSCAN,", 8) == 0) {
        char motor_str[8] = {0};
        float start_duty, end_duty, step;
        int hold_ms;
        int n = sscanf(cmd, "%*[^,],%7[^,],%f,%f,%f,%d",
                       motor_str, &start_duty, &end_duty, &step, &hold_ms);
        if (n < 5) {
            UART_IO_Printf("ERR PWMSCAN,<motor|ALL>,<start>,<end>,<step>,<hold_ms>\r\n");
            UART_IO_Printf("ERR  e.g. PWMSCAN,1,0.05,0.4,0.05,500\r\n");
            return;
        }
        if (hold_ms < 100)  hold_ms = 100;
        if (hold_ms > 5000) hold_ms = 5000;
        if (start_duty < 0.0f) start_duty = 0.0f;
        if (end_duty   > 1.0f) end_duty   = 1.0f;
        if (step <= 0.0f) step = 0.05f;
        if (start_duty >= end_duty) {
            UART_IO_Printf("ERR start must be < end\r\n");
            return;
        }

        int motor_id = -1;
        if (strcmp(motor_str, "ALL") == 0 || strcmp(motor_str, "all") == 0) {
            motor_id = -1;
        } else {
            motor_id = atoi(motor_str) - 1;
            if (motor_id < 0 || motor_id >= MOTOR_COUNT) {
                UART_IO_Printf("ERR motor must be 1-4 or ALL\r\n");
                return;
            }
        }

        UART_IO_Printf("=== PWM Scan %s: %.2f → %.2f step=%.2f hold=%dms ===\r\n",
                       (motor_id < 0) ? "ALL" :
                       (motor_id == 0 ? "M1" : motor_id == 1 ? "M2" :
                        motor_id == 2 ? "M3" : "M4"),
                       start_duty, end_duty, step, hold_ms);

        Motor_StopAll();

        int total_steps = (int)((end_duty - start_duty) / step + 0.5f) + 1;
        float duty = start_duty;

        for (int s = 0; s < total_steps && duty <= end_duty + 0.0001f; s++, duty += step) {
            if (duty > end_duty) duty = end_duty;

            if (motor_id < 0) {
                for (int i = 0; i < MOTOR_COUNT; i++) {
                    Motor_SetDuty((uint8_t)i, duty);
                }
            } else {
                Motor_SetDuty((uint8_t)motor_id, duty);
            }

            for (int w = 0; w < hold_ms / 10; w++) {
                HAL_Delay(10);

                if (w % 10 == 9) {
                    while (UART_IO_Available() > 0) {
                        uint8_t ch;
                        if (UART_IO_GetChar(&ch) && (ch == '\r' || ch == '\n')) {

                            Motor_StopAll();
                            UART_IO_Printf("\r\nABORTED by user\r\n");
                            return;
                        }
                    }
                }
                Motor_UpdateAll(0.01f);
            }

            if (motor_id < 0) {
                UART_IO_Printf("DUTY=%.2f | ", duty);
                for (int i = 0; i < MOTOR_COUNT; i++) {
                    UART_IO_Printf("M%d:%.0fRPM%s", i + 1, (double)g_motor[i].speed_rpm,
                                   (i < MOTOR_COUNT - 1) ? " " : "");
                }
                UART_IO_Printf("\r\n");
            } else {
                UART_IO_Printf("DUTY=%.2f | M%d: delta=%ld cnt, speed=%.0f RPM, pulse=%lu\r\n",
                               duty, motor_id + 1,
                               (long)g_motor[motor_id].count_delta,
                               (double)g_motor[motor_id].speed_rpm,
                               (unsigned long)__HAL_TIM_GET_COMPARE(
                                   g_motor[motor_id].htim_pwm,
                                   g_motor[motor_id].pwm_channel));
            }
        }

        Motor_StopAll();
        UART_IO_Printf("=== Scan complete ===\r\n");
        return;
    }

    if (strncmp(cmd, "PWM,", 4) == 0) {
        char motor_str[8] = {0};
        int pulse;
        int n = sscanf(cmd, "%*[^,],%7[^,],%d", motor_str, &pulse);
        if (n != 2) {
            UART_IO_Printf("ERR PWM,<motor|ALL>,<pulse>  e.g. PWM,1,20\r\n");
            return;
        }
        int dir = (pulse >= 0) ? 1 : -1;
        int abs_pulse = (pulse >= 0) ? pulse : -pulse;
        if (abs_pulse > 99) abs_pulse = 99;

        int motor_id = -1;
        if (strcmp(motor_str, "ALL") == 0 || strcmp(motor_str, "all") == 0) {
            motor_id = -1;
        } else {
            motor_id = atoi(motor_str) - 1;
            if (motor_id < 0 || motor_id >= MOTOR_COUNT) {
                UART_IO_Printf("ERR motor must be 1-4 or ALL\r\n");
                return;
            }
        }

        const char *dir_str = (dir >= 0) ? "FWD" : "REV";

        if (motor_id < 0) {
            Motor_StopAll();
            for (int i = 0; i < MOTOR_COUNT; i++) {
                if (dir >= 0) {
                    HAL_GPIO_WritePin(g_motor[i].in1_port, g_motor[i].in1_pin, GPIO_PIN_SET);
                    HAL_GPIO_WritePin(g_motor[i].in2_port, g_motor[i].in2_pin, GPIO_PIN_RESET);
                } else {
                    HAL_GPIO_WritePin(g_motor[i].in1_port, g_motor[i].in1_pin, GPIO_PIN_RESET);
                    HAL_GPIO_WritePin(g_motor[i].in2_port, g_motor[i].in2_pin, GPIO_PIN_SET);
                }
                __HAL_TIM_SET_COMPARE(g_motor[i].htim_pwm, g_motor[i].pwm_channel, (uint32_t)abs_pulse);
            }
            UART_IO_Printf("OK PWM ALL=%s pulse=%d/99 (%.0f%%)\r\n",
                           dir_str, abs_pulse, abs_pulse * 100.0f / 99.0f);
        } else {
            Motor_Stop((uint8_t)motor_id);
            if (dir >= 0) {
                HAL_GPIO_WritePin(g_motor[motor_id].in1_port, g_motor[motor_id].in1_pin, GPIO_PIN_SET);
                HAL_GPIO_WritePin(g_motor[motor_id].in2_port, g_motor[motor_id].in2_pin, GPIO_PIN_RESET);
            } else {
                HAL_GPIO_WritePin(g_motor[motor_id].in1_port, g_motor[motor_id].in1_pin, GPIO_PIN_RESET);
                HAL_GPIO_WritePin(g_motor[motor_id].in2_port, g_motor[motor_id].in2_pin, GPIO_PIN_SET);
            }
            __HAL_TIM_SET_COMPARE(g_motor[motor_id].htim_pwm, g_motor[motor_id].pwm_channel, (uint32_t)abs_pulse);
            UART_IO_Printf("OK PWM M%d=%s pulse=%d/99 (%.0f%%)\r\n",
                           motor_id + 1, dir_str, abs_pulse, abs_pulse * 100.0f / 99.0f);
        }
        return;
    }

    if (strncmp(cmd, "PIDTUNE", 7) == 0) {
        if (cmd[7] == ',' || (cmd[7] == '?' && cmd[8] == '\0')) {
            if (cmd[7] == '?' && cmd[8] == '\0') {

                UART_IO_Printf("=== Current PID Parameters ===\r\n");
                for (int i = 0; i < 4; i++) {
                    UART_IO_Printf("M%d: Kp=%.5f Ki=%.4f Kd=%.6f\r\n", i+1,
                                   (double)g_motor[i].pid_speed.Kp,
                                   (double)g_motor[i].pid_speed.Ki,
                                   (double)g_motor[i].pid_speed.Kd);
                }
                return;
            }
            char motor_str[8] = {0};
            float Kp, Ki, Kd;
            int n = sscanf(cmd, "%*[^,],%7[^,],%f,%f,%f", motor_str, &Kp, &Ki, &Kd);
            if (n != 4) {
                UART_IO_Printf("ERR PIDTUNE,<motor|ALL>,<Kp>,<Ki>,<Kd>\r\n");
                UART_IO_Printf("ERR  e.g. PIDTUNE,1,0.002,0.02,0.00001\r\n");
                return;
            }
            int motor_id = -1;
            if (strcmp(motor_str, "ALL") == 0 || strcmp(motor_str, "all") == 0) {
                motor_id = -1;
            } else {
                motor_id = atoi(motor_str) - 1;
                if (motor_id < 0 || motor_id >= MOTOR_COUNT) {
                    UART_IO_Printf("ERR motor must be 1-4 or ALL\r\n");
                    return;
                }
            }
            if (motor_id < 0) {
                for (int i = 0; i < MOTOR_COUNT; i++) {
                    PID_SetTunings(&g_motor[i].pid_speed, Kp, Ki, Kd);
                }
                UART_IO_Printf("OK PIDTUNE ALL Kp=%.5f Ki=%.4f Kd=%.6f\r\n", Kp, Ki, Kd);
            } else {
                PID_SetTunings(&g_motor[motor_id].pid_speed, Kp, Ki, Kd);
                UART_IO_Printf("OK PIDTUNE M%d Kp=%.5f Ki=%.4f Kd=%.6f\r\n", motor_id+1, Kp, Ki, Kd);
            }
            return;
        }
    }

    if (strncmp(cmd, "FWD,", 4) == 0) {
        float speed;
        if (sscanf(cmd, "%*[^,],%f", &speed) == 1 && speed > 0) {
            Chassis_MoveManual(speed, 0.0f);
            UART_IO_Printf("OK FWD %.2f m/s\r\n", speed);
        } else {
            UART_IO_Printf("ERR FWD,<speed_mps>  e.g. FWD,0.5\r\n");
        }
        return;
    }

    if (strncmp(cmd, "BACK,", 5) == 0) {
        float speed;
        if (sscanf(cmd, "%*[^,],%f", &speed) == 1 && speed > 0) {
            Chassis_MoveManual(-speed, 0.0f);
            UART_IO_Printf("OK BACK %.2f m/s\r\n", speed);
        } else {
            UART_IO_Printf("ERR BACK,<speed_mps>  e.g. BACK,0.3\r\n");
        }
        return;
    }

    if (strncmp(cmd, "LEFT,", 5) == 0) {
        float angular;
        if (sscanf(cmd, "%*[^,],%f", &angular) == 1 && angular > 0) {
            Chassis_MoveManual(0.0f, angular);
            UART_IO_Printf("OK LEFT %.1f deg/s\r\n", angular);
        } else {
            UART_IO_Printf("ERR LEFT,<deg_per_sec>  e.g. LEFT,90\r\n");
        }
        return;
    }

    if (strncmp(cmd, "RIGHT,", 6) == 0) {
        float angular;
        if (sscanf(cmd, "%*[^,],%f", &angular) == 1 && angular > 0) {
            Chassis_MoveManual(0.0f, -angular);
            UART_IO_Printf("OK RIGHT %.1f deg/s\r\n", angular);
        } else {
            UART_IO_Printf("ERR RIGHT,<deg_per_sec>  e.g. RIGHT,90\r\n");
        }
        return;
    }

    if (strncmp(cmd, "DUTY_FWD,", 9) == 0) {
        float duty;
        if (sscanf(cmd, "%*[^,],%f", &duty) == 1 && duty > 0 && duty <= 1.0f) {
            Chassis_Stop();
            Motor_StopAll();
            Motor_SetDuty(MOTOR_LEFT_FRONT,  duty);
            Motor_SetDuty(MOTOR_LEFT_REAR,   duty);
            Motor_SetDuty(MOTOR_RIGHT_FRONT, duty);
            Motor_SetDuty(MOTOR_RIGHT_REAR,  duty);
            UART_IO_Printf("OK DUTY_FWD %.2f (OPEN_LOOP, no PID, no encoder)\r\n", duty);
        } else {
            UART_IO_Printf("ERR DUTY_FWD,<0..1>  e.g. DUTY_FWD,0.3\r\n");
        }
        return;
    }

    if (strncmp(cmd, "DUTY_BACK,", 10) == 0) {
        float duty;
        if (sscanf(cmd, "%*[^,],%f", &duty) == 1 && duty > 0 && duty <= 1.0f) {
            Chassis_Stop();
            Motor_StopAll();
            Motor_SetDuty(MOTOR_LEFT_FRONT,  -duty);
            Motor_SetDuty(MOTOR_LEFT_REAR,   -duty);
            Motor_SetDuty(MOTOR_RIGHT_FRONT, -duty);
            Motor_SetDuty(MOTOR_RIGHT_REAR,  -duty);
            UART_IO_Printf("OK DUTY_BACK %.2f (OPEN_LOOP, no PID)\r\n", duty);
        } else {
            UART_IO_Printf("ERR DUTY_BACK,<0..1>  e.g. DUTY_BACK,0.3\r\n");
        }
        return;
    }

    if (strncmp(cmd, "DUTY_LEFT,", 10) == 0) {
        float duty;
        if (sscanf(cmd, "%*[^,],%f", &duty) == 1 && duty > 0 && duty <= 1.0f) {
            Chassis_Stop();
            Motor_StopAll();
            Motor_SetDuty(MOTOR_LEFT_FRONT,  -duty);
            Motor_SetDuty(MOTOR_LEFT_REAR,   -duty);
            Motor_SetDuty(MOTOR_RIGHT_FRONT,  duty);
            Motor_SetDuty(MOTOR_RIGHT_REAR,   duty);
            UART_IO_Printf("OK DUTY_LEFT %.2f (OPEN_LOOP, no PID)\r\n", duty);
        } else {
            UART_IO_Printf("ERR DUTY_LEFT,<0..1>  e.g. DUTY_LEFT,0.3\r\n");
        }
        return;
    }

    if (strncmp(cmd, "DUTY_RIGHT,", 11) == 0) {
        float duty;
        if (sscanf(cmd, "%*[^,],%f", &duty) == 1 && duty > 0 && duty <= 1.0f) {
            Chassis_Stop();
            Motor_StopAll();
            Motor_SetDuty(MOTOR_LEFT_FRONT,   duty);
            Motor_SetDuty(MOTOR_LEFT_REAR,    duty);
            Motor_SetDuty(MOTOR_RIGHT_FRONT, -duty);
            Motor_SetDuty(MOTOR_RIGHT_REAR,  -duty);
            UART_IO_Printf("OK DUTY_RIGHT %.2f (OPEN_LOOP, no PID)\r\n", duty);
        } else {
            UART_IO_Printf("ERR DUTY_RIGHT,<0..1>  e.g. DUTY_RIGHT,0.3\r\n");
        }
        return;
    }

    if (cmd[0] == 'M') {
        int motor_id = -1;

        if (strncmp(cmd, "M1,", 3) == 0)      { motor_id = MOTOR_ID_1; cmd += 3; }
        else if (strncmp(cmd, "M2,", 3) == 0) { motor_id = MOTOR_ID_2; cmd += 3; }
        else if (strncmp(cmd, "M3,", 3) == 0) { motor_id = MOTOR_ID_3; cmd += 3; }
        else if (strncmp(cmd, "M4,", 3) == 0) { motor_id = MOTOR_ID_4; cmd += 3; }
        else if (strncmp(cmd, "MALL,", 5) == 0) { motor_id = -1; cmd += 5; }
        else {
            UART_IO_Printf("ERR Unknown motor command: %s\r\n", cmd);
            return;
        }

        if (strncmp(cmd, "STOP", 4) == 0) {

            if (motor_id >= 0) {
                Motor_Stop((uint8_t)motor_id);
                UART_IO_Printf("OK M%d STOP\r\n", motor_id + 1);
            } else {
                Motor_StopAll();
                UART_IO_Printf("OK MALL STOP\r\n");
            }
        } else if (strncmp(cmd, "DUTY,", 5) == 0) {

            float duty;
            if (sscanf(cmd, "%*[^,],%f", &duty) == 1) {
                if (motor_id >= 0) {
                    Motor_SetDuty((uint8_t)motor_id, duty);
                    UART_IO_Printf("OK M%d DUTY=%.2f\r\n", motor_id + 1, duty);
                } else {
                    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
                        Motor_SetDuty(i, duty);
                    }
                    UART_IO_Printf("OK MALL DUTY=%.2f\r\n", duty);
                }
            } else {
                UART_IO_Printf("ERR Mx,DUTY,<-1..1>\r\n");
            }
        } else {

            float rpm;
            if (sscanf(cmd, "%f", &rpm) == 1) {
                if (motor_id >= 0) {
                    Motor_SetSpeed((uint8_t)motor_id, rpm);
                    UART_IO_Printf("OK M%d RPM=%.0f\r\n", motor_id + 1, rpm);
                } else {
                    for (uint8_t i = 0; i < MOTOR_COUNT; i++) {
                        Motor_SetSpeed(i, rpm);
                    }
                    UART_IO_Printf("OK MALL RPM=%.0f\r\n", rpm);
                }
            } else {
                UART_IO_Printf("ERR Mx,<RPM>\r\n");
            }
        }
        return;
    }

    float heading, speed, distance;
    char dir = cmd[0];

    if ((dir == 'N' || dir == 'E' || dir == 'S' || dir == 'W') && cmd[1] == ',') {

        if (sscanf(cmd, "%*c,%f,%f", &speed, &distance) != 2) {
            UART_IO_Printf("ERR Format: X,<speed_mps>,<distance_m>\r\n");
            return;
        }
        switch (dir) {
            case 'N': heading = 0.0f;   break;
            case 'E': heading = 90.0f;  break;
            case 'S': heading = 180.0f; break;
            case 'W': heading = 270.0f; break;
            default:  return;
        }
    } else if (strncmp(cmd, "DIR,", 4) == 0) {

        if (sscanf(cmd, "%*[^,],%f,%f,%f", &heading, &speed, &distance) != 3) {
            UART_IO_Printf("ERR Format: DIR,<deg>,<speed>,<distance>\r\n");
            return;
        }
    } else {
        UART_IO_Printf("ERR Unknown: %s\r\n", cmd);
        return;
    }

    if (speed <= 0.0f)   speed = 0.5f;
    if (distance <= 0.0f) distance = 0.5f;

    bool ok = Chassis_GoDirection(heading, speed, distance);
    if (ok) {
        const char *name;
        if (heading < 0.5f || heading > 359.5f)
            name = "North";
        else if (heading > 89.5f && heading < 90.5f)
            name = "East";
        else if (heading > 179.5f && heading < 180.5f)
            name = "South";
        else if (heading > 269.5f && heading < 270.5f)
            name = "West";
        else
            name = "Custom";

        UART_IO_Printf("OK Go: heading=%.0f°(%s) speed=%.2fm/s distance=%.2fm\r\n",
                       heading, name, speed, distance);
    } else {
        UART_IO_Printf("ERR Busy: chassis is executing a task\r\n");
    }
}

static void ReportStatus(void)
{
    const Odom_Pose *pose = Odom_GetPose();
    float heading   = pose->heading;
    float traveled  = Chassis_GetTraveledDistance();
    float remaining = Chassis_GetRemainingDistance();

    float spd1 = Motor_GetSpeed(MOTOR_ID_1);
    float spd2 = Motor_GetSpeed(MOTOR_ID_2);
    float spd3 = Motor_GetSpeed(MOTOR_ID_3);
    float spd4 = Motor_GetSpeed(MOTOR_ID_4);

    UART_IO_Printf("$STAT,%s,HDG=%.1f,X=%.3f,Y=%.3f,DIST=%.2f,REM=%.2f,"
                   "Vx=%.3f,Vy=%.3f,Wz=%.3f,"
                   "M1=%.0f,M2=%.0f,M3=%.0f,M4=%.0f,LINK=%s\r\n",
                   Chassis_GetStateName(), heading,
                   (double)pose->x, (double)pose->y,
                   traveled, remaining,
                   (double)pose->vx, (double)pose->vy, (double)pose->omega,
                   spd1, spd2, spd3, spd4,
                   Chassis_IsLinkLost() ? "LOST" : "OK");
}

/* USER CODE END 4 */

void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */

  UART_IO_Print("\r\n!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\r\n");
  UART_IO_Printf("!!! FATAL ERROR at tick=%lu ms !!!\r\n", (unsigned long)HAL_GetTick());
  UART_IO_Print("!!! System halted. Check hardware!\r\n");
  UART_IO_Print("!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!!\r\n");

  for (volatile uint32_t i = 0; i < 1000000; i++) { __NOP(); }

  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT

void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */

  /* USER CODE END 6 */
}
#endif
