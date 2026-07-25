#pragma once
#ifndef ROBOT_DEF_H
#define ROBOT_DEF_H

#include "ins_task.h"
#include "master_process.h"
#include "stdint.h"

// Board selection
#define ONE_BOARD  //单板控制整车
// #define CHASSIS_BOARD  //底盘板（双板模式）
// #define GIMBAL_BOARD   //云台板（双板模式）

// Vision transport
#define VISION_USE_VCP  //视觉数据通过VCP传输
// #define VISION_USE_UART

// Navigation transport
#define NAVIGATION_USE_USART6  // USART6用于接收ROS导航速度指令,启用后不再使用USART6裁判系统/UI
#define NAVIGATION_DEFAULT_CHASSIS_POWER_LIMIT 80u

// Gimbal parameters（云台参数）
#define YAW_CHASSIS_ALIGN_ECD 2711  // 云台对准底盘时的yaw电机编码器值
#define YAW_ECD_GREATER_THAN_4096 0  // 云台yaw电机编码器值是否大于4096, 0=小于4096, 1=大于4096
#define PITCH_HORIZON_ECD 3412  //pitch水平时的编码器的值
#define PITCH_MAX_ANGLE 0  //pitch最大角度限制
#define PITCH_MIN_ANGLE 0  //pitch最小角度设置

// Shooter parameters
#define ONE_BULLET_DELTA_ANGLE 36
#define REDUCTION_RATIO_LOADER 19.0f
#define NUM_PER_CIRCLE 10

// Chassis geometry, unit: mm
#define WHEEL_BASE 350
#define TRACK_WIDTH 300
#define CENTER_GIMBAL_OFFSET_X 0
#define CENTER_GIMBAL_OFFSET_Y 0
#define RADIUS_WHEEL 60
#define REDUCTION_RATIO_WHEEL 19.0f

// IMU to gimbal axis directions
#define GYRO2GIMBAL_DIR_YAW 1
#define GYRO2GIMBAL_DIR_PITCH 1
#define GYRO2GIMBAL_DIR_ROLL 1

// Chassis actual yaw rate (deg/s), updated in chassis.c
extern float chassis_wz_for_gimbal;

#if (defined(ONE_BOARD) && defined(CHASSIS_BOARD)) || \
    (defined(ONE_BOARD) && defined(GIMBAL_BOARD)) ||  \
    (defined(CHASSIS_BOARD) && defined(GIMBAL_BOARD))
#error Conflict board definition! You can only define one board type.
#endif

// Chassis motor CAN IDs
#define CHASSIS_MOTOR_LF_ID 1
#define CHASSIS_MOTOR_RF_ID 2
#define CHASSIS_MOTOR_LB_ID 4
#define CHASSIS_MOTOR_RB_ID 3

// Chassis motor reverse flags: 0 = normal, 1 = reverse
#define CHASSIS_MOTOR_LF_REVERSE 1
#define CHASSIS_MOTOR_RF_REVERSE 1
#define CHASSIS_MOTOR_LB_REVERSE 1
#define CHASSIS_MOTOR_RB_REVERSE 1

// Chassis drive type and command trim
#define CHASSIS_DRIVE_MECANUM 0
#define CHASSIS_DRIVE_OMNI_X 1
#define CHASSIS_DRIVE_TYPE CHASSIS_DRIVE_MECANUM
#define CHASSIS_CMD_DIR_TRIM_DEG 0.0f

// Single-wheel test mode
#define CHASSIS_WHEEL_TEST_DISABLE 0
#define CHASSIS_WHEEL_TEST_ENABLE 1
#define CHASSIS_WHEEL_TEST_MODE CHASSIS_WHEEL_TEST_DISABLE
#define CHASSIS_WHEEL_TEST_LF 0
#define CHASSIS_WHEEL_TEST_RF 1
#define CHASSIS_WHEEL_TEST_LB 2
#define CHASSIS_WHEEL_TEST_RB 3
#define CHASSIS_WHEEL_TEST_TARGET CHASSIS_WHEEL_TEST_LF
#define CHASSIS_WHEEL_TEST_SPEED 1500.0f

#pragma pack(1)

typedef enum
{
    ROBOT_STOP = 0,
    ROBOT_READY,
} Robot_Status_e;

typedef enum
{
    APP_OFFLINE = 0,
    APP_ONLINE,
    APP_ERROR,
} App_Status_e;

typedef enum
{
    CHASSIS_ZERO_FORCE = 0,
    CHASSIS_ROTATE,
    CHASSIS_NO_FOLLOW,
    CHASSIS_FOLLOW_GIMBAL_YAW,
} chassis_mode_e;

typedef enum
{
    GIMBAL_ZERO_FORCE = 0,
    GIMBAL_FREE_MODE,
    GIMBAL_GYRO_MODE,
} gimbal_mode_e;

typedef enum
{
    SHOOT_OFF = 0,
    SHOOT_ON,
} shoot_mode_e;

typedef enum
{
    FRICTION_OFF = 0,
    FRICTION_ON,
} friction_mode_e;

typedef enum
{
    LID_OPEN = 0,
    LID_CLOSE,
} lid_mode_e;

typedef enum
{
    LOAD_STOP = 0,
    LOAD_REVERSE,
    LOAD_1_BULLET,
    LOAD_3_BULLET,
    LOAD_BURSTFIRE,
} loader_mode_e;

typedef struct
{
    float chassis_power_mx;
} Chassis_Power_Data_s;

typedef struct
{
    float vx;
    float vy;
    float wz;
    float offset_angle;
    chassis_mode_e chassis_mode;
    int chassis_speed_buff;
} Chassis_Ctrl_Cmd_s;

typedef struct
{
    float yaw;
    float pitch;
    float chassis_rotate_wz;
    gimbal_mode_e gimbal_mode;
} Gimbal_Ctrl_Cmd_s;

typedef struct
{
    shoot_mode_e shoot_mode;
    loader_mode_e load_mode;
    lid_mode_e lid_mode;
    friction_mode_e friction_mode;
    Bullet_Speed_e bullet_speed;
    uint8_t rest_heat;
    float shoot_rate;
} Shoot_Ctrl_Cmd_s;

typedef struct
{
#if defined(CHASSIS_BOARD) || defined(GIMBAL_BOARD)
    // attitude_t chassis_imu_data;
#endif
    uint8_t rest_heat;
    Bullet_Speed_e bullet_speed;
    Enemy_Color_e enemy_color;
} Chassis_Upload_Data_s;

typedef struct
{
    attitude_t gimbal_imu_data;
    uint16_t yaw_motor_single_round_angle;
} Gimbal_Upload_Data_s;

typedef struct
{
    // Reserved for future feedback fields.
} Shoot_Upload_Data_s;

#pragma pack()

#endif // ROBOT_DEF_H
