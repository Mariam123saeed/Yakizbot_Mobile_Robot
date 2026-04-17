#include <stdio.h>
#include <math.h>

/* micro-ROS */
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <rmw_microros/rmw_microros.h>

/* ROS msgs */
#include <geometry_msgs/msg/twist.h>
#include <std_msgs/msg/float32.h>
#include <sensor_msgs/msg/imu.h>

/* Pico */
#include "pico/stdlib.h"
extern "C" {
    #include "pico_uart_transports.h"
}

/* HAL + Services */
#include "Encoder/encoder_hal.hpp"
#include "Encoder/encoder_service.hpp"
#include "Motor/Motor_hal.hpp"
#include "Motor/Motor.hpp"
#include "PID/PID.hpp"
#include "IMU/MPU9250_Service.hpp"

/* ================================================================
 * Robot physical parameters
 * ================================================================ */
#define WHEEL_RADIUS_CM   3.5f
#define WHEEL_BASE_CM     25.0f
#define CONTROL_DT        0.01f    // 100 Hz

/* ================================================================
 * micro-ROS objects
 * ================================================================ */
rcl_subscription_t cmd_vel_sub;

rcl_publisher_t left_rpm_pub;
rcl_publisher_t right_rpm_pub;
rcl_publisher_t imu_pub;

geometry_msgs__msg__Twist  cmd_vel_msg;
std_msgs__msg__Float32     left_rpm_msg;
std_msgs__msg__Float32     right_rpm_msg;
sensor_msgs__msg__Imu      imu_msg;

/* ================================================================
 * Encoders — 4 independent encoders, one per motor
 * ================================================================ */
EncoderHAL enc_FL(ENCODER1_PIN_A, ENCODER1_PIN_B);   // front-left
EncoderHAL enc_RL(ENCODER2_PIN_A, ENCODER2_PIN_B);   // rear-left
EncoderHAL enc_FR(ENCODER3_PIN_A, ENCODER3_PIN_B);   // front-right
EncoderHAL enc_RR(ENCODER4_PIN_A, ENCODER4_PIN_B);   // rear-right

EncoderService svc_enc_FL(enc_FL);
EncoderService svc_enc_RL(enc_RL);
EncoderService svc_enc_FR(enc_FR);
EncoderService svc_enc_RR(enc_RR);

/* ================================================================
 * Motors — 4 independent channels via 2x L298N
 * ================================================================ */
MotorHal motor_FL(MOTOR_FL_IN1, MOTOR_FL_IN2, MOTOR_FL_EN);
MotorHal motor_RL(MOTOR_RL_IN1, MOTOR_RL_IN2, MOTOR_RL_EN);
MotorHal motor_FR(MOTOR_FR_IN1, MOTOR_FR_IN2, MOTOR_FR_EN);
MotorHal motor_RR(MOTOR_RR_IN1, MOTOR_RR_IN2, MOTOR_RR_EN);

Motor svc_motor_FL(motor_FL);
Motor svc_motor_RL(motor_RL);
Motor svc_motor_FR(motor_FR);
Motor svc_motor_RR(motor_RR);

/* ================================================================
 * PID — 4 independent controllers, one per motor
 * Fields order: kp / ki / kd / dt / expected_speed
 * ================================================================ */
MotorPID::PIDINPUT pid_cfg_FL = { 1.2f, 0.01f, 0.05f, CONTROL_DT, 0.0f };
MotorPID::PIDINPUT pid_cfg_RL = { 1.2f, 0.01f, 0.05f, CONTROL_DT, 0.0f };
MotorPID::PIDINPUT pid_cfg_FR = { 1.2f, 0.01f, 0.05f, CONTROL_DT, 0.0f };
MotorPID::PIDINPUT pid_cfg_RR = { 1.2f, 0.01f, 0.05f, CONTROL_DT, 0.0f };

MotorPID pid_FL(&pid_cfg_FL);
MotorPID pid_RL(&pid_cfg_RL);
MotorPID pid_FR(&pid_cfg_FR);
MotorPID pid_RR(&pid_cfg_RR);

/* ================================================================
 * IMU
 * ================================================================ */
MPU9250_HAL imu_hal(i2c1, MPU6500_DEFAULT_ADDRESS);   // i2c1 on GPIO 26,27
IMUService  imu_service(imu_hal);

/* ================================================================
 * Target RPM per side — set by cmd_vel, read by control loop
 * ================================================================ */
static float target_left_rpm  = 0.0f;
static float target_right_rpm = 0.0f;
static bool  target_left_cw   = true;
static bool  target_right_cw  = true;

/* ================================================================
 * cmd_vel callback
 * Converts Twist → target RPM for left and right sides.
 * All 4 PIDs on the same side get the same target — each one
 * corrects its own motor independently.
 * ================================================================ */
void cmd_vel_callback(const void* msg)
{
    const geometry_msgs__msg__Twist* twist =
        (const geometry_msgs__msg__Twist*)msg;

    float linear  = twist->linear.x  * 100.0f;   // m/s → cm/s
    float angular = twist->angular.z;             // rad/s

    float left_speed_cm_s  = linear - (angular * WHEEL_BASE_CM / 2.0f);
    float right_speed_cm_s = linear + (angular * WHEEL_BASE_CM / 2.0f);

    target_left_rpm  = (left_speed_cm_s  / (2.0f * (float)M_PI * WHEEL_RADIUS_CM)) * 60.0f;
    target_right_rpm = (right_speed_cm_s / (2.0f * (float)M_PI * WHEEL_RADIUS_CM)) * 60.0f;

    target_left_cw  = (target_left_rpm  >= 0.0f);
    target_right_cw = (target_right_rpm >= 0.0f);

    float abs_left  = fabsf(target_left_rpm);
    float abs_right = fabsf(target_right_rpm);

    /* Update all 4 PIDs — FL+RL get left target, FR+RR get right target */
    pid_FL.SetSpeedRPM(abs_left,  target_left_cw);
    pid_RL.SetSpeedRPM(abs_left,  target_left_cw);
    pid_FR.SetSpeedRPM(abs_right, target_right_cw);
    pid_RR.SetSpeedRPM(abs_right, target_right_cw);

    printf("CMD_VEL → L: %.1f RPM   R: %.1f RPM\n",
           target_left_rpm, target_right_rpm);
}

/* ================================================================
 * Control loop — 100 Hz
 *
 * Each motor has its own encoder + PID → independent correction.
 * Even if FL drifts from RL, each one self-corrects to the same
 * target RPM, keeping the robot straight.
 * ================================================================ */
void control_timer_callback(rcl_timer_t* timer, int64_t)
{
    if (!timer) return;

    /* Read RPM from each encoder independently */
    float rpm_FL = svc_enc_FL.encoder_getRPM();
    float rpm_RL = svc_enc_RL.encoder_getRPM();
    float rpm_FR = svc_enc_FR.encoder_getRPM();
    float rpm_RR = svc_enc_RR.encoder_getRPM();

    /* Each PID computes its own correction */
    float throttle_FL = pid_FL.UpdateThrottle(rpm_FL);
    float throttle_RL = pid_RL.UpdateThrottle(rpm_RL);
    float throttle_FR = pid_FR.UpdateThrottle(rpm_FR);
    float throttle_RR = pid_RR.UpdateThrottle(rpm_RR);

    /* Apply throttle to each motor independently */
    svc_motor_FL.setSpeed(throttle_FL);
    svc_motor_RL.setSpeed(throttle_RL);
    svc_motor_FR.setSpeed(throttle_FR);
    svc_motor_RR.setSpeed(throttle_RR);

    /* Publish average RPM per side as feedback */
    left_rpm_msg.data  = (rpm_FL + rpm_RL) / 2.0f;
    right_rpm_msg.data = (rpm_FR + rpm_RR) / 2.0f;

    rcl_ret_t r1 = rcl_publish(&left_rpm_pub,  &left_rpm_msg,  NULL);
    rcl_ret_t r2 = rcl_publish(&right_rpm_pub, &right_rpm_msg, NULL);

    if (r1 != RCL_RET_OK || r2 != RCL_RET_OK)
        printf("Failed to publish wheel RPM\n");
}

/* ================================================================
 * IMU timer — 50 Hz
 * ================================================================ */
void imu_timer_callback(rcl_timer_t*, int64_t)
{
    IMUData data = imu_service.getAll();

    imu_msg.linear_acceleration.x = data.accel.x_g;
    imu_msg.linear_acceleration.y = data.accel.y_g;
    imu_msg.linear_acceleration.z = data.accel.z_g;

    imu_msg.angular_velocity.x = data.gyro.x_dps;
    imu_msg.angular_velocity.y = data.gyro.y_dps;
    imu_msg.angular_velocity.z = data.gyro.z_dps;

    rcl_ret_t ret = rcl_publish(&imu_pub, &imu_msg, NULL);
    if (ret != RCL_RET_OK)
        printf("Failed to publish IMU message\n");
}

/* ================================================================
 * main
 * ================================================================ */
int main()
{
    stdio_init_all();
    sleep_ms(1500);
    printf("4-Wheel Robot (4x PID, 2x L298N) Starting...\n");

    rmw_uros_set_custom_transport(
        true, NULL,
        pico_serial_transport_open,
        pico_serial_transport_close,
        pico_serial_transport_write,
        pico_serial_transport_read
    );

    /* ── Init all 4 encoders ───────────────────────────────────── */
    enc_FL.encoder_init();
    enc_RL.encoder_init();
    enc_FR.encoder_init();
    enc_RR.encoder_init();

    svc_enc_FL.encoder_start();
    svc_enc_RL.encoder_start();
    svc_enc_FR.encoder_start();
    svc_enc_RR.encoder_start();
    printf("All 4 encoders initialized\n");

    /* ── Init all 4 motors ─────────────────────────────────────── */
    motor_FL.init();
    motor_RL.init();
    motor_FR.init();
    motor_RR.init();
    printf("All 4 motors initialized\n");

    /* ── Init IMU on i2c1 (GPIO 26=SDA, 27=SCL) ───────────────── */
    while (!imu_hal.begin(26, 27, 400000))
    {
        printf("IMU HAL begin failed, retrying...\n");
        sleep_ms(500);
    }
    while (!imu_service.begin())
    {
        printf("IMU Service begin failed, retrying...\n");
        sleep_ms(500);
    }
    printf("IMU ready\n");

    /* ── micro-ROS ─────────────────────────────────────────────── */
    rcl_allocator_t  allocator = rcl_get_default_allocator();
    rclc_support_t   support;
    rcl_node_t       node;
    rclc_executor_t  executor;
    rcl_timer_t      control_timer;
    rcl_timer_t      imu_timer;

    rcl_ret_t ret = rmw_uros_ping_agent(1000, 120);
    if (ret != RCL_RET_OK)
    {
        printf("Cannot reach micro-ROS agent → exiting\n");
        return ret;
    }

    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "robot_control_node", "", &support);

    /* ── Topics ─────────────────────────────────────────────────── */
    rclc_subscription_init_default(
        &cmd_vel_sub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),
        "/cmd_vel"
    );
    rclc_publisher_init_default(
        &left_rpm_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "/wheel/left/rpm"
    );
    rclc_publisher_init_default(
        &right_rpm_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Float32),
        "/wheel/right/rpm"
    );
    rclc_publisher_init_default(
        &imu_pub, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(sensor_msgs, msg, Imu),
        "/imu/data"
    );

    /* ── Timers ─────────────────────────────────────────────────── */
    rclc_timer_init_default(
        &control_timer, &support,
        RCL_MS_TO_NS(10), control_timer_callback   // 100 Hz
    );
    rclc_timer_init_default(
        &imu_timer, &support,
        RCL_MS_TO_NS(20), imu_timer_callback       // 50 Hz
    );

    /* ── Executor: 1 sub + 2 timers = 3 handles ─────────────────── */
    rclc_executor_init(&executor, &support.context, 3, &allocator);
    rclc_executor_add_subscription(&executor, &cmd_vel_sub, &cmd_vel_msg,
                                   &cmd_vel_callback, ON_NEW_DATA);
    rclc_executor_add_timer(&executor, &control_timer);
    rclc_executor_add_timer(&executor, &imu_timer);

    printf("Robot ready — 4 motors, 4 encoders, 4 PIDs — waiting for /cmd_vel\n");

    while (true)
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

    rclc_executor_fini(&executor);
    rcl_node_fini(&node);
    rclc_support_fini(&support);

    return 0;
}