#ifndef MOTOR_CONFIG_HPP
#define MOTOR_CONFIG_HPP

/* ================================================================
 * Motor Pin Configuration — 4 motors via 2x L298N
 *
 * Reserved pins (encoders + comms):
 *   GPIO 0,1   → Encoder 1 (FL)
 *   GPIO 2,3   → Encoder 2 (RL)
 *   GPIO 14,15 → Encoder 3 (FR)
 *   GPIO 16,17 → Encoder 4 (RR)
 *   GPIO 0,1   → UART0 (micro-ROS) — shared with ENC1, use UART1
 *   GPIO 8,9   → UART1 TX/RX (micro-ROS)
 *   GPIO 26,27 → I2C1 SDA/SCL (IMU)
 *
 * L298N #1 — LEFT SIDE
 *   Channel A → Motor FL (front-left)
 *   Channel B → Motor RL (rear-left)
 *
 * L298N #2 — RIGHT SIDE
 *   Channel A → Motor FR (front-right)
 *   Channel B → Motor RR (rear-right)
 * ================================================================ */

/* ── L298N #1 Channel A → Motor FL ──────────────────────────── */
#define MOTOR_FL_IN1    4
#define MOTOR_FL_IN2    5
#define MOTOR_FL_EN     6     // PWM

/* ── L298N #1 Channel B → Motor RL ──────────────────────────── */
#define MOTOR_RL_IN1    10
#define MOTOR_RL_IN2    11
#define MOTOR_RL_EN     12    // PWM

/* ── L298N #2 Channel A → Motor FR ──────────────────────────── */
#define MOTOR_FR_IN1    18
#define MOTOR_FR_IN2    19
#define MOTOR_FR_EN     20    // PWM

/* ── L298N #2 Channel B → Motor RR ──────────────────────────── */
#define MOTOR_RR_IN1    21
#define MOTOR_RR_IN2    22
#define MOTOR_RR_EN     28    // PWM

/* ── PWM resolution ──────────────────────────────────────────── */
#define PWM_WRAP  1000

#endif // MOTOR_CONFIG_HPP