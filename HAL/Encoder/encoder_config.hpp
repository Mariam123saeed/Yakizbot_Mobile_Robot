#ifndef ENCODER_CONFIG_HPP
#define ENCODER_CONFIG_HPP

/* ================================================================
 * Encoder GPIO Pin Assignments — 4 motors with encoders
 *
 * Layout:
 *   ENCODER1 → Motor FL (front-left)
 *   ENCODER2 → Motor RL (rear-left)
 *   ENCODER3 → Motor FR (front-right)
 *   ENCODER4 → Motor RR (rear-right)
 * ================================================================ */

/* ── Encoder 1 — Motor FL (front-left) ───────────────────────── */
#define ENCODER1_PIN_A   0
#define ENCODER1_PIN_B   1

/* ── Encoder 2 — Motor RL (rear-left) ────────────────────────── */
#define ENCODER2_PIN_A   2
#define ENCODER2_PIN_B   3

/* ── Encoder 3 — Motor FR (front-right) ──────────────────────── */
#define ENCODER3_PIN_A   14
#define ENCODER3_PIN_B   15

/* ── Encoder 4 — Motor RR (rear-right) ───────────────────────── */
#define ENCODER4_PIN_A   16
#define ENCODER4_PIN_B   17

/* ================================================================
 * Encoder Parameters
 * ================================================================ */
#define ENCODER_CPR      330     /**< Counts per revolution        */
#define WHEEL_RADIUS_CM  3.5f   /**< Wheel radius in cm           */

#endif // ENCODER_CONFIG_HPP