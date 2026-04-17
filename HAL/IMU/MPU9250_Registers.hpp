#ifndef MPU9250_REGISTERS_HPP
#define MPU9250_REGISTERS_HPP

/* Default I2C address for MPU6500 (part of MPU9250) */
#define MPU6500_DEFAULT_ADDRESS  0x68

/* ── Identification ─────────────────────────────────────────── */
#define WHO_AM_I        0x75   /**< Expected: 0x71 (MPU9250), 0x70 (MPU6500) */

/* ── Power / Clock ──────────────────────────────────────────── */
#define PWR_MGMT_1      0x6B
#define PWR_MGMT_2      0x6C

/* ── Sample-rate / Filter ────────────────────────────────────── */
#define SMPLRT_DIV      0x19
#define CONFIG          0x1A   /**< DLPF + FSYNC for gyro/temp */

/* ── Sensor configuration ────────────────────────────────────── */
#define GYRO_CONFIG     0x1B   /**< Gyroscope full-scale range  — WAS MISSING */
#define ACCEL_CONFIG    0x1C   /**< Accelerometer full-scale range — WAS MISSING */
#define ACCEL_CONFIG2   0x1D   /**< Accelerometer DLPF */

/* ── Interrupt ───────────────────────────────────────────────── */
#define INT_PIN_CFG     0x37
#define INT_ENABLE      0x38

/* ── Accelerometer output (raw) ──────────────────────────────── */
#define ACCEL_XOUT_H    0x3B
#define ACCEL_XOUT_L    0x3C
#define ACCEL_YOUT_H    0x3D
#define ACCEL_YOUT_L    0x3E
#define ACCEL_ZOUT_H    0x3F
#define ACCEL_ZOUT_L    0x40

/* ── Temperature output ──────────────────────────────────────── */
#define TEMP_OUT_H      0x41
#define TEMP_OUT_L      0x42

/* ── Gyroscope output (raw) ──────────────────────────────────── */
#define GYRO_XOUT_H     0x43
#define GYRO_XOUT_L     0x44
#define GYRO_YOUT_H     0x45
#define GYRO_YOUT_L     0x46
#define GYRO_ZOUT_H     0x47
#define GYRO_ZOUT_L     0x48

/* ── I2C Master / User control ───────────────────────────────── */
#define USER_CTRL       0x6A
#define I2C_MST_CTRL    0x24
#define I2C_SLV4_CTRL   0x34
#define I2C_SLV4_ADDR   0x31

/* ── AK8963 Magnetometer ─────────────────────────────────────── */
#define AK8963_DEFAULT_ADDRESS  0x0C
#define AK8963_XOUT_L           0x03

/* ════════════════════════════════════════════════════════════════
 * Gyroscope full-scale range bits  (write to GYRO_CONFIG [4:3])
 * ════════════════════════════════════════════════════════════════ */
#define GYRO_FS_250    0x00   /**< ±250  dps  →  scale = 1/131.0    */
#define GYRO_FS_500    0x08   /**< ±500  dps  →  scale = 1/65.5     */
#define GYRO_FS_1000   0x10   /**< ±1000 dps  →  scale = 1/32.8     */
#define GYRO_FS_2000   0x18   /**< ±2000 dps  →  scale = 1/16.4     */

/* ════════════════════════════════════════════════════════════════
 * Accelerometer full-scale range bits  (write to ACCEL_CONFIG [4:3])
 * ════════════════════════════════════════════════════════════════ */
#define ACCEL_FS_2G    0x00   /**< ±2g   →  scale = 1/16384.0  */
#define ACCEL_FS_4G    0x08   /**< ±4g   →  scale = 1/8192.0   */
#define ACCEL_FS_8G    0x10   /**< ±8g   →  scale = 1/4096.0   */
#define ACCEL_FS_16G   0x18   /**< ±16g  →  scale = 1/2048.0   */

#endif // MPU9250_REGISTERS_HPP