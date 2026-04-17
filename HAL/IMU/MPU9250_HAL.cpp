#include <cstring>
#include "IMU/MPU9250_HAL.hpp"

/* ============================================================
 * Constructor
 * ============================================================ */
MPU9250_HAL::MPU9250_HAL(i2c_inst_t* i2c, uint8_t address)
    : i2c_(i2c), address_(address), i2c_configured_(false)
{}

/* ============================================================
 * begin
 * ============================================================ */
bool MPU9250_HAL::begin(uint sda_pin, uint scl_pin, uint32_t baudrate_hz)
{
    i2c_init(i2c_, baudrate_hz);

    gpio_set_function(sda_pin, GPIO_FUNC_I2C);
    gpio_set_function(scl_pin, GPIO_FUNC_I2C);
    gpio_pull_up(sda_pin);
    gpio_pull_up(scl_pin);

    i2c_configured_ = true;
    sleep_ms(10);

    return testConnection();
}

/* ============================================================
 * testConnection
 *
 * FIX: Added all known WHO_AM_I values:
 *   0x68 → MPU6050 (sometimes used as fallback)
 *   0x70 → MPU6500
 *   0x71 → MPU9250  (most common)
 *   0x73 → MPU9255
 * ============================================================ */
bool MPU9250_HAL::testConnection()
{
    if (!i2c_configured_)
        return false;

    uint8_t who = 0;
    if (!readBytes(WHO_AM_I, &who, 1))
        return false;

    return (who == 0x68 || who == 0x70 || who == 0x71 || who == 0x73);
}

/* ============================================================
 * initMPU9250
 *
 * FIX: Added GYRO_CONFIG and ACCEL_CONFIG writes so that the
 *      scale factors used in IMUService (±250 dps, ±2g) match
 *      what the hardware is actually configured for.
 * ============================================================ */
bool MPU9250_HAL::initMPU9250()
{
    if (!i2c_configured_)
        return false;

    /* 1. Reset device (bit 7 of PWR_MGMT_1) */
    if (!writeByte(PWR_MGMT_1, 0x80))
        return false;
    sleep_ms(100);

    /* 2. Wake up + select PLL clock (bit 0) */
    if (!writeByte(PWR_MGMT_1, 0x01))
        return false;
    sleep_ms(50);

    /* 3. Gyro DLPF — 41 Hz bandwidth */
    if (!writeByte(CONFIG, 0x03))
        return false;

    /* 4. Sample-rate divider → ODR = 1 kHz / (1 + 4) = 200 Hz */
    if (!writeByte(SMPLRT_DIV, 0x04))
        return false;

    /* 5. Gyroscope full-scale = ±250 dps  (matches gyroScale_ = 1/131) */
    if (!writeByte(GYRO_CONFIG, GYRO_FS_250))   // ← WAS MISSING
        return false;

    /* 6. Accelerometer full-scale = ±2g  (matches accelScale_ = 1/16384) */
    if (!writeByte(ACCEL_CONFIG, ACCEL_FS_2G))  // ← WAS MISSING
        return false;

    /* 7. Accel DLPF — 41 Hz bandwidth */
    if (!writeByte(ACCEL_CONFIG2, 0x03))
        return false;

    return true;
}

/* ============================================================
 * initAK8963
 * ============================================================ */
bool MPU9250_HAL::initAK8963()
{
    /* Enable bypass so the Raspberry Pi / Pico can talk directly
       to the AK8963 on the same I2C bus */
    if (!writeByte(INT_PIN_CFG, 0x02))  // BYPASS_EN
        return false;
    sleep_ms(10);
    return true;
}

/* ============================================================
 * writeByte
 * ============================================================ */
bool MPU9250_HAL::writeByte(uint8_t reg, uint8_t value)
{
    if (!i2c_configured_)
        return false;

    uint8_t buf[2] = {reg, value};
    int ret = i2c_write_blocking(i2c_, address_, buf, 2, false);
    return (ret == 2);
}

/* ============================================================
 * readBytes
 * ============================================================ */
bool MPU9250_HAL::readBytes(uint8_t reg, uint8_t* buffer, size_t len)
{
    if (!i2c_configured_)
        return false;

    /* Send register address, keep bus busy (no stop) */
    int ret = i2c_write_blocking(i2c_, address_, &reg, 1, true);
    if (ret < 0)
        return false;

    int r = i2c_read_blocking(i2c_, address_, buffer, len, false);
    return (r == (int)len);
}

/* ============================================================
 * readAccelRaw
 * ============================================================ */
bool MPU9250_HAL::readAccelRaw(int16_t& ax, int16_t& ay, int16_t& az)
{
    uint8_t buf[6];
    if (!readBytes(ACCEL_XOUT_H, buf, 6))
        return false;

    ax = (int16_t)((buf[0] << 8) | buf[1]);
    ay = (int16_t)((buf[2] << 8) | buf[3]);
    az = (int16_t)((buf[4] << 8) | buf[5]);
    return true;
}

/* ============================================================
 * readGyroRaw
 * ============================================================ */
bool MPU9250_HAL::readGyroRaw(int16_t& gx, int16_t& gy, int16_t& gz)
{
    uint8_t buf[6];
    if (!readBytes(GYRO_XOUT_H, buf, 6))
        return false;

    gx = (int16_t)((buf[0] << 8) | buf[1]);
    gy = (int16_t)((buf[2] << 8) | buf[3]);
    gz = (int16_t)((buf[4] << 8) | buf[5]);
    return true;
}

/* ============================================================
 * readTempRaw
 * ============================================================ */
bool MPU9250_HAL::readTempRaw(int16_t& temp)
{
    uint8_t buf[2];
    if (!readBytes(TEMP_OUT_H, buf, 2))
        return false;

    temp = (int16_t)((buf[0] << 8) | buf[1]);
    return true;
}

/* ============================================================
 * readAllRaw  — reads 14 bytes in one burst: accel + temp + gyro
 * Register map: 0x3B..0x48
 *   [0..5]   accel X/Y/Z
 *   [6..7]   temperature
 *   [8..13]  gyro  X/Y/Z
 * ============================================================ */
bool MPU9250_HAL::readAllRaw(int16_t& ax, int16_t& ay, int16_t& az,
                              int16_t& gx, int16_t& gy, int16_t& gz,
                              int16_t& temp)
{
    uint8_t buf[14];
    if (!readBytes(ACCEL_XOUT_H, buf, 14))
        return false;

    ax   = (int16_t)((buf[0]  << 8) | buf[1]);
    ay   = (int16_t)((buf[2]  << 8) | buf[3]);
    az   = (int16_t)((buf[4]  << 8) | buf[5]);
    temp = (int16_t)((buf[6]  << 8) | buf[7]);
    gx   = (int16_t)((buf[8]  << 8) | buf[9]);
    gy   = (int16_t)((buf[10] << 8) | buf[11]);
    gz   = (int16_t)((buf[12] << 8) | buf[13]);
    return true;
}

/* ============================================================
 * readMagRaw  — talks directly to AK8963 (bypass mode)
 * AK8963 data is little-endian (L byte first)
 * ============================================================ */
bool MPU9250_HAL::readMagRaw(int16_t& mx, int16_t& my, int16_t& mz)
{
    if (!i2c_configured_)
        return false;

    uint8_t buf[6];
    uint8_t reg = AK8963_XOUT_L;

    int ret = i2c_write_blocking(i2c_, AK8963_DEFAULT_ADDRESS, &reg, 1, true);
    if (ret < 0)
        return false;

    ret = i2c_read_blocking(i2c_, AK8963_DEFAULT_ADDRESS, buf, 6, false);
    if (ret != 6)
        return false;

    /* AK8963: little-endian order */
    mx = (int16_t)((buf[1] << 8) | buf[0]);
    my = (int16_t)((buf[3] << 8) | buf[2]);
    mz = (int16_t)((buf[5] << 8) | buf[4]);
    return true;
}