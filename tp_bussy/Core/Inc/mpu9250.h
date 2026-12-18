/*
 * mpu9250.h
 *
 * Driver I2C HAL STM32 pour MPU-9250 (accéléromètre, gyroscope, température et magnétomètre AK8963)
 * Sans variables globales : toutes les données de configuration et de calibration sont
 * stockées dans une structure MPU9250_Handle_t passée par pointeur.
 */

#ifndef MPU9250_H
#define MPU9250_H

#include <stdbool.h>
#include <stdint.h>
#include "main.h"

/* Adresses I2C (7 bits décalés à gauche pour STM32 HAL) */
#define MPU9250_ADDR_AD0_LOW   (0x68 << 1)
#define MPU9250_ADDR_AD0_HIGH  (0x69 << 1)
#define AK8963_ADDR            (0x0C << 1)

/* Identifiants attendus */
#define MPU9250_WHO_AM_I_VAL   0x71
#define AK8963_WIA_VAL         0x48

/* Registres MPU-9250 */
#define MPU9250_REG_CONFIG         0x1A
#define MPU9250_REG_GYRO_CONFIG    0x1B
#define MPU9250_REG_ACCEL_CONFIG   0x1C
#define MPU9250_REG_ACCEL_CONFIG2  0x1D
#define MPU9250_REG_INT_PIN_CFG    0x37
#define MPU9250_REG_ACCEL_XOUT_H   0x3B
#define MPU9250_REG_TEMP_OUT_H     0x41
#define MPU9250_REG_GYRO_XOUT_H    0x43
#define MPU9250_REG_PWR_MGMT_1     0x6B
#define MPU9250_REG_PWR_MGMT_2     0x6C
#define MPU9250_REG_WHO_AM_I       0x75

/* Registres magnétomètre AK8963 (accessible en mode bypass I2C) */
#define AK8963_REG_WIA             0x00
#define AK8963_REG_ST1             0x02
#define AK8963_REG_HXL             0x03
#define AK8963_REG_ST2             0x09
#define AK8963_REG_CNTL1           0x0A
#define AK8963_REG_CNTL2           0x0B
#define AK8963_REG_ASAX            0x10

/* Pleines échelles gyroscope (FS_SEL) */
typedef enum {
    MPU9250_GYRO_FS_250DPS  = 0,
    MPU9250_GYRO_FS_500DPS  = 1,
    MPU9250_GYRO_FS_1000DPS = 2,
    MPU9250_GYRO_FS_2000DPS = 3
} MPU9250_GyroFS_t;

/* Pleines échelles accéléromètre (AFS_SEL) */
typedef enum {
    MPU9250_ACCEL_FS_2G  = 0,
    MPU9250_ACCEL_FS_4G  = 1,
    MPU9250_ACCEL_FS_8G  = 2,
    MPU9250_ACCEL_FS_16G = 3
} MPU9250_AccelFS_t;

/* Résolution / mode de mesure du magnétomètre AK8963 */
typedef enum {
    AK8963_MODE_POWER_DOWN = 0x00,
    AK8963_MODE_CONT_8HZ   = 0x02,
    AK8963_MODE_CONT_100HZ = 0x06,
    AK8963_MODE_FUSE_ROM   = 0x0F
} AK8963_Mode_t;

/* Structure de gestion (remplace les variables globales) */
typedef struct {
    I2C_HandleTypeDef *hi2c;
    uint16_t addr;            /* Adresse I2C MPU-9250 décalée (ex: MPU9250_ADDR_AD0_LOW) */
    float accel_scale;        /* LSB/g */
    float gyro_scale;         /* LSB/(°/s) */
    float mag_scale;          /* µT/LSB */
    float mag_asa[3];         /* Facteurs d'ajustement usine AK8963 (X, Y, Z) */
} MPU9250_Handle_t;

/* Structure de données brutes 3 axes */
typedef struct {
    int16_t x;
    int16_t y;
    int16_t z;
} MPU9250_Raw3_t;

/* Structure de données converties 3 axes (g, °/s ou µT) */
typedef struct {
    float x;
    float y;
    float z;
} MPU9250_Vec3_t;

/* Vérification d'identité */
bool MPU9250_IsPresent(const MPU9250_Handle_t *mpu);
bool AK8963_IsPresent(const MPU9250_Handle_t *mpu);

/* Initialisation et configuration */
bool MPU9250_Init(MPU9250_Handle_t *mpu,
                  I2C_HandleTypeDef *hi2c,
                  uint16_t addr,
                  MPU9250_AccelFS_t accel_fs,
                  MPU9250_GyroFS_t gyro_fs);

bool AK8963_Init(MPU9250_Handle_t *mpu, bool use_16bit, AK8963_Mode_t mode);

/* Lectures brutes */
bool MPU9250_ReadAccelRaw(const MPU9250_Handle_t *mpu, MPU9250_Raw3_t *raw);
bool MPU9250_ReadGyroRaw(const MPU9250_Handle_t *mpu, MPU9250_Raw3_t *raw);
bool MPU9250_ReadTempRaw(const MPU9250_Handle_t *mpu, int16_t *raw);
bool AK8963_ReadMagRaw(const MPU9250_Handle_t *mpu, MPU9250_Raw3_t *raw);

/* Lectures converties (unités physiques) */
bool MPU9250_ReadAccel(const MPU9250_Handle_t *mpu, MPU9250_Vec3_t *accel_g);
bool MPU9250_ReadGyro(const MPU9250_Handle_t *mpu, MPU9250_Vec3_t *gyro_dps);
bool MPU9250_ReadTemp(const MPU9250_Handle_t *mpu, float *temp_c);
bool AK8963_ReadMag(const MPU9250_Handle_t *mpu, MPU9250_Vec3_t *mag_ut);

#endif /* MPU9250_H */
