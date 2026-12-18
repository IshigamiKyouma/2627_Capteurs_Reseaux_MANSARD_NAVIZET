/*
 * mpu9250.c
 *
 * Driver I2C HAL STM32 pour MPU-9250 (accéléromètre, gyroscope, température et magnétomètre AK8963)
 * Sans variables globales.
 */

#include "mpu9250.h"

#define MPU9250_I2C_TIMEOUT 100

static HAL_StatusTypeDef write_reg(I2C_HandleTypeDef *hi2c, uint16_t addr, uint8_t reg, uint8_t value) {
    return HAL_I2C_Mem_Write(hi2c, addr, reg, I2C_MEMADD_SIZE_8BIT, &value, 1, MPU9250_I2C_TIMEOUT);
}

static HAL_StatusTypeDef read_regs(I2C_HandleTypeDef *hi2c, uint16_t addr, uint8_t reg, uint8_t *buf, uint16_t len) {
    return HAL_I2C_Mem_Read(hi2c, addr, reg, I2C_MEMADD_SIZE_8BIT, buf, len, MPU9250_I2C_TIMEOUT);
}

bool MPU9250_IsPresent(const MPU9250_Handle_t *mpu) {
    uint8_t who_am_i = 0;
    if (read_regs(mpu->hi2c, mpu->addr, MPU9250_REG_WHO_AM_I, &who_am_i, 1) != HAL_OK) {
        return false;
    }
    return (who_am_i == MPU9250_WHO_AM_I_VAL);
}

bool AK8963_IsPresent(const MPU9250_Handle_t *mpu) {
    uint8_t wia = 0;
    if (read_regs(mpu->hi2c, AK8963_ADDR, AK8963_REG_WIA, &wia, 1) != HAL_OK) {
        return false;
    }
    return (wia == AK8963_WIA_VAL);
}

bool MPU9250_Init(MPU9250_Handle_t *mpu,
                  I2C_HandleTypeDef *hi2c,
                  uint16_t addr,
                  MPU9250_AccelFS_t accel_fs,
                  MPU9250_GyroFS_t gyro_fs) {
    mpu->hi2c = hi2c;
    mpu->addr = addr;
    mpu->mag_scale = 0.15f;
    mpu->mag_asa[0] = 1.0f;
    mpu->mag_asa[1] = 1.0f;
    mpu->mag_asa[2] = 1.0f;

    /* Facteurs de sensibilité (PS-MPU-9250A-01 Tables 1 & 2) */
    switch (accel_fs) {
        case MPU9250_ACCEL_FS_2G:  mpu->accel_scale = 16384.0f; break;
        case MPU9250_ACCEL_FS_4G:  mpu->accel_scale = 8192.0f;  break;
        case MPU9250_ACCEL_FS_8G:  mpu->accel_scale = 4096.0f;  break;
        case MPU9250_ACCEL_FS_16G: mpu->accel_scale = 2048.0f;  break;
        default: return false;
    }

    switch (gyro_fs) {
        case MPU9250_GYRO_FS_250DPS:  mpu->gyro_scale = 131.0f; break;
        case MPU9250_GYRO_FS_500DPS:  mpu->gyro_scale = 65.5f;  break;
        case MPU9250_GYRO_FS_1000DPS: mpu->gyro_scale = 32.8f;  break;
        case MPU9250_GYRO_FS_2000DPS: mpu->gyro_scale = 16.4f;  break;
        default: return false;
    }

    /* Reset logiciel puis réveil avec horloge PLL auto */
    if (write_reg(hi2c, addr, MPU9250_REG_PWR_MGMT_1, 0x80) != HAL_OK) {
        return false;
    }
    HAL_Delay(100);

    if (write_reg(hi2c, addr, MPU9250_REG_PWR_MGMT_1, 0x01) != HAL_OK) {
        return false;
    }
    HAL_Delay(20);

    if (!MPU9250_IsPresent(mpu)) {
        return false;
    }

    /* Activer tous les axes accéléromètre et gyroscope */
    if (write_reg(hi2c, addr, MPU9250_REG_PWR_MGMT_2, 0x00) != HAL_OK) {
        return false;
    }

    /* Configuration des pleines échelles */
    if (write_reg(hi2c, addr, MPU9250_REG_GYRO_CONFIG, (uint8_t)(gyro_fs << 3)) != HAL_OK) {
        return false;
    }
    if (write_reg(hi2c, addr, MPU9250_REG_ACCEL_CONFIG, (uint8_t)(accel_fs << 3)) != HAL_OK) {
        return false;
    }

    /* Filtre passe-bas DLPF (~41 Hz gyro, ~44 Hz accel) */
    if (write_reg(hi2c, addr, MPU9250_REG_CONFIG, 0x03) != HAL_OK) {
        return false;
    }
    if (write_reg(hi2c, addr, MPU9250_REG_ACCEL_CONFIG2, 0x03) != HAL_OK) {
        return false;
    }

    /* Activer le mode I2C Bypass (bit BYPASS_EN = 1) pour accéder directement à l'AK8963 */
    if (write_reg(hi2c, addr, MPU9250_REG_INT_PIN_CFG, 0x02) != HAL_OK) {
        return false;
    }

    return true;
}

bool AK8963_Init(MPU9250_Handle_t *mpu, bool use_16bit, AK8963_Mode_t mode) {
    uint8_t asa_raw[3] = {0};
    uint8_t bit_flag = use_16bit ? 0x10 : 0x00;

    mpu->mag_scale = use_16bit ? 0.15f : 0.6f; /* µT/LSB */

    if (!AK8963_IsPresent(mpu)) {
        return false;
    }

    /* Passer en power-down avant d'accéder à la Fuse ROM */
    if (write_reg(mpu->hi2c, AK8963_ADDR, AK8963_REG_CNTL1, AK8963_MODE_POWER_DOWN) != HAL_OK) {
        return false;
    }
    HAL_Delay(10);

    /* Lire les coefficients d'ajustement de sensibilité usine ASAX, ASAY, ASAZ */
    if (write_reg(mpu->hi2c, AK8963_ADDR, AK8963_REG_CNTL1, AK8963_MODE_FUSE_ROM) != HAL_OK) {
        return false;
    }
    HAL_Delay(10);

    if (read_regs(mpu->hi2c, AK8963_ADDR, AK8963_REG_ASAX, asa_raw, 3) != HAL_OK) {
        return false;
    }

    for (int i = 0; i < 3; i++) {
        mpu->mag_asa[i] = (((float)asa_raw[i] - 128.0f) * 0.5f) / 128.0f + 1.0f;
    }

    /* Repasser en power-down avant de sélectionner le mode de mesure */
    if (write_reg(mpu->hi2c, AK8963_ADDR, AK8963_REG_CNTL1, AK8963_MODE_POWER_DOWN) != HAL_OK) {
        return false;
    }
    HAL_Delay(10);

    /* Démarrer le mode continu avec la résolution demandée */
    if (write_reg(mpu->hi2c, AK8963_ADDR, AK8963_REG_CNTL1, (uint8_t)(bit_flag | mode)) != HAL_OK) {
        return false;
    }
    HAL_Delay(10);

    return true;
}

bool MPU9250_ReadAccelRaw(const MPU9250_Handle_t *mpu, MPU9250_Raw3_t *raw) {
    uint8_t buf[6] = {0};
    if (read_regs(mpu->hi2c, mpu->addr, MPU9250_REG_ACCEL_XOUT_H, buf, 6) != HAL_OK) {
        return false;
    }
    /* Format big-endian (MSB puis LSB) */
    raw->x = (int16_t)((buf[0] << 8) | buf[1]);
    raw->y = (int16_t)((buf[2] << 8) | buf[3]);
    raw->z = (int16_t)((buf[4] << 8) | buf[5]);
    return true;
}

bool MPU9250_ReadGyroRaw(const MPU9250_Handle_t *mpu, MPU9250_Raw3_t *raw) {
    uint8_t buf[6] = {0};
    if (read_regs(mpu->hi2c, mpu->addr, MPU9250_REG_GYRO_XOUT_H, buf, 6) != HAL_OK) {
        return false;
    }
    /* Format big-endian (MSB puis LSB) */
    raw->x = (int16_t)((buf[0] << 8) | buf[1]);
    raw->y = (int16_t)((buf[2] << 8) | buf[3]);
    raw->z = (int16_t)((buf[4] << 8) | buf[5]);
    return true;
}

bool MPU9250_ReadTempRaw(const MPU9250_Handle_t *mpu, int16_t *raw) {
    uint8_t buf[2] = {0};
    if (read_regs(mpu->hi2c, mpu->addr, MPU9250_REG_TEMP_OUT_H, buf, 2) != HAL_OK) {
        return false;
    }
    *raw = (int16_t)((buf[0] << 8) | buf[1]);
    return true;
}

bool AK8963_ReadMagRaw(const MPU9250_Handle_t *mpu, MPU9250_Raw3_t *raw) {
    uint8_t st1 = 0;
    uint8_t buf[7] = {0}; /* HXL, HXH, HYL, HYH, HZL, HZH, ST2 */

    /* Vérifier que de nouvelles données sont prêtes (bit DRDY = 0x01) */
    if (read_regs(mpu->hi2c, AK8963_ADDR, AK8963_REG_ST1, &st1, 1) != HAL_OK) {
        return false;
    }
    if ((st1 & 0x01) == 0) {
        return false;
    }

    /* Lire les 6 octets de données + ST2 pour libérer les registres */
    if (read_regs(mpu->hi2c, AK8963_ADDR, AK8963_REG_HXL, buf, 7) != HAL_OK) {
        return false;
    }

    /* Vérifier le bit de débordement magnétique (HOFL = bit 3 de ST2) */
    if (buf[6] & 0x08) {
        return false;
    }

    /* Format little-endian (LSB puis MSB) */
    raw->x = (int16_t)((buf[1] << 8) | buf[0]);
    raw->y = (int16_t)((buf[3] << 8) | buf[2]);
    raw->z = (int16_t)((buf[5] << 8) | buf[4]);
    return true;
}

bool MPU9250_ReadAccel(const MPU9250_Handle_t *mpu, MPU9250_Vec3_t *accel_g) {
    MPU9250_Raw3_t raw;
    if (!MPU9250_ReadAccelRaw(mpu, &raw)) {
        return false;
    }
    accel_g->x = (float)raw.x / mpu->accel_scale;
    accel_g->y = (float)raw.y / mpu->accel_scale;
    accel_g->z = (float)raw.z / mpu->accel_scale;
    return true;
}

bool MPU9250_ReadGyro(const MPU9250_Handle_t *mpu, MPU9250_Vec3_t *gyro_dps) {
    MPU9250_Raw3_t raw;
    if (!MPU9250_ReadGyroRaw(mpu, &raw)) {
        return false;
    }
    gyro_dps->x = (float)raw.x / mpu->gyro_scale;
    gyro_dps->y = (float)raw.y / mpu->gyro_scale;
    gyro_dps->z = (float)raw.z / mpu->gyro_scale;
    return true;
}

bool MPU9250_ReadTemp(const MPU9250_Handle_t *mpu, float *temp_c) {
    int16_t raw = 0;
    if (!MPU9250_ReadTempRaw(mpu, &raw)) {
        return false;
    }
    /* PS-MPU-9250A-01 Table 4 : sensibilité 333.87 LSB/°C, offset 0 LSB à 21 °C */
    *temp_c = ((float)raw / 333.87f) + 21.0f;
    return true;
}

bool AK8963_ReadMag(const MPU9250_Handle_t *mpu, MPU9250_Vec3_t *mag_ut) {
    MPU9250_Raw3_t raw;
    if (!AK8963_ReadMagRaw(mpu, &raw)) {
        return false;
    }
    mag_ut->x = (float)raw.x * mpu->mag_scale * mpu->mag_asa[0];
    mag_ut->y = (float)raw.y * mpu->mag_scale * mpu->mag_asa[1];
    mag_ut->z = (float)raw.z * mpu->mag_scale * mpu->mag_asa[2];
    return true;
}
