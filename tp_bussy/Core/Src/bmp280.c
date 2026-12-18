/*
 * bmp280.c
 *
 *  Created on: Dec 18, 2026
 *      Author: redoubot67
 */

#include <stdbool.h>
#include <stdio.h>
#include "main.h"
#include "bmp280.h"

#define BMP_REG (0x77 << 1)
#define ID_REG (0xD0)
#define CHIP_ID (0x58)
#define CONFIG_MODE (0xF4)
#define SAMPLE_MODE (0xF4)
#define TEMP_REG_MSB (0xFA)
#define TEMP_REG_LSB (0xFB)
#define TEMP_REG_XLSB (0xFC)
#define PRESS_REG_MSB (0xF7)
#define CALIB_P_REG   (0x8E)
extern UART_HandleTypeDef huart2;
extern I2C_HandleTypeDef hi2c1;



uint16_t dig_T1;
int16_t  dig_T2, dig_T3;
int32_t  t_fine;

bool is_BMP280(){
	uint8_t reg = ID_REG;
	HAL_I2C_Master_Transmit(&hi2c1, BMP_REG, &reg, 1,100);
	uint8_t chip_id = 0;
	HAL_I2C_Master_Receive(&hi2c1, BMP_REG, &chip_id, 1, 100);
	return (chip_id == CHIP_ID)?1:0;
}

void bmp_config(){
	uint8_t reg = CONFIG_MODE;
	uint8_t temp_value = 0b010;
	uint8_t press_value = 0b101;
	uint8_t normal_mode = 0b11;
	uint8_t value = (temp_value<<5) + (press_value<<2) + (normal_mode << 0);
	printf("value %d", value);
	uint8_t tx_buf[2] = {reg, value};
	HAL_I2C_Master_Transmit(&hi2c1, BMP_REG, tx_buf, sizeof(tx_buf), 100);

	HAL_I2C_Master_Receive(&hi2c1, BMP_REG, &value, 1 , 100);
	printf("value: %d",value);
}


// À déclarer en global (ou dans une struct)


void bmp280_read_calib_temp(void) {
    uint8_t reg = 0x88;
    uint8_t calib[6] = {0};

    HAL_I2C_Master_Transmit(&hi2c1, BMP_REG, &reg, 1, 100);
    HAL_I2C_Master_Receive(&hi2c1, BMP_REG, calib, 6, 100);

    dig_T1 = (uint16_t)((calib[1] << 8) | calib[0]);
    dig_T2 = (int16_t)((calib[3] << 8)  | calib[2]);
    dig_T3 = (int16_t)((calib[5] << 8)  | calib[4]);
}

void bmp280_read_calib_press(BMP280_CalibP_t *calib) {
    uint8_t reg = CALIB_P_REG; // 0x8E
    uint8_t buf[18] = {0};

    HAL_I2C_Master_Transmit(&hi2c1, BMP_REG, &reg, 1, 100);
    HAL_I2C_Master_Receive(&hi2c1, BMP_REG, buf, 18, 100);

    calib->dig_P1 = (uint16_t)((buf[1]  << 8) | buf[0]);
    calib->dig_P2 = (int16_t) ((buf[3]  << 8) | buf[2]);
    calib->dig_P3 = (int16_t) ((buf[5]  << 8) | buf[4]);
    calib->dig_P4 = (int16_t) ((buf[7]  << 8) | buf[6]);
    calib->dig_P5 = (int16_t) ((buf[9]  << 8) | buf[8]);
    calib->dig_P6 = (int16_t) ((buf[11] << 8) | buf[10]);
    calib->dig_P7 = (int16_t) ((buf[13] << 8) | buf[12]);
    calib->dig_P8 = (int16_t) ((buf[15] << 8) | buf[14]);
    calib->dig_P9 = (int16_t) ((buf[17] << 8) | buf[16]);
}


int32_t get_value_temp(void) {
    uint8_t reg = TEMP_REG_MSB;
    uint8_t buf[3] = {0};

    HAL_I2C_Master_Transmit(&hi2c1, BMP_REG, &reg, 1, 100);
    HAL_I2C_Master_Receive(&hi2c1, BMP_REG, buf, 3, 100);

    int32_t adc_T = ((int32_t)buf[0] << 12) |
                    ((int32_t)buf[1] << 4)  |
                    ((int32_t)buf[2] >> 4);

    int32_t var1 = ((((adc_T >> 3) - ((int32_t)dig_T1 << 1))) * ((int32_t)dig_T2)) >> 11;
    int32_t var2 = (((((adc_T >> 4) - ((int32_t)dig_T1)) * ((adc_T >> 4) - ((int32_t)dig_T1))) >> 12) * ((int32_t)dig_T3)) >> 14;
    t_fine = var1 + var2;
    return (t_fine * 5 + 128) >> 8;
}

uint32_t get_value_press(const BMP280_CalibP_t *calib, int32_t t_fine) {
    uint8_t reg = PRESS_REG_MSB; // 0xF7
    uint8_t buf[3] = {0};

    // Lecture en rafale de 0xF7 (MSB), 0xF8 (LSB), 0xF9 (XLSB)
    HAL_I2C_Master_Transmit(&hi2c1, BMP_REG, &reg, 1, 100);
    HAL_I2C_Master_Receive(&hi2c1, BMP_REG, buf, 3, 100);

    // Assemblage de la valeur brute 20 bits
    int32_t adc_P = ((int32_t)buf[0] << 12) |
                    ((int32_t)buf[1] << 4)  |
                    ((int32_t)buf[2] >> 4);

    // Formule de compensation 32 bits (datasheet section 8.2)
    int32_t var1, var2;
    uint32_t p;

    var1 = (t_fine >> 1) - (int32_t)64000;
    var2 = (((var1 >> 2) * (var1 >> 2)) >> 11) * ((int32_t)calib->dig_P6);
    var2 = var2 + ((var1 * ((int32_t)calib->dig_P5)) << 1);
    var2 = (var2 >> 2) + (((int32_t)calib->dig_P4) << 16);
    var1 = (((calib->dig_P3 * (((var1 >> 2) * (var1 >> 2)) >> 13)) >> 3) +
            ((((int32_t)calib->dig_P2) * var1) >> 1)) >> 18;
    var1 = ((((32768 + var1)) * ((int32_t)calib->dig_P1)) >> 15);

    if (var1 == 0) {
        return 0; // évite une division par zéro
    }

    p = (((uint32_t)(((int32_t)1048576) - adc_P) - (var2 >> 12))) * 3125;
    if (p < 0x80000000) {
        p = (p << 1) / ((uint32_t)var1);
    } else {
        p = (p / (uint32_t)var1) * 2;
    }

    var1 = (((int32_t)calib->dig_P9) * ((int32_t)(((p >> 3) * (p >> 3)) >> 13))) >> 12;
    var2 = (((int32_t)(p >> 2)) * ((int32_t)calib->dig_P8)) >> 13;
    p = (uint32_t)((int32_t)p + ((var1 + var2 + calib->dig_P7) >> 4));

    return p;
}
