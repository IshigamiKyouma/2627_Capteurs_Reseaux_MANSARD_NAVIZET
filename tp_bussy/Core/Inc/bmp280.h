/*
 * bmp2870.h
 *
 *  Created on: Dec 18, 2026
 *      Author: redoubot67
 */

#ifndef TP_BUSSY_CORE_INC_BMP280_H_
#define TP_BUSSY_CORE_INC_BMP280_H_

#include <stdbool.h>


typedef struct {
    uint16_t dig_P1;
    int16_t  dig_P2;
    int16_t  dig_P3;
    int16_t  dig_P4;
    int16_t  dig_P5;
    int16_t  dig_P6;
    int16_t  dig_P7;
    int16_t  dig_P8;
    int16_t  dig_P9;
} BMP280_CalibP_t;

void bmp_config();
bool is_BMP280();
void bmp280_read_calib_temp();
int32_t get_value_temp(void);
void bmp280_read_calib_press(BMP280_CalibP_t *calib);
uint32_t get_value_press(const BMP280_CalibP_t *calib, int32_t t_fine);



#endif /* TP_BUSSY_CORE_INC_BMP280_H_ */
