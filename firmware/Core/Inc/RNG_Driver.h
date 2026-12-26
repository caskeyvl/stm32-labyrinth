/*
 * RNG_Driver.h
 *
 *  Created on: Apr 19, 2026
 *      Author: caskeyvl
 */

#ifndef INC_RNG_DRIVER_H_
#define INC_RNG_DRIVER_H_

#include "stm32f4xx_hal.h"

void 	 RNG_Init(void);
uint32_t RNG_Next(void);

#endif /* INC_RNG_DRIVER_H_ */
