/*
 * RNG_Driver.c
 *
 *  Created on: Apr 21, 2026
 *      Author: caskeyvl
 */

#include "RNG_Driver.h"

uint32_t RNG_Next(void){
	while(!(RNG->SR & RNG_SR_DRDY));
	return RNG->DR;
}


