/*
 * TIM1_mtr_drive.c
 *
 *  Created on: Aug 2, 2023
 *      Author: eholmes
 */

#include "stm32l4xx_hal.h"
#include "stm32l4xx_hal_tim.h"
#include "stm32l4xx_ll_tim.h"

#include "generic_MTR.h"



//typedef struct {
	extern	TIM_HandleTypeDef htim1;

	uint8_t gMTR_is_enabled = 0;
	uint16_t gMTR_current_duty = 4;
	uint8_t gMTR_FLT_code = 0;

	uint16_t gMTR_dTime_ns = 5;		//no overlap allowed.


	uint8_t		TIM_CLK_DIV;
	uint32_t	TIM_PERIOD_PER_CLK;
	uint32_t	TIM_CLK_FREQ;
	uint32_t	TIM_SW_FREQ;
	uint32_t	TIM_DTS_PERIOD_ps;
	uint32_t	temp_messy_REG;

//} gMTR;




void generic_MTR_en(){
	if (gMTR_is_enabled){
		gMTR_is_enabled = 0;	/* turn off routine */
		htim1.Instance->RCR = 0;	//no rep's

		generic_MTR_adj_dCycle(500, TIM_CHANNEL_2);		//oddly specific number
		gMTR_current_duty = 500;

		//set to off/idle
		htim1.Instance->BDTR &= ~TIM_BDTR_AOE;	//automatic output enable = false, outputs can only be set by software
//		generic_MTR_BRK();
//		htim1.Instance->CCER &= ~(uint32_t)(TIM_CCx_ENABLE << TIM_CHANNEL_2);
//		htim1.Instance->CCER &= ~(uint32_t)(TIM_CCxN_ENABLE << TIM_CHANNEL_2);


		htim1.Instance->BDTR &= ~TIM_BDTR_MOE;	//turn off outputs, OC,OCN → inactive states

	}
	else{
		gMTR_is_enabled = 1;	/* turn on routine */

		generic_MTR_adj_dCycle(000, TIM_CHANNEL_2);	//set to null output OC → active, OCN → inactive
		gMTR_current_duty = 000;

		htim1.Instance->CCER |= (uint32_t)(TIM_CCx_ENABLE << TIM_CHANNEL_2);
		htim1.Instance->CCER |= (uint32_t)(TIM_CCxN_ENABLE << TIM_CHANNEL_2);	//ensure both outputs are enabled

		__HAL_TIM_MOE_ENABLE(&htim1);				//set Master output enable
//		htim1.Instance->BDTR |= TIM_BDTR_AOE;		//enable outputs when brake is released, else idle state

		//enable TIM1 / begin counting
		__HAL_TIM_ENABLE(&htim1);
	}

}

char generic_MTR_is_en(){
	return gMTR_is_enabled;
}

uint16_t generic_MTR_move(uint16_t max_MTR_duty, uint16_t ramp_rate){			//engage up

	if (max_MTR_duty>1000)
		max_MTR_duty = 1000;

	if (gMTR_current_duty != max_MTR_duty){
		if (gMTR_current_duty < max_MTR_duty - ramp_rate)
			gMTR_current_duty += ramp_rate;
		else if (gMTR_current_duty > max_MTR_duty + ramp_rate)
			gMTR_current_duty -= ramp_rate;
		else
			gMTR_current_duty = max_MTR_duty;

		generic_MTR_adj_dCycle(gMTR_current_duty, TIM_CHANNEL_2);		//out of 1000


	}

	return gMTR_current_duty;
}

//uint16_t generic_MTR_move_down(uint16_t max_MTR_duty, uint16_t ramp_rate){			//engage down
//
//	if (max_MTR_duty>1000)
//		max_MTR_duty = 1000;
//
//	if (gMTR_current_duty != max_MTR_duty){
//		if (gMTR_current_duty < max_MTR_duty - ramp_rate)
//			gMTR_current_duty += ramp_rate;
//		else if (gMTR_current_duty > max_MTR_duty + ramp_rate)
//			gMTR_current_duty -= ramp_rate;
//		else
//			gMTR_current_duty = max_MTR_duty;
//
//
//		generic_MTR_adj_dCycle(gMTR_current_duty, TIM_CHANNEL_2);					//other direction on
//	}
//
//
//
//
//	return gMTR_current_duty;
//}

uint16_t generic_MTR_stop_movement(){
	if (!gMTR_is_enabled)
		return 0;

	while (gMTR_current_duty > 20){
		gMTR_current_duty -= 3;

		generic_MTR_adj_dCycle(gMTR_current_duty, TIM_CHANNEL_2);		//IF Channel 2 is driving

		HAL_Delay(2);
	}

	generic_MTR_adj_dCycle(0, TIM_CHANNEL_2);

	gMTR_current_duty = 0;

	return 1;
}

void generic_MTR_BRK(){
	LL_TIM_GenerateEvent_BRK(htim1.Instance);
	return;
}



uint32_t generic_MTR_get_freq(){
	TIM_CLK_FREQ = HAL_RCC_GetSysClockFreq();
	TIM_SW_FREQ = (TIM_CLK_FREQ / htim1.Instance->ARR);
	return TIM_SW_FREQ;

}

void generic_MTR_adj_freq(uint16_t ARR_from_80M){

	__HAL_TIM_SET_AUTORELOAD(&htim1, ARR_from_80M);

//	generic_MTR_adj_dTime(gMTR_dTime_ns);

}

void generic_MTR_adj_dCycle(uint16_t per1000, uint32_t Channel){
	uint32_t tmp_arr = __HAL_TIM_GET_AUTORELOAD(&htim1);
	uint32_t tmp_duty = ((tmp_arr * per1000) + 1) / 1000;

	if (tmp_duty > 65500)
		tmp_duty = 65500;

	__HAL_TIM_SET_COMPARE(&htim1, Channel, (uint16_t)tmp_duty);
}

void generic_MTR_adj_dTime(uint16_t Dead_time){

	temp_messy_REG = Dead_time & 0xFF;
	LL_TIM_OC_SetDeadTime(htim1.Instance, temp_messy_REG);
//	generic_MTR_get_dTime();

}

uint16_t generic_MTR_get_dInc(){

	if (temp_messy_REG & 0x80){
		if (temp_messy_REG & (0b111 << 5))
			return ((16 * TIM_DTS_PERIOD_ps) / 1000);
		else if (temp_messy_REG & (0b110 << 5))
			return (( 8 * TIM_DTS_PERIOD_ps) / 1000);
		else /* (temp_messy_REG & (0b10x << 5)) */
			return (( 2 * TIM_DTS_PERIOD_ps) / 1000);
	}
	else{
		return TIM_DTS_PERIOD_ps / 1000;
	}
}


uint16_t generic_MTR_get_dTime(){
	TIM_DTS_PERIOD_ps = TIM_CALC_DTS(TIM_CLK_FREQ, __HAL_TIM_GET_CLOCKDIVISION(&htim1));

	temp_messy_REG = htim1.Instance->BDTR & 0xFF;

	if (temp_messy_REG & 0x80){
		if ((temp_messy_REG >> 5) == 0b111)
			gMTR_dTime_ns = (16 * TIM_DTS_PERIOD_ps * (32 + (temp_messy_REG & 0x1F))) /1000;
		else if ((temp_messy_REG >> 5) == 0b110)
			gMTR_dTime_ns = ( 8 * TIM_DTS_PERIOD_ps * (32 + (temp_messy_REG & 0x1F))) /1000;
		else /* (temp_messy_REG == (0b10x << 5)) */
			gMTR_dTime_ns = ( 2 * TIM_DTS_PERIOD_ps * (64 + (temp_messy_REG & 0x3F))) /1000;
		//multiple
	}
	else{
		gMTR_dTime_ns = TIM_DTS_PERIOD_ps * temp_messy_REG / 1000;
	}


	return gMTR_dTime_ns;
}


