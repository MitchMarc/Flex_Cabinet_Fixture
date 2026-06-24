/*
 * generic_MTR.h
 *
 *  Created on: Aug 2, 2023
 *      Author: eholmes
 */

#ifndef INC_GENERIC_MTR_H_
#define INC_GENERIC_MTR_H_


/**
  * @brief  Enable the motor controller.
  * @note   toggles the controller state
  * @note	requires ~300µs to boot
  * @param  none
  * @retval none.
  */
void generic_MTR_en();			//enable controller

/**
  * @brief  Check if the controller is enabled.
  * @note   Prerequisite condition enabled for >300us
  * @param  none
  * @retval true if the controller is currently enabled.
  */
char generic_MTR_is_en();		//return motor status


/**
  * @brief  Begin movement up
  * @note   Prerequisite condition enabled for >300us
  * @note   call this function continuously to ramp the speed up
  * @param  max duty cycle
  * @param 	ramp rate
  * @retval current MTR_DutyPercent
  */
uint16_t generic_MTR_move(uint16_t, uint16_t);			//engage up

/**
  * @brief  Begin movement up
  * @note   Prerequisite condition enabled for >300us
  * @note   call this function continuously to ramp the speed up
  * @param  max duty cycle
  * @param 	ramp rate
  * @retval current MTR_DutyPercent
  */
uint16_t generic_MTR_move_up(uint16_t, uint16_t);			//engage up

/**
  * @brief  Begin movement down
  * @note   Prerequisite condition enabled for >300us
  * @note   call this function continuously to ramp the duty cycle
  * @param  max duty cycle
  * @param 	ramp rate
  * @retval current MTR_DutyPercent
  */
uint16_t generic_MTR_move_down(uint16_t, uint16_t);		//engage down

/**
  * @brief  ramps down and stops the PWM output, then halts the motor
  * @note   motor is being powered
  * @param  none
  * @retval 0 if motor was not active, 1 is disabled.
  */
uint16_t generic_MTR_stop_movement();	//end move


/**
  * @brief  enters the idle state
  * @note   motor is being powered
  * @param  none
  * @retval none
  */
void generic_MTR_BRK();

/**
  * @brief  get the frequency / period of the pwm drive output
  * @note   gets the Autoreload, not the prescale
  * @param  none
  * @retval in switching Frequency in hertz.
  */
uint32_t generic_MTR_get_freq();


/**
  * @brief  select the frequency / period of the pwm drive output
  * @note   sets the Autoreload, not the prescale
  * @param  frequency in terms of ARR
  * @retval none.
  */
void generic_MTR_adj_freq(uint16_t);		//PWM period

/**
  * @brief  select the duty cycle
  * @param  duty cycle percent
  * @param	Channel TIM Channel to be enabled
  *          This parameter can be one of the following values:
  *            @arg TIM_CHANNEL_1: TIM Channel 1 selected
  *            @arg TIM_CHANNEL_2: TIM Channel 2 selected
  *            @arg TIM_CHANNEL_3: TIM Channel 3 selected
  *            @arg TIM_CHANNEL_4: TIM Channel 4 selected
  * @retval none
  */
void generic_MTR_adj_dCycle(uint16_t, uint32_t Channel);		//duty cycle

/**
  * @brief  get the deadt-time resolution in nano-seconds
  * @note   Function of TIM CLK rate, not ARR or switching frequency.
  * @param  none
  * @retval the number of ns incremented at each step
  */
uint16_t generic_MTR_get_dInc();


/**
  * @brief  set the deadt-time in nano-seconds
  * @note   Function of TIM CLK rate, not ARR or switching frequency.
  * @param  nano-seconds of dead-time
  * @retval none.
  */
void generic_MTR_adj_dTime(uint16_t);

/**
  * @brief  get the deadt-time in nano-seconds
  * @note   Function of TIM CLK rate, not ARR or switching frequency.
  * @param  none
  * @retval nano-seconds of dead-time.
  */
uint16_t generic_MTR_get_dTime();


/**
  * @brief  turn the clutch on (float the motor)
  * @retval char of the fault present. 0 if no fault is detected.
  */
char get_MTR_fault();

/**
  * @brief  turn the clutch on (float the motor)
  * @retval none
  */
void clutch_enable();

/**
  * @brief  turn the clutch off (motor drives)
  * @retval none
  */
void clutch_disable();


/**
  * @brief  turn the brake on (stop the motor)
  * @retval none
  */
void brake_enable();


/**
  * @brief  turn the brake off (let motor spin)
  * @retval none
  */
void brake_disable();


#endif /* INC_GENERIC_MTR_H_ */
