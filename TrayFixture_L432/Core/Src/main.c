/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include <stm32l4xx_ll_adc.h>
#include <stm32l4xx_ll_tim.h>

#include <fonts.h>
#include <ssd1306.h>
#include <stdlib.h>
#include <stdio.h>

#include "generic_MTR.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define _DISPLAY_REFRESH_LIMIT_MS	(100)		//100 ms
#define _ADC_POLLING_TIMEOUT_MS		(10)		//10 ms
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim2;

/* USER CODE BEGIN PV */

uint8_t hal_is_good;
//Time
uint32_t last_disp_tick, disp_latency;

#define adcMaxNumLoopCount (8)

struct{

	struct RawValues{

		uint16_t ch6[adcMaxNumLoopCount];			//Speed
		uint16_t ch8[adcMaxNumLoopCount];			//time-out_period
		uint16_t ch9[adcMaxNumLoopCount];			//CurrentMin	- panel
		uint16_t ch10[adcMaxNumLoopCount];			//ChargeCurrent	- panel
		uint16_t ch11[adcMaxNumLoopCount];			//Tray Current

		uint16_t ch12[adcMaxNumLoopCount], ch16[adcMaxNumLoopCount];		//Panel Long/Cross Outputs

	}adc_raw;

	struct AverageValues{
		uint16_t ch6;			//Speed
		uint16_t ch8;			//time-out_period
		uint16_t ch9;			//CurrentMin	- panel
		uint16_t ch10;			//ChargeCurrent	- panel
		uint16_t ch11;			//Tray Current

		uint16_t ch12, ch16;		//Panel Long/Cross Outputs
	}avgs;

	struct HistoricalAverageValues{
		uint16_t ch6;			//Speed
		uint16_t ch8;			//time-out_period
		uint16_t ch9;			//CurrentMin	- panel
		uint16_t ch10;			//ChargeCurrent	- panel
		uint16_t ch11;			//Tray Current

		uint16_t ch12, ch16;		//Panel Long/Cross Outputs
	}previousAvgs;


	struct deltaValues{
		uint16_t ch6;			//Speed
		uint16_t ch8;			//time-out_period
		uint16_t ch9;			//CurrentMin	- panel
		uint16_t ch10;			//ChargeCurrent	- panel
		uint16_t ch11;			//Tray Current

		uint16_t ch12, ch16;		//Panel Long/Cross Outputs
	}slopes;

	uint8_t adcAvgLoopCount;
	uint16_t vrefPosVoltage;
	uint16_t refIntConversionValue;

	uint16_t tempVoltageHolder;

} adcData;


//temporary unit change from voltage
uint16_t tempMeasCurrent;
float tempMeasTime;

#define ADC_SLOPE_LIMIT (1)			/* greater/less than  not equal*/

//Motor outputs
#define dutyReturnPropagationDelay (20)
uint8_t  dutyReturnPropagationCount = 0;
uint16_t dutyCycleReturn[dutyReturnPropagationDelay];
uint16_t dutyCycleTarget = 20;
uint8_t mtrRampRate = 15;
uint8_t mtrShouldRun = 0;


uint8_t somethingBroke = 0;		//DO NOT ALLOW TO START AGAIN W/O RESET

struct{
	uint8_t panelPower;
	uint8_t trayPower;
	uint8_t trayCross;
	uint8_t trayLong;
	uint8_t trayPresence;
}whatBroke;


//Timer Inputs
#define __TIM2_CLK_RATE		(80000000)	//80MHz input
uint32_t presencePulseTime;
uint32_t presencePeriodTime;
float f_presencePulseTime;
float f_presencePeriodTime;
float f_timeSinceLastpresence;


static char str_buffer[24];

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void PeriphCommonClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM2_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* Configure the peripherals common clocks */
  PeriphCommonClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  MX_I2C1_Init();
  MX_TIM1_Init();
  MX_TIM2_Init();
  /* USER CODE BEGIN 2 */

	if (!SSD1306_Init_I2C(&hi2c1)) {
		Error_Handler();
	}

	SSD1306_GotoXY(5, 0); // goto 10, 10
	SSD1306_Puts("Tray Fix", &Font_7x10, 1);
  	SSD1306_UpdateScreen();
  	HAL_Delay(200);


  	hal_is_good = HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);

  	//start conversion for refInt
  	LL_ADC_Enable(hadc1.Instance);
  	HAL_Delay(1);
  	LL_ADC_INJ_StartConversion(hadc1.Instance);
  	//wait for conversion to complete
  	do{
  		HAL_Delay(1);
  	} while( (LL_ADC_IsActiveFlag_JEOC(hadc1.Instance) == 0UL) && (LL_ADC_IsActiveFlag_JEOS(hadc1.Instance) == 0UL));


	//get vref ADC conversion
	adcData.refIntConversionValue = HAL_ADCEx_InjectedGetValue(&hadc1, LL_ADC_INJ_RANK_1);
	//  	adcData.refIntConversionValue = LL_ADC_INJ_ReadConversionData12(hadc1.Instance, LL_ADC_INJ_RANK_1);		//but not - check register read

	//calc voltage at VDDA / REF+
	adcData.vrefPosVoltage = __LL_ADC_CALC_VREFANALOG_VOLTAGE(adcData.refIntConversionValue, LL_ADC_RESOLUTION_12B);

	SSD1306_GotoXY(5, 12); // goto 10, 10
	if (hal_is_good == HAL_OK)
		SSD1306_Puts("ADC done", &Font_7x10, 1); // print OK
	else
		SSD1306_Puts("ADC cal F", &Font_7x10, 1); // print fail

	SSD1306_GotoXY(05, 24); // goto 10, 10
	SSD1306_Puts("VREF+ = ", &Font_7x10, 1);

	snprintf(str_buffer, 8, "%4umV", adcData.vrefPosVoltage);
	SSD1306_Puts(str_buffer, &Font_7x10, 1);

	SSD1306_UpdateScreen();
	HAL_Delay(1000);


  	//START REGULAR CONVERSIONS
	LL_ADC_REG_StartConversion(hadc1.Instance);
	__HAL_TIM_ENABLE(&htim2);		//Aloow counting
	LL_TIM_CC_EnableChannel(htim2.Instance, LL_TIM_CHANNEL_CH1);
	LL_TIM_CC_EnableChannel(htim2.Instance, LL_TIM_CHANNEL_CH2);	//enable capture


 	SSD1306_Fill(SSD1306_COLOUR_BLACK);
 	SSD1306_UpdateScreen();
 	whatBroke.panelPower = 0;
 	whatBroke.trayCross = 0;
 	whatBroke.trayLong = 0;
 	whatBroke.trayPower = 0;
	whatBroke.trayPresence = 0;

  	last_disp_tick = HAL_GetTick();

  	HAL_Delay(50);

  	generic_MTR_adj_freq(1000);	//
  	generic_MTR_adj_dTime(0x90);	// → BDTR from 80MHz clock


  	for (uint8_t initializing_loop_cnt = 0; initializing_loop_cnt < (adcData.adcAvgLoopCount + 10); initializing_loop_cnt++){
  		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch6[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//target speed

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch8[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//period limit

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch9[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//minPanelCurrent

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch10[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//nowPanelCurrent

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch11[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//TrayCurrent

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch12[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//outputLong

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch16[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//outputCross


		adcData.adcAvgLoopCount++;
		if (adcData.adcAvgLoopCount > (adcMaxNumLoopCount-1) )		//index from 0 - 4, size 5
			adcData.adcAvgLoopCount = 0;



		{ //ADC averaging and slopes

			adcData.previousAvgs.ch6 = adcData.avgs.ch6;
			adcData.previousAvgs.ch8 = adcData.avgs.ch8;
			adcData.previousAvgs.ch9 = adcData.avgs.ch9;
			adcData.previousAvgs.ch10 = adcData.avgs.ch10;
			adcData.previousAvgs.ch11 = adcData.avgs.ch11;
			adcData.previousAvgs.ch12 = adcData.avgs.ch12;
			adcData.previousAvgs.ch16 = adcData.avgs.ch16;

			adcData.avgs.ch6 = 0;
			adcData.avgs.ch8 = 0;
			adcData.avgs.ch9 = 0;
			adcData.avgs.ch10 = 0;
			adcData.avgs.ch11 = 0;
			adcData.avgs.ch12 = 0;
			adcData.avgs.ch16 = 0;

			for (uint8_t idx = 0; idx<5; idx++){

				adcData.avgs.ch6 += adcData.adc_raw.ch6[idx];
				adcData.avgs.ch8 += adcData.adc_raw.ch8[idx];
				adcData.avgs.ch9 += adcData.adc_raw.ch9[idx];
				adcData.avgs.ch10 += adcData.adc_raw.ch10[idx];
				adcData.avgs.ch11 += adcData.adc_raw.ch11[idx];
				adcData.avgs.ch12 += adcData.adc_raw.ch12[idx];
				adcData.avgs.ch16 += adcData.adc_raw.ch16[idx];

			}

			adcData.avgs.ch6 /= 5;
			adcData.avgs.ch8 /= 5;
			adcData.avgs.ch9 /= 5;
			adcData.avgs.ch10 /= 5;
			adcData.avgs.ch11 /= 5;
			adcData.avgs.ch12 /= 5;
			adcData.avgs.ch16 /= 5;


			adcData.slopes.ch6 = adcData.avgs.ch6 - adcData.previousAvgs.ch6;
			adcData.slopes.ch9 = adcData.avgs.ch8 - adcData.previousAvgs.ch8;
			adcData.slopes.ch9 = adcData.avgs.ch9 - adcData.previousAvgs.ch9;
			adcData.slopes.ch10 = adcData.avgs.ch10 - adcData.previousAvgs.ch10;
			adcData.slopes.ch11 = adcData.avgs.ch11 - adcData.previousAvgs.ch11;
			adcData.slopes.ch12 = adcData.avgs.ch12 - adcData.previousAvgs.ch12;
			adcData.slopes.ch16 = adcData.avgs.ch16 - adcData.previousAvgs.ch16;


		}	//ADC averaging and slopes

		SSD1306_GotoXY(70,22); // goto 0, 00
		snprintf(str_buffer, 10, ">:%4umA", adcData.avgs.ch9/4);
		SSD1306_Puts(str_buffer, &Font_7x10, 1);



		SSD1306_GotoXY(00,22); // goto 0, 00
		SSD1306_Puts("Ip=", &Font_7x10, 1);	//panel current
//		tempMeasCurrent = adcData.avgs.ch10 * adcData.vrefPosVoltage / 12288;	// (ADC * 3300) / (4069 * g=100 * R) for R = 030mΩ
		tempMeasCurrent = adcData.avgs.ch10 * adcData.vrefPosVoltage / 10000;	// (ADC * 3300) / (4069 * g=100 * R) for R = 024mΩ
//		tempMeasCurrent = adcData.avgs.ch10 * adcData.vrefPosVoltage /  8192;	// (ADC * 3300) / (4069 * g=100 * R) for R = 020mΩ
//		tempMeasCurrent = adcData.avgs.ch10 * adcData.vrefPosVoltage / 6144;	// (ADC * 3300) / (4069 * g=100 * R) for R = 015mΩ
		//fuse data sheet lists 13mΩ as max for In (which should not be approached)
		//fuse data sheet lists 31mΩ as nominal cold
		snprintf(str_buffer, 8, "%4umA", tempMeasCurrent);
		SSD1306_Puts(str_buffer, &Font_7x10, 1);


		SSD1306_GotoXY(00,33); // goto 0, 00
		SSD1306_Puts("It=", &Font_7x10, 1);	//tray current		//software defined min
		tempMeasCurrent = adcData.avgs.ch11 * adcData.vrefPosVoltage / 208896;	// (ADC * 3300) / (4069 * g=100 * R)
		snprintf(str_buffer, 8, "%4.1fmA", (adcData.avgs.ch11 * adcData.vrefPosVoltage / 208896.0));
		SSD1306_Puts(str_buffer, &Font_7x10, 1);


		SSD1306_GotoXY(00,43); // goto 0, 00
		SSD1306_Puts("Long:", &Font_7x10, 1);
		adcData.tempVoltageHolder = __LL_ADC_CALC_DATA_TO_VOLTAGE(adcData.vrefPosVoltage, adcData.avgs.ch12, LL_ADC_RESOLUTION_12B);
		snprintf(str_buffer, 8, "%4umV", adcData.tempVoltageHolder);
		SSD1306_Puts(str_buffer, &Font_7x10, 1);
		snprintf(str_buffer, 8, " >1.0V");
		SSD1306_Puts(str_buffer, &Font_7x10, 1);

		SSD1306_GotoXY(00,53); // goto 0, 00
		SSD1306_Puts("crss:", &Font_7x10, 1);
		adcData.tempVoltageHolder = __LL_ADC_CALC_DATA_TO_VOLTAGE(adcData.vrefPosVoltage, adcData.avgs.ch16, LL_ADC_RESOLUTION_12B);
		snprintf(str_buffer, 8, "%4umV", adcData.tempVoltageHolder);
		SSD1306_Puts(str_buffer, &Font_7x10, 1);
		snprintf(str_buffer, 8, " >1.0V");
		SSD1306_Puts(str_buffer, &Font_7x10, 1);

		SSD1306_UpdateScreen();
		disp_latency = HAL_GetTick() - last_disp_tick;
		last_disp_tick = HAL_GetTick();

  	} //end init for loop



  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch6[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//target speed

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch8[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//period limit

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch9[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//minPanelCurrent

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch10[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//nowPanelCurrent

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch11[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//TrayCurrent

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch12[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//outputLong

		HAL_ADC_PollForConversion(&hadc1, _ADC_POLLING_TIMEOUT_MS);		//10 ms timeout
		adcData.adc_raw.ch16[adcData.adcAvgLoopCount] = HAL_ADC_GetValue(&hadc1);				//outputCross


		adcData.adcAvgLoopCount++;
		if (adcData.adcAvgLoopCount > (adcMaxNumLoopCount-1) )		//index from 0 - 4, size 5
			adcData.adcAvgLoopCount = 0;



		{ //ADC averaging and slopes

			adcData.previousAvgs.ch6 = adcData.avgs.ch6;
			adcData.previousAvgs.ch8 = adcData.avgs.ch8;
			adcData.previousAvgs.ch9 = adcData.avgs.ch9;
			adcData.previousAvgs.ch10 = adcData.avgs.ch10;
			adcData.previousAvgs.ch11 = adcData.avgs.ch11;
			adcData.previousAvgs.ch12 = adcData.avgs.ch12;
			adcData.previousAvgs.ch16 = adcData.avgs.ch16;

			adcData.avgs.ch6 = 0;
			adcData.avgs.ch8 = 0;
			adcData.avgs.ch9 = 0;
			adcData.avgs.ch10 = 0;
			adcData.avgs.ch11 = 0;
			adcData.avgs.ch12 = 0;
			adcData.avgs.ch16 = 0;

			for (uint8_t idx = 0; idx<5; idx++){

				adcData.avgs.ch6 += adcData.adc_raw.ch6[idx];
				adcData.avgs.ch8 += adcData.adc_raw.ch8[idx];
				adcData.avgs.ch9 += adcData.adc_raw.ch9[idx];
				adcData.avgs.ch10 += adcData.adc_raw.ch10[idx];
				adcData.avgs.ch11 += adcData.adc_raw.ch11[idx];
				adcData.avgs.ch12 += adcData.adc_raw.ch12[idx];
				adcData.avgs.ch16 += adcData.adc_raw.ch16[idx];

			}

			adcData.avgs.ch6 /= 5;
			adcData.avgs.ch8 /= 5;
			adcData.avgs.ch9 /= 5;
			adcData.avgs.ch10 /= 5;
			adcData.avgs.ch11 /= 5;
			adcData.avgs.ch12 /= 5;
			adcData.avgs.ch16 /= 5;


			adcData.slopes.ch6 = adcData.avgs.ch6 - adcData.previousAvgs.ch6;
			adcData.slopes.ch9 = adcData.avgs.ch8 - adcData.previousAvgs.ch8;
			adcData.slopes.ch9 = adcData.avgs.ch9 - adcData.previousAvgs.ch9;
			adcData.slopes.ch10 = adcData.avgs.ch10 - adcData.previousAvgs.ch10;
			adcData.slopes.ch11 = adcData.avgs.ch11 - adcData.previousAvgs.ch11;
			adcData.slopes.ch12 = adcData.avgs.ch12 - adcData.previousAvgs.ch12;
			adcData.slopes.ch16 = adcData.avgs.ch16 - adcData.previousAvgs.ch16;


		}	//ADC averaging and slopes

		//===== ===== ===== ===== ===== ===== =====
		//
		//		ADC values → meaningful numbers
		//		Displaying that data
		//		Should Motor Spin?
		//
		//===== ===== ===== ===== ===== =====

//		adcData.tempVoltageHolder = __LL_ADC_CALC_DATA_TO_VOLTAGE(adcData.vrefPosVoltage, adcData.avgs.ch6, LL_ADC_RESOLUTION_12B);


//		SSD1306_GotoXY(0,0); // goto 0, 00			//reminder for what's above on screen
//		SSD1306_Puts("SPIN: ", &Font_7x10, 1);

		SSD1306_GotoXY(0,0); // goto 0, 00
		SSD1306_Puts("SPIN:", &Font_7x10, 1);


		//if button (AND BELOW) then motor can go, else off

		//pb5 button for run
		//read motor Enable input
		mtrShouldRun = HAL_GPIO_ReadPin(GPIOB, mtrEnableInput_Pin);		//initial set of motorRun, must be high to enable motor.


		//IF TIM period < tempMeasTime (see below) then stop?
		//scale with dutyCycleReturn (out of 1000), if MTR is en, > 200?

		//IF CAPTURED?
		presencePulseTime = LL_TIM_IC_GetCaptureCH2(htim2.Instance);
		presencePeriodTime = LL_TIM_IC_GetCaptureCH1(htim2.Instance);

		f_presencePulseTime  = presencePulseTime  * LL_TIM_GetPrescaler(htim2.Instance) / (float)__TIM2_CLK_RATE;		//IN SECONDS
		f_presencePeriodTime = presencePeriodTime * LL_TIM_GetPrescaler(htim2.Instance) / (float)__TIM2_CLK_RATE;		//IN SECONDS
		f_timeSinceLastpresence = LL_TIM_GetCounter(htim2.Instance) * LL_TIM_GetPrescaler(htim2.Instance) / (float)__TIM2_CLK_RATE;


		SSD1306_GotoXY(00,10); // goto 0, 10
		if (whatBroke.trayPresence > 0)		//highlight the error
			SSD1306_Puts("T:", &Font_7x10, SSD1306_COLOUR_BLACK);	//period rate
		else
			SSD1306_Puts("T:", &Font_7x10, SSD1306_COLOUR_WHITE);	//period rate

		snprintf(str_buffer, 8, "+%1.2fs ", f_presencePulseTime);	//TIM2_CCR2 = pulse
		SSD1306_Puts(str_buffer, &Font_7x10, 1);
		SSD1306_GotoXY(75,10); // goto 75,10
		snprintf(str_buffer, 8, "t%2.1fs ", f_presencePeriodTime);	//TIM2_CCR1 = period
		SSD1306_Puts(str_buffer, &Font_7x10, 1);

		SSD1306_GotoXY(79,00); // goto 0, 00
		SSD1306_Puts("t<", &Font_7x10, 1);	//period max for rate
		tempMeasTime = 3.0 + (adcData.avgs.ch8 / 400.0);		// ~ 2 - 12.2s

		if (mtrShouldRun && (dutyCycleReturn[dutyReturnPropagationCount] > 100))
			tempMeasTime = tempMeasTime * 1200 / (float)dutyCycleReturn[dutyReturnPropagationCount];	 //scale for motor speed, up to 6x?

		snprintf(str_buffer, 8, "%2.1fs", tempMeasTime);	//let the ADC stand in for ms?
		SSD1306_Puts(str_buffer, &Font_7x10, 1);

		//adcData.avgs.ch9 * TIM2 clk = ms

		if (mtrShouldRun && (dutyCycleReturn[dutyReturnPropagationCount] > 205)){	//should run and has had time to start
			if (f_timeSinceLastpresence > tempMeasTime ){	//set previously
				mtrShouldRun = 0;	//sets timeout period
				if (somethingBroke<250){
					somethingBroke++;
					whatBroke.trayPresence++;
				}
			}
		}
		else if (!mtrShouldRun && (dutyCycleReturn[dutyReturnPropagationCount] <= 210)){
			LL_TIM_SetCounter(htim2.Instance, 0);	 //keep counter in reset until at speed
		}






		SSD1306_GotoXY(70,22); // goto 0, 00
		snprintf(str_buffer, 10, ">:%4umA", adcData.avgs.ch9/4);
		SSD1306_Puts(str_buffer, &Font_7x10, 1);



		SSD1306_GotoXY(00,22); // goto 0, 00
		if (whatBroke.panelPower > 0)	//highlight the error
			SSD1306_Puts("Ip=", &Font_7x10, SSD1306_COLOUR_BLACK);	//panel current
		else
			SSD1306_Puts("Ip=", &Font_7x10, SSD1306_COLOUR_WHITE);	//panel current

		//tempMeasCurrent = adcData.avgs.ch10 * adcData.vrefPosVoltage / 12288;	// (ADC * 3300) / (4069 * g=100 * R) for R = 030mΩ
		tempMeasCurrent = adcData.avgs.ch10 * adcData.vrefPosVoltage / 10000;	// (ADC * 3300) / (4069 * g=100 * R) for R = 024mΩ
//		tempMeasCurrent = adcData.avgs.ch10 * adcData.vrefPosVoltage /  8192;	// (ADC * 3300) / (4069 * g=100 * R) for R = 020mΩ
		//tempMeasCurrent = adcData.avgs.ch10 * adcData.vrefPosVoltage / 6144;	// (ADC * 3300) / (4069 * g=100 * R) for R = 015mΩ
		//fuse data sheet lists 13mΩ as max for In (which should not be approached)
		//fuse data sheet lists 31mΩ as nominal cold

		if (mtrShouldRun && (tempMeasCurrent < (adcData.avgs.ch9/4))){
			mtrShouldRun = 0;		//if panel current below set limit
			if (somethingBroke<250){
				somethingBroke++;
				whatBroke.panelPower++;
			}
		}
		snprintf(str_buffer, 8, "%4umA", tempMeasCurrent);
		SSD1306_Puts(str_buffer, &Font_7x10, 1);





		SSD1306_GotoXY(00,33); // goto 0, 00
		if (whatBroke.trayPower > 0)		//highlight the error
			SSD1306_Puts("crss:", &Font_7x10, SSD1306_COLOUR_BLACK);
		else
			SSD1306_Puts("It=", &Font_7x10, SSD1306_COLOUR_WHITE);	//tray current		//software defined min
		tempMeasCurrent = adcData.avgs.ch11 * adcData.vrefPosVoltage / 208896;	// (ADC * 3300) / (4069 * g=100 * R)
		if (mtrShouldRun && (tempMeasCurrent < 5.0)){	// 5 mA
			mtrShouldRun = 0;	//if tray is using less than 5.0 mA
			if (somethingBroke<250){
				somethingBroke++;
				whatBroke.trayPower++;
			}
		}
		snprintf(str_buffer, 8, "%4.1fmA", (adcData.avgs.ch11 * adcData.vrefPosVoltage / 208896.0));
		SSD1306_Puts(str_buffer, &Font_7x10, 1);
		SSD1306_GotoXY(70,33); // goto 0, 00
		snprintf(str_buffer, 10, ">: 5.0mA");
		SSD1306_Puts(str_buffer, &Font_7x10, 1);


		SSD1306_GotoXY(00,43); // goto 0, 00
		if (whatBroke.trayLong > 0)		//highlight the error
			SSD1306_Puts("crss:", &Font_7x10, SSD1306_COLOUR_BLACK);
		else
			SSD1306_Puts("Long:", &Font_7x10, SSD1306_COLOUR_WHITE);
		adcData.tempVoltageHolder = __LL_ADC_CALC_DATA_TO_VOLTAGE(adcData.vrefPosVoltage, adcData.avgs.ch12, LL_ADC_RESOLUTION_12B);
		snprintf(str_buffer, 8, "%4umV", adcData.tempVoltageHolder);
		SSD1306_Puts(str_buffer, &Font_7x10, 1);
		snprintf(str_buffer, 8, " >1.0V");
		SSD1306_Puts(str_buffer, &Font_7x10, 1);
		if (mtrShouldRun && (adcData.tempVoltageHolder < 1000)){
			mtrShouldRun = 0;	//if the long output drops
			if (somethingBroke<250){
				somethingBroke++;
				whatBroke.trayLong++;
			}
		}




		SSD1306_GotoXY(00,53); // goto 0, 00
		if (whatBroke.trayCross > 0)		//highlight the error
			SSD1306_Puts("crss:", &Font_7x10, SSD1306_COLOUR_BLACK);
		else
			SSD1306_Puts("crss:", &Font_7x10, SSD1306_COLOUR_WHITE);
		adcData.tempVoltageHolder = __LL_ADC_CALC_DATA_TO_VOLTAGE(adcData.vrefPosVoltage, adcData.avgs.ch16, LL_ADC_RESOLUTION_12B);
		snprintf(str_buffer, 8, "%4umV", adcData.tempVoltageHolder);
		SSD1306_Puts(str_buffer, &Font_7x10, 1);
		snprintf(str_buffer, 8, " >1.0V");
		SSD1306_Puts(str_buffer, &Font_7x10, 1);

		if (mtrShouldRun && (adcData.tempVoltageHolder < 1000)){
			mtrShouldRun = 0;	//if the cross output drops
			if (somethingBroke<250){
				somethingBroke++;
				whatBroke.trayCross++;
			}
		}

		//===== ===== ===== ===== ===== =====
		//
		//		Read GPIO/TIM2 inputs
		//		Do GPIO outputs
		//		Should Motor Spin?
		//
		//===== ===== ===== ===== ===== =====


		//if presence do beep, and do LED blink



		//if no presence for too long
//		mtrShouldRun = 0;




		//===== ===== ===== ===== ===== =====
		//
		//		Do motor actions per above
		//
		//===== ===== ===== ===== ===== =====


		//single control phase means only one direction of spin
		//if button and no other failures


		SSD1306_GotoXY(35,00); // goto 0, 00
		if (mtrShouldRun && (somethingBroke < 10))
		{
			if(generic_MTR_is_en() == 0)
				generic_MTR_en();


			if (adcData.avgs.ch6 > 3500){
				dutyCycleReturn[dutyReturnPropagationCount] = generic_MTR_move(adcData.avgs.ch6/4, mtrRampRate);
				SSD1306_Puts("xFAST", &Font_7x10, 1);
			}
			else if (adcData.avgs.ch6 > 3000){
				dutyCycleReturn[dutyReturnPropagationCount] = generic_MTR_move(adcData.avgs.ch6/4, mtrRampRate);
				SSD1306_Puts(" FAST", &Font_7x10, 1);
			}
			else if (adcData.avgs.ch6 > 2500) {
				dutyCycleReturn[dutyReturnPropagationCount] = generic_MTR_move(adcData.avgs.ch6/4, mtrRampRate);
				SSD1306_Puts(" MED ", &Font_7x10, 1);
			}
			else if (adcData.avgs.ch6 > 1500) {
				dutyCycleReturn[dutyReturnPropagationCount] = generic_MTR_move(adcData.avgs.ch6/4, mtrRampRate);
				SSD1306_Puts(" SLOW", &Font_7x10, 1);
			}
			else if (adcData.avgs.ch6 > 200) {
				dutyCycleReturn[dutyReturnPropagationCount] = generic_MTR_move(adcData.avgs.ch6/4, mtrRampRate);
				SSD1306_Puts("xSLOW", &Font_7x10, 1);
			}
			else {
				dutyCycleTarget = 0;
				if (somethingBroke){
					SSD1306_GotoXY(0,0); // goto 0, 00		//erase "spin"
					snprintf(str_buffer, 12, "BRK: %*u   ", 3, somethingBroke);
					SSD1306_Puts(str_buffer, &Font_7x10, 1);
				}
				else
					SSD1306_Puts(" STOP ", &Font_7x10, 1);

				generic_MTR_stop_movement();
				for (uint8_t temp_cnt = 0; temp_cnt < dutyReturnPropagationDelay; temp_cnt++){
					dutyCycleReturn[temp_cnt] = 0;
				}
			}

		}
		else{
			dutyCycleTarget = 0;
			if (somethingBroke){
				SSD1306_GotoXY(0,0); // goto 0, 00		//erase "spin"
				snprintf(str_buffer, 18, "BROKE:  %*u", 3, somethingBroke);
				SSD1306_Puts(str_buffer, &Font_7x10, 1);
			}
			else
				SSD1306_Puts(" STOP ", &Font_7x10, 1);
			generic_MTR_stop_movement();
			for (uint8_t temp_cnt = 0; temp_cnt < dutyReturnPropagationDelay; temp_cnt++){
				dutyCycleReturn[temp_cnt] = 0;
			}

			if( generic_MTR_is_en() == 1)	//if motor enabled it may be turned off
					generic_MTR_en();	//turn off
		}


		dutyReturnPropagationCount++;		//incrementing list
		if (dutyReturnPropagationCount >= dutyReturnPropagationDelay)
			dutyReturnPropagationCount = 0;
		//reads at cnt, then writes at cnt, then inc. will not read what was written till n loops pass.



		SSD1306_UpdateScreen();
		disp_latency = HAL_GetTick() - last_disp_tick;
		last_disp_tick = HAL_GetTick();





    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
  }
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  LL_FLASH_SetLatency(LL_FLASH_LATENCY_4);
  while(LL_FLASH_GetLatency()!= LL_FLASH_LATENCY_4)
  {
  }
  LL_PWR_SetRegulVoltageScaling(LL_PWR_REGU_VOLTAGE_SCALE1);
  while (LL_PWR_IsActiveFlag_VOS() != 0)
  {
  }
  LL_RCC_HSI_Enable();

   /* Wait till HSI is ready */
  while(LL_RCC_HSI_IsReady() != 1)
  {

  }
  LL_RCC_HSI_SetCalibTrimming(16);
  LL_RCC_PLL_ConfigDomain_SYS(LL_RCC_PLLSOURCE_HSI, LL_RCC_PLLM_DIV_1, 10, LL_RCC_PLLR_DIV_2);
  LL_RCC_PLL_EnableDomain_SYS();
  LL_RCC_PLL_Enable();

   /* Wait till PLL is ready */
  while(LL_RCC_PLL_IsReady() != 1)
  {

  }
  LL_RCC_SetSysClkSource(LL_RCC_SYS_CLKSOURCE_PLL);

   /* Wait till System clock is ready */
  while(LL_RCC_GetSysClkSource() != LL_RCC_SYS_CLKSOURCE_STATUS_PLL)
  {

  }
  LL_RCC_SetAHBPrescaler(LL_RCC_SYSCLK_DIV_1);
  LL_RCC_SetAPB1Prescaler(LL_RCC_APB1_DIV_1);
  LL_RCC_SetAPB2Prescaler(LL_RCC_APB2_DIV_1);
  LL_SetSystemCoreClock(80000000);

   /* Update the time base */
  if (HAL_InitTick (TICK_INT_PRIORITY) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief Peripherals Common Clock Configuration
  * @retval None
  */
void PeriphCommonClock_Config(void)
{
  LL_RCC_PLLSAI1_ConfigDomain_ADC(LL_RCC_PLLSOURCE_HSI, LL_RCC_PLLM_DIV_1, 10, LL_RCC_PLLSAI1R_DIV_2);
  LL_RCC_PLLSAI1_EnableDomain_ADC();
  LL_RCC_PLLSAI1_Enable();

   /* Wait till PLLSAI1 is ready */
  while(LL_RCC_PLLSAI1_IsReady() != 1)
  {

  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};
  ADC_InjectionConfTypeDef sConfigInjected = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Common config
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_ASYNC_DIV1;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_ENABLE;
  hadc1.Init.EOCSelection = ADC_EOC_SEQ_CONV;
  hadc1.Init.LowPowerAutoWait = ENABLE;
  hadc1.Init.ContinuousConvMode = ENABLE;
  hadc1.Init.NbrOfConversion = 7;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.OversamplingMode = DISABLE;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Disable Injected Queue
  */
  HAL_ADCEx_DisableInjectedQueue(&hadc1);

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_6;
  sConfig.Rank = ADC_REGULAR_RANK_1;
  sConfig.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;
  sConfig.SingleDiff = ADC_SINGLE_ENDED;
  sConfig.OffsetNumber = ADC_OFFSET_NONE;
  sConfig.Offset = 0;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_8;
  sConfig.Rank = ADC_REGULAR_RANK_2;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_9;
  sConfig.Rank = ADC_REGULAR_RANK_3;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_10;
  sConfig.Rank = ADC_REGULAR_RANK_4;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_11;
  sConfig.Rank = ADC_REGULAR_RANK_5;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_12;
  sConfig.Rank = ADC_REGULAR_RANK_6;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_16;
  sConfig.Rank = ADC_REGULAR_RANK_7;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Injected Channel
  */
  sConfigInjected.InjectedChannel = ADC_CHANNEL_VREFINT;
  sConfigInjected.InjectedRank = ADC_INJECTED_RANK_1;
  sConfigInjected.InjectedSamplingTime = ADC_SAMPLETIME_640CYCLES_5;
  sConfigInjected.InjectedSingleDiff = ADC_SINGLE_ENDED;
  sConfigInjected.InjectedOffsetNumber = ADC_OFFSET_NONE;
  sConfigInjected.InjectedOffset = 0;
  sConfigInjected.InjectedNbrOfConversion = 1;
  sConfigInjected.InjectedDiscontinuousConvMode = DISABLE;
  sConfigInjected.AutoInjectedConv = DISABLE;
  sConfigInjected.QueueInjectedContext = DISABLE;
  sConfigInjected.ExternalTrigInjecConv = ADC_INJECTED_SOFTWARE_START;
  sConfigInjected.ExternalTrigInjecConvEdge = ADC_EXTERNALTRIGINJECCONV_EDGE_NONE;
  sConfigInjected.InjecOversamplingMode = DISABLE;
  if (HAL_ADCEx_InjectedConfigChannel(&hadc1, &sConfigInjected) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10B0153D;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 2;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 1000;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterOutputTrigger2 = TIM_TRGO2_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 5;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.BreakFilter = 0;
  sBreakDeadTimeConfig.Break2State = TIM_BREAK2_DISABLE;
  sBreakDeadTimeConfig.Break2Polarity = TIM_BREAK2POLARITY_HIGH;
  sBreakDeadTimeConfig.Break2Filter = 0;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM2_Init(void)
{

  /* USER CODE BEGIN TIM2_Init 0 */

  /* USER CODE END TIM2_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_SlaveConfigTypeDef sSlaveConfig = {0};
  TIM_IC_InitTypeDef sConfigIC = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM2_Init 1 */

  /* USER CODE END TIM2_Init 1 */
  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 80;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = 4294967295;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV4;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_IC_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }
  sSlaveConfig.SlaveMode = TIM_SLAVEMODE_RESET;
  sSlaveConfig.InputTrigger = TIM_TS_TI1FP1;
  sSlaveConfig.TriggerPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sSlaveConfig.TriggerPrescaler = TIM_ICPSC_DIV1;
  sSlaveConfig.TriggerFilter = 0xf;
  if (HAL_TIM_SlaveConfigSynchro(&htim2, &sSlaveConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_FALLING;
  sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
  sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
  sConfigIC.ICFilter = 0xf;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigIC.ICPolarity = TIM_INPUTCHANNELPOLARITY_RISING;
  sConfigIC.ICSelection = TIM_ICSELECTION_INDIRECTTI;
  if (HAL_TIM_IC_ConfigChannel(&htim2, &sConfigIC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM2_Init 2 */

  /* USER CODE END TIM2_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE BEGIN MX_GPIO_Init_1 */
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(BuzzerEnable_GPIO_Port, BuzzerEnable_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin Output Level */
  HAL_GPIO_WritePin(LD3_GPIO_Port, LD3_Pin, GPIO_PIN_RESET);

  /*Configure GPIO pin : VCP_TX_Pin */
  GPIO_InitStruct.Pin = VCP_TX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
  HAL_GPIO_Init(VCP_TX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : BuzzerEnable_Pin */
  GPIO_InitStruct.Pin = BuzzerEnable_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(BuzzerEnable_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : VCP_RX_Pin */
  GPIO_InitStruct.Pin = VCP_RX_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
  GPIO_InitStruct.Alternate = GPIO_AF3_USART2;
  HAL_GPIO_Init(VCP_RX_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : LD3_Pin */
  GPIO_InitStruct.Pin = LD3_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LD3_GPIO_Port, &GPIO_InitStruct);

  /*Configure GPIO pin : mtrEnableInput_Pin */
  GPIO_InitStruct.Pin = mtrEnableInput_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  HAL_GPIO_Init(mtrEnableInput_GPIO_Port, &GPIO_InitStruct);

/* USER CODE BEGIN MX_GPIO_Init_2 */
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}

#ifdef  USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
