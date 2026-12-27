/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   Smart Street Light - CSE331L Group 8 (HAL version)
  ******************************************************************************
  */
/* USER CODE END Header */

#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32f1xx_hal.h"

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* Private defines -----------------------------------------------------------*/
#define LDR_Pin             GPIO_PIN_0      /* ADC1_IN0, LDR / 10k divider  */
#define LDR_GPIO_Port       GPIOA
#define LED1_Pin            GPIO_PIN_6      /* TIM3_CH1 PWM                 */
#define LED1_GPIO_Port      GPIOA
#define LED2_Pin            GPIO_PIN_7      /* TIM3_CH2 PWM                 */
#define LED2_GPIO_Port      GPIOA
#define LED3_Pin            GPIO_PIN_0      /* TIM3_CH3 PWM                 */
#define LED3_GPIO_Port      GPIOB
#define BUZZER_Pin          GPIO_PIN_1      /* TIM3_CH4, 1 kHz tone         */
#define BUZZER_GPIO_Port    GPIOB
#define OLED_SCL_Pin        GPIO_PIN_6      /* I2C1_SCL                     */
#define OLED_SCL_GPIO_Port  GPIOB
#define OLED_SDA_Pin        GPIO_PIN_7      /* I2C1_SDA                     */
#define OLED_SDA_GPIO_Port  GPIOB
#define HEARTBEAT_Pin       GPIO_PIN_13     /* on-board LED (active low)    */
#define HEARTBEAT_GPIO_Port GPIOC

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
