/*
 * SITL: host RAM backing for the fake STM32F30x peripheral registers, and
 * no-op implementations of the few StdPeriph/CMSIS calls made by firmware
 * code that is compiled unmodified (LED/GPIO setup, clock gating).
 *
 * These calls configure clocks/pins on the real MCU. On the host there is
 * nothing to configure; GPIO output state is kept in the fake registers so it
 * can be inspected (e.g. LED state).
 */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "sitl_stm32.h"

GPIO_TypeDef sitl_GPIOA, sitl_GPIOB, sitl_GPIOC, sitl_GPIOD, sitl_GPIOE, sitl_GPIOF;
TIM_TypeDef sitl_TIM[18];
USART_TypeDef sitl_USART[6];
SPI_TypeDef sitl_SPI[4];
I2C_TypeDef sitl_I2C[3];
DMA_Channel_TypeDef sitl_DMA_CH[16];
DMA_TypeDef sitl_DMA1, sitl_DMA2;
ADC_TypeDef sitl_ADC[5];
EXTI_TypeDef sitl_EXTI;
RCC_TypeDef sitl_RCC;
FLASH_TypeDef sitl_FLASH;
SysTick_Type sitl_SysTick;
SCB_Type sitl_SCB;
DWT_Type sitl_DWT;
CoreDebug_Type sitl_CoreDebug;

uint32_t SystemCoreClock = 72000000;

void RCC_GetClocksFreq(RCC_ClocksTypeDef *c) {
  c->SYSCLK_Frequency = 72000000;
  c->HCLK_Frequency   = 72000000;
  c->PCLK1_Frequency  = 36000000;
  c->PCLK2_Frequency  = 72000000;
}
void RCC_ClearFlag(void) {}
void RCC_AHBPeriphClockCmd(uint32_t p, FunctionalState s) { (void)p; (void)s; }
void RCC_APB1PeriphClockCmd(uint32_t p, FunctionalState s) { (void)p; (void)s; }
void RCC_APB2PeriphClockCmd(uint32_t p, FunctionalState s) { (void)p; (void)s; }

void GPIO_Init(GPIO_TypeDef *g, GPIO_InitTypeDef *init) { (void)g; (void)init; }
void GPIO_StructInit(GPIO_InitTypeDef *init) { memset(init, 0, sizeof(*init)); }
void GPIO_PinAFConfig(GPIO_TypeDef *g, uint16_t src, uint8_t af) { (void)g; (void)src; (void)af; }
void GPIO_SetBits(GPIO_TypeDef *g, uint16_t pin) { g->ODR |= pin; }
void GPIO_ResetBits(GPIO_TypeDef *g, uint16_t pin) { g->ODR &= (uint16_t)~pin; }
void GPIO_WriteBit(GPIO_TypeDef *g, uint16_t pin, BitAction v) {
  if (v) g->ODR |= pin; else g->ODR &= (uint16_t)~pin;
}
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *g, uint16_t pin) { return (g->IDR & pin) ? 1 : 0; }
uint8_t GPIO_ReadOutputDataBit(GPIO_TypeDef *g, uint16_t pin) { return (g->ODR & pin) ? 1 : 0; }

void NVIC_SystemReset(void) {
  fprintf(stderr, "[magis_sitl] NVIC_SystemReset() called by firmware; exiting\n");
  exit(3);
}
