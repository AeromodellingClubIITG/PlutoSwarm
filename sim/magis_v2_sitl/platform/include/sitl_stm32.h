/*
 * SITL host shim for the STM32F30x CMSIS / StdPeriph headers.
 *
 * The Magis V2 firmware includes "stm32f30x_conf.h", "stm32f30x_rcc.h",
 * "stm32f30x_gpio.h" and "core_cm4.h" through platform.h. On the host those
 * names resolve to this file, which defines the same types as plain memory.
 * Peripheral "registers" are ordinary RAM so that inline register accesses in
 * firmware headers (e.g. digitalHi() for LEDs) are harmless and observable.
 *
 * Nothing here implements peripheral behaviour; the SITL drivers in
 * platform/src replace the firmware's hardware drivers at their C API.
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

#define __IO volatile
#define __I  volatile const
#define __O  volatile
#define __ASM __asm
#define __INLINE inline
#define __STATIC_INLINE static inline

typedef enum { RESET = 0, SET = !RESET } FlagStatus, ITStatus;
typedef enum { DISABLE = 0, ENABLE = !DISABLE } FunctionalState;
typedef enum { ERROR = 0, SUCCESS = !ERROR } ErrorStatus;

typedef enum {
  NonMaskableInt_IRQn = -14, MemoryManagement_IRQn = -12, BusFault_IRQn = -11, UsageFault_IRQn = -10,
  SVCall_IRQn = -5, DebugMonitor_IRQn = -4, PendSV_IRQn = -2, SysTick_IRQn = -1,
  WWDG_IRQn = 0, PVD_IRQn, TAMPER_STAMP_IRQn, RTC_WKUP_IRQn, FLASH_IRQn, RCC_IRQn,
  EXTI0_IRQn, EXTI1_IRQn, EXTI2_TS_IRQn, EXTI3_IRQn, EXTI4_IRQn,
  DMA1_Channel1_IRQn, DMA1_Channel2_IRQn, DMA1_Channel3_IRQn, DMA1_Channel4_IRQn,
  DMA1_Channel5_IRQn, DMA1_Channel6_IRQn, DMA1_Channel7_IRQn, ADC1_2_IRQn,
  USB_HP_CAN1_TX_IRQn, USB_LP_CAN1_RX0_IRQn, CAN1_RX1_IRQn, CAN1_SCE_IRQn, EXTI9_5_IRQn,
  TIM1_BRK_TIM15_IRQn, TIM1_UP_TIM16_IRQn, TIM1_TRG_COM_TIM17_IRQn, TIM1_CC_IRQn,
  TIM2_IRQn, TIM3_IRQn, TIM4_IRQn, I2C1_EV_IRQn, I2C1_ER_IRQn, I2C2_EV_IRQn, I2C2_ER_IRQn,
  SPI1_IRQn, SPI2_IRQn, USART1_IRQn, USART2_IRQn, USART3_IRQn, EXTI15_10_IRQn, RTC_Alarm_IRQn,
  USBWakeUp_IRQn, TIM8_BRK_IRQn, TIM8_UP_IRQn, TIM8_TRG_COM_IRQn, TIM8_CC_IRQn, ADC3_IRQn,
  SPI3_IRQn = 51, UART4_IRQn, UART5_IRQn, TIM6_DAC_IRQn, TIM7_IRQn,
  DMA2_Channel1_IRQn, DMA2_Channel2_IRQn, DMA2_Channel3_IRQn, DMA2_Channel4_IRQn, DMA2_Channel5_IRQn,
  ADC4_IRQn, COMP1_2_3_IRQn = 64, COMP4_5_6_IRQn, COMP7_IRQn,
  USB_HP_IRQn = 74, USB_LP_IRQn, USBWakeUp_RMP_IRQn, FPU_IRQn = 81
} IRQn_Type;

typedef struct {
  __IO uint32_t MODER; __IO uint16_t OTYPER; uint16_t RESERVED0; __IO uint32_t OSPEEDR;
  __IO uint32_t PUPDR; __IO uint16_t IDR; uint16_t RESERVED1; __IO uint16_t ODR; uint16_t RESERVED2;
  __IO uint32_t BSRR; __IO uint32_t LCKR; __IO uint32_t AFR[2]; __IO uint16_t BRR; uint16_t RESERVED3;
} GPIO_TypeDef;

typedef struct {
  __IO uint16_t CR1; uint16_t r0; __IO uint32_t CR2; __IO uint32_t SMCR; __IO uint32_t DIER;
  __IO uint32_t SR; __IO uint32_t EGR; __IO uint32_t CCMR1; __IO uint32_t CCMR2; __IO uint32_t CCER;
  __IO uint32_t CNT; __IO uint16_t PSC; uint16_t r9; __IO uint32_t ARR; __IO uint16_t RCR; uint16_t r10;
  __IO uint32_t CCR1; __IO uint32_t CCR2; __IO uint32_t CCR3; __IO uint32_t CCR4; __IO uint32_t BDTR;
  __IO uint16_t DCR; uint16_t r12; __IO uint16_t DMAR; uint16_t r13; __IO uint16_t OR; uint16_t r14;
  __IO uint32_t CCMR3; __IO uint32_t CCR5; __IO uint32_t CCR6;
} TIM_TypeDef;

typedef struct {
  __IO uint32_t CR1, CR2, CR3; __IO uint16_t BRR; uint16_t r1; __IO uint16_t GTPR; uint16_t r2;
  __IO uint32_t RTOR; __IO uint16_t RQR; uint16_t r3; __IO uint32_t ISR, ICR;
  __IO uint16_t RDR; uint16_t r4; __IO uint16_t TDR; uint16_t r5;
} USART_TypeDef;

typedef struct { __IO uint16_t CR1; uint16_t r0; __IO uint16_t CR2; uint16_t r1; __IO uint16_t SR; uint16_t r2;
  __IO uint16_t DR; uint16_t r3; __IO uint16_t CRCPR; uint16_t r4; __IO uint16_t RXCRCR; uint16_t r5;
  __IO uint16_t TXCRCR; uint16_t r6; __IO uint16_t I2SCFGR; uint16_t r7; __IO uint16_t I2SPR; uint16_t r8; } SPI_TypeDef;

typedef struct { __IO uint32_t CR1, CR2, OAR1, OAR2, TIMINGR, TIMEOUTR, ISR, ICR, PECR, RXDR, TXDR; } I2C_TypeDef;
typedef struct { __IO uint32_t CCR, CNDTR, CPAR, CMAR; } DMA_Channel_TypeDef;
typedef struct { __IO uint32_t ISR, IFCR; } DMA_TypeDef;
typedef struct { __IO uint32_t ISR, IER, CR, CFGR, RESERVED0, SMPR1, SMPR2, RESERVED1, TR1, TR2, TR3, RESERVED2,
  SQR1, SQR2, SQR3, SQR4, DR; } ADC_TypeDef;
typedef struct { __IO uint32_t IMR, EMR, RTSR, FTSR, SWIER, PR; } EXTI_TypeDef;
typedef struct { __IO uint32_t CR, CFGR, CIR, APB2RSTR, APB1RSTR, AHBENR, APB2ENR, APB1ENR, BDCR, CSR,
  AHBRSTR, CFGR2, CFGR3; } RCC_TypeDef;
typedef struct { __IO uint32_t ACR, KEYR, OPTKEYR, SR, CR, AR, RESERVED, OBR, WRPR; } FLASH_TypeDef;
typedef struct { __IO uint32_t CTRL, LOAD, VAL; __I uint32_t CALIB; } SysTick_Type;
typedef struct { __I uint32_t CPUID; __IO uint32_t ICSR, VTOR, AIRCR, SCR, CCR; __IO uint8_t SHP[12];
  __IO uint32_t SHCSR, CFSR, HFSR, DFSR, MMFAR, BFAR, AFSR; uint32_t PFR[2], DFR, ADR, MMFR[4], ISAR[5];
  uint32_t RESERVED0[5]; __IO uint32_t CPACR; } SCB_Type;
typedef struct { __IO uint32_t CTRL, CYCCNT; } DWT_Type;
typedef struct { __IO uint32_t DEMCR; } CoreDebug_Type;

/* Peripheral instances live in host RAM (sitl_stm32.c). */
extern GPIO_TypeDef sitl_GPIOA, sitl_GPIOB, sitl_GPIOC, sitl_GPIOD, sitl_GPIOE, sitl_GPIOF;
extern TIM_TypeDef sitl_TIM[18];
extern USART_TypeDef sitl_USART[6];
extern SPI_TypeDef sitl_SPI[4];
extern I2C_TypeDef sitl_I2C[3];
extern DMA_Channel_TypeDef sitl_DMA_CH[16];
extern DMA_TypeDef sitl_DMA1, sitl_DMA2;
extern ADC_TypeDef sitl_ADC[5];
extern EXTI_TypeDef sitl_EXTI;
extern RCC_TypeDef sitl_RCC;
extern FLASH_TypeDef sitl_FLASH;
extern SysTick_Type sitl_SysTick;
extern SCB_Type sitl_SCB;
extern DWT_Type sitl_DWT;
extern CoreDebug_Type sitl_CoreDebug;

#define GPIOA (&sitl_GPIOA)
#define GPIOB (&sitl_GPIOB)
#define GPIOC (&sitl_GPIOC)
#define GPIOD (&sitl_GPIOD)
#define GPIOE (&sitl_GPIOE)
#define GPIOF (&sitl_GPIOF)
#define TIM1  (&sitl_TIM[1])
#define TIM2  (&sitl_TIM[2])
#define TIM3  (&sitl_TIM[3])
#define TIM4  (&sitl_TIM[4])
#define TIM6  (&sitl_TIM[6])
#define TIM7  (&sitl_TIM[7])
#define TIM8  (&sitl_TIM[8])
#define TIM15 (&sitl_TIM[15])
#define TIM16 (&sitl_TIM[16])
#define TIM17 (&sitl_TIM[17])
#define USART1 (&sitl_USART[1])
#define USART2 (&sitl_USART[2])
#define USART3 (&sitl_USART[3])
#define UART4  (&sitl_USART[4])
#define UART5  (&sitl_USART[5])
#define SPI1 (&sitl_SPI[1])
#define SPI2 (&sitl_SPI[2])
#define SPI3 (&sitl_SPI[3])
#define I2C1 (&sitl_I2C[1])
#define I2C2 (&sitl_I2C[2])
#define DMA1 (&sitl_DMA1)
#define DMA2 (&sitl_DMA2)
#define DMA1_Channel1 (&sitl_DMA_CH[1])
#define DMA1_Channel2 (&sitl_DMA_CH[2])
#define DMA1_Channel3 (&sitl_DMA_CH[3])
#define DMA1_Channel4 (&sitl_DMA_CH[4])
#define DMA1_Channel5 (&sitl_DMA_CH[5])
#define DMA1_Channel6 (&sitl_DMA_CH[6])
#define DMA1_Channel7 (&sitl_DMA_CH[7])
#define DMA2_Channel1 (&sitl_DMA_CH[8])
#define DMA2_Channel2 (&sitl_DMA_CH[9])
#define DMA2_Channel3 (&sitl_DMA_CH[10])
#define DMA2_Channel4 (&sitl_DMA_CH[11])
#define DMA2_Channel5 (&sitl_DMA_CH[12])
#define ADC1 (&sitl_ADC[1])
#define ADC2 (&sitl_ADC[2])
#define ADC3 (&sitl_ADC[3])
#define ADC4 (&sitl_ADC[4])
#define EXTI (&sitl_EXTI)
#define RCC  (&sitl_RCC)
#define FLASH (&sitl_FLASH)
#define SysTick (&sitl_SysTick)
#define SCB (&sitl_SCB)
#define DWT (&sitl_DWT)
#define CoreDebug (&sitl_CoreDebug)
#define CoreDebug_DEMCR_TRCENA_Msk (1UL << 24)
#define DWT_CTRL_CYCCNTENA_Msk (1UL)

/* GPIO pin / source / AF constants */
#define GPIO_Pin_0  ((uint16_t)0x0001)
#define GPIO_Pin_1  ((uint16_t)0x0002)
#define GPIO_Pin_2  ((uint16_t)0x0004)
#define GPIO_Pin_3  ((uint16_t)0x0008)
#define GPIO_Pin_4  ((uint16_t)0x0010)
#define GPIO_Pin_5  ((uint16_t)0x0020)
#define GPIO_Pin_6  ((uint16_t)0x0040)
#define GPIO_Pin_7  ((uint16_t)0x0080)
#define GPIO_Pin_8  ((uint16_t)0x0100)
#define GPIO_Pin_9  ((uint16_t)0x0200)
#define GPIO_Pin_10 ((uint16_t)0x0400)
#define GPIO_Pin_11 ((uint16_t)0x0800)
#define GPIO_Pin_12 ((uint16_t)0x1000)
#define GPIO_Pin_13 ((uint16_t)0x2000)
#define GPIO_Pin_14 ((uint16_t)0x4000)
#define GPIO_Pin_15 ((uint16_t)0x8000)
#define GPIO_Pin_All ((uint16_t)0xFFFF)
#define GPIO_PinSource0 0
#define GPIO_PinSource1 1
#define GPIO_PinSource2 2
#define GPIO_PinSource3 3
#define GPIO_PinSource4 4
#define GPIO_PinSource5 5
#define GPIO_PinSource6 6
#define GPIO_PinSource7 7
#define GPIO_PinSource8 8
#define GPIO_PinSource9 9
#define GPIO_PinSource10 10
#define GPIO_PinSource11 11
#define GPIO_PinSource12 12
#define GPIO_PinSource13 13
#define GPIO_PinSource14 14
#define GPIO_PinSource15 15
#define GPIO_AF_0 0
#define GPIO_AF_1 1
#define GPIO_AF_2 2
#define GPIO_AF_3 3
#define GPIO_AF_4 4
#define GPIO_AF_5 5
#define GPIO_AF_6 6
#define GPIO_AF_7 7
#define GPIO_AF_8 8
#define GPIO_AF_9 9
#define GPIO_AF_10 10
#define GPIO_AF_11 11
#define GPIO_AF_12 12
#define GPIO_AF_14 14
#define GPIO_AF_15 15
#define EXTI_PortSourceGPIOA 0
#define EXTI_PortSourceGPIOB 1
#define EXTI_PortSourceGPIOC 2
#define EXTI_PinSource0 0
#define EXTI_PinSource13 13
#define EXTI_Line0 ((uint32_t)0x00000001)

typedef enum { GPIO_Mode_IN = 0x00, GPIO_Mode_OUT = 0x01, GPIO_Mode_AF = 0x02, GPIO_Mode_AN = 0x03 } GPIOMode_TypeDef;
typedef enum { GPIO_OType_PP = 0x00, GPIO_OType_OD = 0x01 } GPIOOType_TypeDef;
typedef enum { GPIO_PuPd_NOPULL = 0x00, GPIO_PuPd_UP = 0x01, GPIO_PuPd_DOWN = 0x02 } GPIOPuPd_TypeDef;
typedef enum { GPIO_Speed_Level_1 = 0x01, GPIO_Speed_Level_2 = 0x02, GPIO_Speed_Level_3 = 0x03 } GPIOSpeed_TypeDef;
#define GPIO_Speed_10MHz GPIO_Speed_Level_1
#define GPIO_Speed_2MHz  GPIO_Speed_Level_2
#define GPIO_Speed_50MHz GPIO_Speed_Level_3
typedef enum { Bit_RESET = 0, Bit_SET } BitAction;
typedef struct { uint32_t GPIO_Pin; GPIOMode_TypeDef GPIO_Mode; GPIOSpeed_TypeDef GPIO_Speed;
  GPIOOType_TypeDef GPIO_OType; GPIOPuPd_TypeDef GPIO_PuPd; } GPIO_InitTypeDef;

/* RCC peripheral masks (values only need to be distinct) */
#define RCC_AHBPeriph_GPIOA ((uint32_t)0x00020000)
#define RCC_AHBPeriph_GPIOB ((uint32_t)0x00040000)
#define RCC_AHBPeriph_GPIOC ((uint32_t)0x00080000)
#define RCC_AHBPeriph_GPIOD ((uint32_t)0x00100000)
#define RCC_AHBPeriph_GPIOE ((uint32_t)0x00200000)
#define RCC_AHBPeriph_GPIOF ((uint32_t)0x00400000)
#define RCC_AHBPeriph_DMA1  ((uint32_t)0x00000001)
#define RCC_AHBPeriph_DMA2  ((uint32_t)0x00000002)
#define RCC_AHBPeriph_ADC12 ((uint32_t)0x10000000)
#define RCC_APB2Periph_SYSCFG ((uint32_t)0x00000001)
#define RCC_APB2Periph_TIM1  ((uint32_t)0x00000800)
#define RCC_APB2Periph_SPI1  ((uint32_t)0x00001000)
#define RCC_APB2Periph_TIM8  ((uint32_t)0x00002000)
#define RCC_APB2Periph_USART1 ((uint32_t)0x00004000)
#define RCC_APB2Periph_TIM15 ((uint32_t)0x00010000)
#define RCC_APB2Periph_TIM16 ((uint32_t)0x00020000)
#define RCC_APB2Periph_TIM17 ((uint32_t)0x00040000)
#define RCC_APB1Periph_TIM2  ((uint32_t)0x00000001)
#define RCC_APB1Periph_TIM3  ((uint32_t)0x00000002)
#define RCC_APB1Periph_TIM4  ((uint32_t)0x00000004)
#define RCC_APB1Periph_SPI2  ((uint32_t)0x00004000)
#define RCC_APB1Periph_SPI3  ((uint32_t)0x00008000)
#define RCC_APB1Periph_USART2 ((uint32_t)0x00020000)
#define RCC_APB1Periph_USART3 ((uint32_t)0x00040000)
#define RCC_APB1Periph_I2C1  ((uint32_t)0x00200000)
#define RCC_APB1Periph_I2C2  ((uint32_t)0x00400000)
#define RCC_APB1Periph_PWR   ((uint32_t)0x10000000)
#define RCC_FLAG_PORRST ((uint8_t)0x5B)
#define RCC_FLAG_SFTRST ((uint8_t)0x5C)
#define RCC_CSR_SFTRSTF ((uint32_t)0x10000000)
#define RCC_I2C1CLK_SYSCLK ((uint32_t)0x00000010)
#define RCC_I2C2CLK_SYSCLK ((uint32_t)0x00000020)

typedef struct { uint32_t SYSCLK_Frequency, HCLK_Frequency, PCLK1_Frequency, PCLK2_Frequency; } RCC_ClocksTypeDef;

/* Timer constants */
#define TIM_Channel_1 ((uint16_t)0x0000)
#define TIM_Channel_2 ((uint16_t)0x0004)
#define TIM_Channel_3 ((uint16_t)0x0008)
#define TIM_Channel_4 ((uint16_t)0x000C)
#define TIM_IT_Update ((uint16_t)0x0001)
#define TIM_IT_CC1 ((uint16_t)0x0002)
#define TIM_IT_CC2 ((uint16_t)0x0004)
#define TIM_IT_CC3 ((uint16_t)0x0008)
#define TIM_IT_CC4 ((uint16_t)0x0010)
#define TIM_ICPolarity_Rising  ((uint16_t)0x0000)
#define TIM_ICPolarity_Falling ((uint16_t)0x0002)
#define TIM_ICPolarity_BothEdge ((uint16_t)0x000A)

typedef struct { uint16_t TIM_OCMode, TIM_OutputState, TIM_OutputNState; uint32_t TIM_Pulse;
  uint16_t TIM_OCPolarity, TIM_OCNPolarity, TIM_OCIdleState, TIM_OCNIdleState; } TIM_OCInitTypeDef;
typedef struct { uint16_t TIM_Prescaler, TIM_CounterMode; uint32_t TIM_Period; uint16_t TIM_ClockDivision;
  uint8_t TIM_RepetitionCounter; } TIM_TimeBaseInitTypeDef;
typedef struct { uint16_t TIM_Channel, TIM_ICPolarity, TIM_ICSelection, TIM_ICPrescaler, TIM_ICFilter; } TIM_ICInitTypeDef;

/* EXTI / NVIC (MPU data-ready interrupt; unused by the polled IMU path) */
typedef enum { EXTI_Mode_Interrupt = 0x00, EXTI_Mode_Event = 0x04 } EXTIMode_TypeDef;
typedef enum { EXTI_Trigger_Rising = 0x08, EXTI_Trigger_Falling = 0x0C, EXTI_Trigger_Rising_Falling = 0x10 } EXTITrigger_TypeDef;
typedef struct { uint32_t EXTI_Line; EXTIMode_TypeDef EXTI_Mode; EXTITrigger_TypeDef EXTI_Trigger; FunctionalState EXTI_LineCmd; } EXTI_InitTypeDef;
typedef struct { uint8_t NVIC_IRQChannel, NVIC_IRQChannelPreemptionPriority, NVIC_IRQChannelSubPriority; FunctionalState NVIC_IRQChannelCmd; } NVIC_InitTypeDef;
static inline ITStatus EXTI_GetITStatus(uint32_t line) { (void)line; return RESET; }
static inline void EXTI_ClearITPendingBit(uint32_t line) { (void)line; }
static inline void EXTI_Init(EXTI_InitTypeDef *i) { (void)i; }
static inline void NVIC_Init(NVIC_InitTypeDef *i) { (void)i; }
static inline void NVIC_PriorityGroupConfig(uint32_t g) { (void)g; }
static inline void SYSCFG_EXTILineConfig(uint8_t p, uint8_t s) { (void)p; (void)s; }

/* Flash */
#define FLASH_FLAG_BSY    ((uint32_t)0x00000001)
#define FLASH_FLAG_EOP    ((uint32_t)0x00000020)
#define FLASH_FLAG_PGERR  ((uint32_t)0x00000004)
#define FLASH_FLAG_WRPERR ((uint32_t)0x00000010)
typedef enum { FLASH_BUSY = 1, FLASH_ERROR_WRP, FLASH_ERROR_PROGRAM, FLASH_COMPLETE, FLASH_TIMEOUT } FLASH_Status;
void FLASH_Unlock(void);
void FLASH_Lock(void);
void FLASH_ClearFlag(uint32_t FLASH_FLAG);
FLASH_Status FLASH_ErasePage(uint32_t Page_Address);
FLASH_Status FLASH_ProgramWord(uint32_t Address, uint32_t Data);

/* Misc StdPeriph / CMSIS functions referenced by firmware code we compile */
void RCC_GetClocksFreq(RCC_ClocksTypeDef *RCC_Clocks);
void RCC_ClearFlag(void);
void RCC_AHBPeriphClockCmd(uint32_t p, FunctionalState s);
void RCC_APB1PeriphClockCmd(uint32_t p, FunctionalState s);
void RCC_APB2PeriphClockCmd(uint32_t p, FunctionalState s);
void GPIO_Init(GPIO_TypeDef *GPIOx, GPIO_InitTypeDef *init);
void GPIO_StructInit(GPIO_InitTypeDef *init);
void GPIO_PinAFConfig(GPIO_TypeDef *GPIOx, uint16_t src, uint8_t af);
void GPIO_SetBits(GPIO_TypeDef *GPIOx, uint16_t pin);
void GPIO_ResetBits(GPIO_TypeDef *GPIOx, uint16_t pin);
void GPIO_WriteBit(GPIO_TypeDef *GPIOx, uint16_t pin, BitAction v);
uint8_t GPIO_ReadInputDataBit(GPIO_TypeDef *GPIOx, uint16_t pin);
uint8_t GPIO_ReadOutputDataBit(GPIO_TypeDef *GPIOx, uint16_t pin);
void NVIC_SystemReset(void);
static inline void __disable_irq(void) {}
static inline void __enable_irq(void) {}
static inline void __NOP(void) {}
static inline void __DSB(void) {}
static inline void __ISB(void) {}
static inline uint32_t __get_PRIMASK(void) { return 0; }
static inline void __set_PRIMASK(uint32_t v) { (void)v; }
static inline uint32_t __get_BASEPRI(void) { return 0; }
static inline void __set_BASEPRI(uint32_t v) { (void)v; }

extern uint32_t SystemCoreClock;

#ifdef __cplusplus
}
#endif
