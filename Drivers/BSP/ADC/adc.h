/**
 ******************************************************************************
 * @file        adc.h
 * @brief       ADC + TIM3 触发 + DMA 驱动
 *              ADC1_CH19 / PA5 / DMA1_Stream7
 ******************************************************************************
 */
#ifndef __ADC_H
#define __ADC_H
#include "./SYSTEM/sys/sys.h"

/*===========================================================================
 * 引脚 / 外设宏
 *===========================================================================*/
#define ADC_ADCX_CHY_GPIO_PORT          GPIOA
#define ADC_ADCX_CHY_GPIO_PIN           GPIO_PIN_5
#define ADC_ADCX_CHY_GPIO_CLK_ENABLE()  do{ __HAL_RCC_GPIOA_CLK_ENABLE(); }while(0)

#define ADC_ADCX                        ADC1
#define ADC_ADCX_CHY                    ADC_CHANNEL_19
#define ADC_ADCX_CHY_CLK_ENABLE()       do{ __HAL_RCC_ADC12_CLK_ENABLE(); }while(0)

#define ADC_ADCX_DMASx                  DMA1_Stream7
#define ADC_ADCX_DMASx_REQ              DMA_REQUEST_ADC1
#define ADC_ADCX_DMASx_IRQn             DMA1_Stream7_IRQn
#define ADC_ADCX_DMASx_IRQHandler       DMA1_Stream7_IRQHandler

#define ADC_ADCX_DMASx_IS_TC()   (__HAL_DMA_GET_FLAG(&g_dma_adc_handle, DMA_FLAG_TCIF3_7))
#define ADC_ADCX_DMASx_CLR_TC()  do{ __HAL_DMA_CLEAR_FLAG(&g_dma_adc_handle, DMA_FLAG_TCIF3_7); }while(0)

/*===========================================================================
 * 缓冲区大小
 *   4096 点是硬件上限，各时基实际使用点数由 main.c 中 CAP_NSAMP[] 控制。
 *   0.2s/div  @  100 Hz  → 实际采 400 点  = 4.0  s
 *   0.2ms/div @ 100 kHz  → 实际采 4096 点 = 40.96 ms
 *   20µs/div  @   1 MHz  → 实际采 4096 点 =  4.10 ms
 *===========================================================================*/
#define ADC_DMA_BUF_SIZE    4096

/*===========================================================================
 * 外部变量
 *===========================================================================*/
extern DMA_HandleTypeDef  g_dma_adc_handle;
extern ADC_HandleTypeDef  g_adc_dma_handle;
extern uint16_t           g_adc_buf[ADC_DMA_BUF_SIZE];
extern volatile uint8_t   g_adc_dma_sta;   /* 0=采集中, 1=完成 */

/*===========================================================================
 * 函数声明
 *===========================================================================*/
void adc_dma_tim3_init(uint32_t sample_rate);
void adc_dma_start(void);                   /* 采集 ADC_DMA_BUF_SIZE 点 */
void adc_dma_start_n(uint32_t n);           /* 采集 n 点 (n <= ADC_DMA_BUF_SIZE) */

#endif /* __ADC_H */
