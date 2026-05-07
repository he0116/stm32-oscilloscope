/**
 ******************************************************************************
 * @file        adc.c
 * @brief       ADC + TIM3 触发 + DMA 驱动
 ******************************************************************************
 */
#include "./BSP/ADC/adc.h"
#include "./SYSTEM/delay/delay.h"

#if defined ( __ICCARM__ )
    #pragma data_alignment=32
    uint16_t g_adc_buf[ADC_DMA_BUF_SIZE];
#elif defined ( __GNUC__ )
    __attribute__((aligned(32))) uint16_t g_adc_buf[ADC_DMA_BUF_SIZE];
#else
    __align(32) uint16_t g_adc_buf[ADC_DMA_BUF_SIZE];
#endif

DMA_HandleTypeDef  g_dma_adc_handle;
ADC_HandleTypeDef  g_adc_dma_handle;
volatile uint8_t   g_adc_dma_sta = 0;
static TIM_HandleTypeDef s_tim3_handle;

void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    if (hadc->Instance == ADC_ADCX)
    {
        HAL_ADC_Stop_DMA(hadc);
        g_adc_dma_sta = 1;
    }
}

static void tim3_for_adc_init(uint32_t sample_rate)
{
    TIM_MasterConfigTypeDef master_cfg = {0};
    uint32_t pclk1   = HAL_RCC_GetPCLK1Freq();
    uint32_t d2ppre1 = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE1_Msk);
    uint32_t tim_clk = (d2ppre1 != 0) ? (pclk1 * 2) : pclk1;
    uint32_t psc = 0;
    uint32_t arr = tim_clk / sample_rate - 1;
    while (arr > 65535U && psc < 65535U)
    {
        psc++;
        arr = tim_clk / ((psc + 1) * sample_rate) - 1;
    }
    __HAL_RCC_TIM3_CLK_ENABLE();
    s_tim3_handle.Instance               = TIM3;
    s_tim3_handle.Init.Prescaler         = (uint16_t)psc;
    s_tim3_handle.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_tim3_handle.Init.Period            = (uint16_t)arr;
    s_tim3_handle.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    s_tim3_handle.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_Base_Init(&s_tim3_handle);
    master_cfg.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master_cfg.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&s_tim3_handle, &master_cfg);
    HAL_TIM_Base_Start(&s_tim3_handle);
}

void set_adc_sample_rate(uint32_t sample_rate)
{
    uint32_t pclk1   = HAL_RCC_GetPCLK1Freq();
    uint32_t d2ppre1 = (RCC->D2CFGR & RCC_D2CFGR_D2PPRE1_Msk);
    uint32_t tim_clk = (d2ppre1 != 0) ? (pclk1 * 2) : pclk1;
    uint32_t psc = 0;
    uint32_t arr = tim_clk / sample_rate - 1;
    
    while (arr > 65535U && psc < 65535U)
    {
        psc++;
        arr = tim_clk / ((psc + 1) * sample_rate) - 1;
    }
    
    /* 强力防死机操作：先断开，清标志位，再装载，最后开启 */
    __HAL_TIM_DISABLE(&s_tim3_handle);
    __HAL_TIM_SET_PRESCALER(&s_tim3_handle, psc);
    __HAL_TIM_SET_AUTORELOAD(&s_tim3_handle, arr);
    __HAL_TIM_SET_COUNTER(&s_tim3_handle, 0);
    s_tim3_handle.Instance->EGR = TIM_EGR_UG;
    __HAL_TIM_CLEAR_FLAG(&s_tim3_handle, TIM_FLAG_UPDATE);
    __HAL_TIM_ENABLE(&s_tim3_handle);
}

void adc_dma_tim3_init(uint32_t sample_rate)
{
    GPIO_InitTypeDef       gpio_init = {0};
    ADC_ChannelConfTypeDef ch_conf   = {0};

    tim3_for_adc_init(sample_rate);

    ADC_ADCX_CHY_GPIO_CLK_ENABLE();
    gpio_init.Pin  = ADC_ADCX_CHY_GPIO_PIN;
    gpio_init.Mode = GPIO_MODE_ANALOG;
    gpio_init.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(ADC_ADCX_CHY_GPIO_PORT, &gpio_init);

    ADC_ADCX_CHY_CLK_ENABLE();
    __HAL_RCC_ADC_CONFIG(RCC_ADCCLKSOURCE_CLKP);
    g_adc_dma_handle.Instance = ADC_ADCX;
    g_adc_dma_handle.Init.ClockPrescaler           = ADC_CLOCK_ASYNC_DIV1;
    g_adc_dma_handle.Init.Resolution               = ADC_RESOLUTION_16B;
    g_adc_dma_handle.Init.ScanConvMode             = ADC_SCAN_DISABLE;
    g_adc_dma_handle.Init.EOCSelection             = ADC_EOC_SINGLE_CONV;
    g_adc_dma_handle.Init.LowPowerAutoWait         = DISABLE;
    g_adc_dma_handle.Init.ContinuousConvMode       = DISABLE;
    g_adc_dma_handle.Init.NbrOfConversion          = 1;
    g_adc_dma_handle.Init.DiscontinuousConvMode    = DISABLE;
    g_adc_dma_handle.Init.NbrOfDiscConversion      = 0;
    g_adc_dma_handle.Init.ExternalTrigConv         = ADC_EXTERNALTRIG_T3_TRGO;
    g_adc_dma_handle.Init.ExternalTrigConvEdge     = ADC_EXTERNALTRIGCONVEDGE_RISING;
    g_adc_dma_handle.Init.ConversionDataManagement = ADC_CONVERSIONDATA_DMA_ONESHOT;
    g_adc_dma_handle.Init.Overrun                  = ADC_OVR_DATA_OVERWRITTEN;
    g_adc_dma_handle.Init.LeftBitShift             = ADC_LEFTBITSHIFT_NONE;
    g_adc_dma_handle.Init.OversamplingMode         = DISABLE;
    HAL_ADC_Init(&g_adc_dma_handle);
    HAL_ADCEx_Calibration_Start(&g_adc_dma_handle, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);

    ch_conf.Channel      = ADC_ADCX_CHY;
    ch_conf.Rank         = ADC_REGULAR_RANK_1;
    ch_conf.SamplingTime = ADC_SAMPLETIME_8CYCLES_5;
    ch_conf.SingleDiff   = ADC_SINGLE_ENDED;
    ch_conf.OffsetNumber = ADC_OFFSET_NONE;
    ch_conf.Offset       = 0;
    HAL_ADC_ConfigChannel(&g_adc_dma_handle, &ch_conf);

    __HAL_RCC_DMA1_CLK_ENABLE();
    g_dma_adc_handle.Instance                 = ADC_ADCX_DMASx;
    g_dma_adc_handle.Init.Request             = ADC_ADCX_DMASx_REQ;
    g_dma_adc_handle.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    g_dma_adc_handle.Init.PeriphInc           = DMA_PINC_DISABLE;
    g_dma_adc_handle.Init.MemInc              = DMA_MINC_ENABLE;
    g_dma_adc_handle.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    g_dma_adc_handle.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    g_dma_adc_handle.Init.Mode                = DMA_NORMAL;
    g_dma_adc_handle.Init.Priority            = DMA_PRIORITY_HIGH;
    g_dma_adc_handle.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&g_dma_adc_handle);
    __HAL_LINKDMA(&g_adc_dma_handle, DMA_Handle, g_dma_adc_handle);

    HAL_NVIC_SetPriority(ADC_ADCX_DMASx_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(ADC_ADCX_DMASx_IRQn);
}

void adc_dma_start(void)
{
    g_adc_dma_sta = 0;
    HAL_ADC_Start_DMA(&g_adc_dma_handle,
                      (uint32_t *)g_adc_buf,
                      ADC_DMA_BUF_SIZE);
}

void adc_dma_start_n(uint32_t n)
{
    if (n == 0 || n > ADC_DMA_BUF_SIZE) n = ADC_DMA_BUF_SIZE;
    g_adc_dma_sta = 0;
    HAL_ADC_Start_DMA(&g_adc_dma_handle,
                      (uint32_t *)g_adc_buf,
                      n);
}