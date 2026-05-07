/**
 ******************************************************************************
 * @file        cal_dac.c
 * @brief       自校准方波输出 — DAC1_OUT1 / PA4
 *              TIM7 TRGO 触发 DMA2_Stream6 循环写 2 个 12 位 DAC 样点
 *              实现 1 kHz 50% 占空比方波（0 V → 1.5 V）
 ******************************************************************************
 */
#include "./BSP/CAL/cal_dac.h"
#include "./SYSTEM/delay/delay.h"

/* ── DMA 样点缓冲 (必须 32 字节对齐，供 D-Cache 正确操作) ─────────────── */
#if defined(__ICCARM__)
    #pragma data_alignment=32
    static uint16_t s_cal_dac_buf[2];
#elif defined(__GNUC__)
    __attribute__((aligned(32))) static uint16_t s_cal_dac_buf[2];
#else
    __align(32) static uint16_t s_cal_dac_buf[2];
#endif

static DAC_HandleTypeDef  s_dac_handle;
static DMA_HandleTypeDef  s_dma_dac_handle;
static TIM_HandleTypeDef  s_tim7_handle;
static uint8_t            s_inited = 0;

/**
 * @brief  初始化 DAC1 / DMA2_Stream6 / TIM7
 *         调用后 DAC 输出 0 V，尚未启动 DMA 循环
 */
void cal_dac_init(void)
{
    DAC_ChannelConfTypeDef  dac_ch = {0};
    TIM_MasterConfigTypeDef tim_mc = {0};
    GPIO_InitTypeDef        gpio   = {0};

    /* ① PA4 → 模拟模式（DAC1_OUT1 无需 AF 设置，只需 ANALOG） */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    gpio.Pin  = GPIO_PIN_4;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    /* ② DAC1 初始化 */
    __HAL_RCC_DAC12_CLK_ENABLE();
    s_dac_handle.Instance = DAC1;
    HAL_DAC_Init(&s_dac_handle);

    dac_ch.DAC_SampleAndHold          = DAC_SAMPLEANDHOLD_DISABLE;
    dac_ch.DAC_Trigger                = DAC_TRIGGER_T7_TRGO;   /* TIM7 触发 */
    dac_ch.DAC_OutputBuffer           = DAC_OUTPUTBUFFER_ENABLE;
    dac_ch.DAC_ConnectOnChipPeripheral = DAC_CHIPCONNECT_DISABLE;
    dac_ch.DAC_UserTrimming           = DAC_TRIMMING_FACTORY;
    HAL_DAC_ConfigChannel(&s_dac_handle, &dac_ch, DAC_CHANNEL_1);

    /* ③ DMA2_Stream6 → DAC1_CH1 循环模式 */
    __HAL_RCC_DMA2_CLK_ENABLE();
    s_dma_dac_handle.Instance                 = DMA2_Stream6;
    s_dma_dac_handle.Init.Request             = DMA_REQUEST_DAC1_CH1;
    s_dma_dac_handle.Init.Direction           = DMA_MEMORY_TO_PERIPH;
    s_dma_dac_handle.Init.PeriphInc           = DMA_PINC_DISABLE;
    s_dma_dac_handle.Init.MemInc              = DMA_MINC_ENABLE;
    s_dma_dac_handle.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    s_dma_dac_handle.Init.MemDataAlignment    = DMA_MDATAALIGN_HALFWORD;
    s_dma_dac_handle.Init.Mode                = DMA_CIRCULAR;       /* 循环 */
    s_dma_dac_handle.Init.Priority            = DMA_PRIORITY_MEDIUM;
    s_dma_dac_handle.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    HAL_DMA_Init(&s_dma_dac_handle);
    __HAL_LINKDMA(&s_dac_handle, DMA_Handle1, s_dma_dac_handle);

    /* ④ TIM7: psc=1, arr=59999
     *    TIM7_CLK = 240 MHz  (APB1=120 MHz, D2PPRE1≠0 → ×2)
     *    ftrgo = 240 MHz / (2 × 60000) = 2000 Hz
     *    2 个样点 × 2000 Hz TRGO = 1000 Hz 方波
     */
    __HAL_RCC_TIM7_CLK_ENABLE();
    s_tim7_handle.Instance               = TIM7;
    s_tim7_handle.Init.Prescaler         = CAL_TIM7_PSC;
    s_tim7_handle.Init.CounterMode       = TIM_COUNTERMODE_UP;
    s_tim7_handle.Init.Period            = CAL_TIM7_ARR;
    s_tim7_handle.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_Base_Init(&s_tim7_handle);

    tim_mc.MasterOutputTrigger = TIM_TRGO_UPDATE;
    tim_mc.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&s_tim7_handle, &tim_mc);

    /* ⑤ 填写样点缓冲: [低, 高] = [0 V, 1.5 V] */
    s_cal_dac_buf[0] = 0U;
    s_cal_dac_buf[1] = CAL_DAC_HIGH_CODE;     /* ≈ 1861 */

    /* 刷新 D-Cache，确保 DMA 能读到正确数据 */
    SCB_CleanDCache_by_Addr((uint32_t *)s_cal_dac_buf, sizeof(s_cal_dac_buf));

    /* 先设 DAC 输出 0 V（未启动 DMA 时静态 0） */
    HAL_DAC_SetValue(&s_dac_handle, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0);
    HAL_DAC_Start(&s_dac_handle, DAC_CHANNEL_1);

    s_inited = 1;
}

/**
 * @brief  启动 TIM7 + DMA，PA4 开始输出 1 kHz 方波
 */
void cal_dac_start(void)
{
    if (!s_inited) cal_dac_init();

    /* 先停止再启动，避免残留状态 */
    HAL_DAC_Stop_DMA(&s_dac_handle, DAC_CHANNEL_1);

    HAL_DAC_Start_DMA(&s_dac_handle, DAC_CHANNEL_1,
                      (uint32_t *)s_cal_dac_buf, 2,
                      DAC_ALIGN_12B_R);

    HAL_TIM_Base_Start(&s_tim7_handle);
}

/**
 * @brief  停止 DAC 输出，PA4 稳定在 0 V
 */
void cal_dac_stop(void)
{
    if (!s_inited) return;

    HAL_TIM_Base_Stop(&s_tim7_handle);
    HAL_DAC_Stop_DMA(&s_dac_handle, DAC_CHANNEL_1);

    /* 输出 0 V 静态值 */
    HAL_DAC_SetValue(&s_dac_handle, DAC_CHANNEL_1, DAC_ALIGN_12B_R, 0);
    HAL_DAC_Start(&s_dac_handle, DAC_CHANNEL_1);   /* 保持 PA4 为 0 V 模拟输出 */
}
