/**
 * @file    main.c
 * @brief   简易频率计（C 题）—— 基础部分 + 提高部分
 *
 * 硬件：STM32F103C8T6 @72MHz（HSE 8MHz x9）
 *   PB6  = TIM4_CH1 外部时钟输入（方波来自比较器 H2-1）
 *   PA9  = USART1_TX  -> USB-TTL RX
 *   PA10 = USART1_RX  <- USB-TTL TX
 *
 * 测频方案：50 ms 闸门内数上升沿，f = N / T
 *   - TIM4 工作在外部时钟模式 1（TI1FP1 上升沿计数），使用硬件计数，降低 CPU 软件轮询漏计风险
 *   - TIM2 产生 50 ms 闸门
 *   - DWT 周期计数器记录测量窗口经历的 CPU 周期；无法消除晶振本身偏差或所有计数边界误差
 *   - 连测 5 次取中位数，剔除 ±8% 异常点
 *
 * ⚠️ 闸门 50 ms 是为了覆盖验收表第 11 项 1 MHz：
 *    1 MHz x 0.05 s = 50000 < 65535（16 位上限）
 *    若改成 100 ms，1 MHz 时 N=100000 会溢出，读数完全错误。
 *
 * 串口命令：
 *   start  测量频率（连测 5 次取中位数）
 *   raw    打印 5 次原始数据（联调诊断用）
 *   help   命令列表
 */

#include "main.h"
#include "freq_core.h"
#include <stdio.h>
#include <string.h>

/* ========================================================================
 *  可调参数
 * ======================================================================== */

/** 闸门时间（ms）—— 修改前请看 freq_core.h 里的溢出说明 */
#define GATE_MS             50

/** TIM2 预分频：72MHz / 7200 = 10 kHz（0.1 ms 一个 tick） */
#define GATE_PSC            7199U

/** TIM2 自动重装：500 x 0.1ms = 50 ms */
#define GATE_ARR            ((GATE_MS * 10U) - 1U)

/** 连测次数 */
#define SAMPLE_TIMES        5

/** 单次测量等待超时（ms）：防止 TIM2 中断异常时死等；无输入信号通常会正常结束并得到 N=0 */
#define MEASURE_TIMEOUT_MS  150

/** 验收表要求的最高频率，用于编译期溢出检查 */
#define MAX_MEASURABLE_HZ   1000000UL

#if ((GATE_MS) * (MAX_MEASURABLE_HZ) / 1000UL) > 65535UL
#error "闸门时间过长：MAX_MEASURABLE_HZ 下会超过 16 位计数器上限（65535），请缩短 GATE_MS"
#endif

/** 串口接收缓冲 */
#define RX_BUF_LEN          64

/* ========================================================================
 *  全局变量
 * ======================================================================== */

UART_HandleTypeDef huart1;
TIM_HandleTypeDef  htim2;   /* 闸门 */
TIM_HandleTypeDef  htim4;   /* 边沿计数 */

static volatile uint8_t  g_rx_byte;
static volatile uint8_t  g_rx_buf[RX_BUF_LEN];
static volatile uint8_t  g_rx_len;
static volatile uint8_t  g_rx_ready;

static volatile uint8_t  g_gate_done;
static volatile uint32_t g_gate_start;
static volatile uint32_t g_gate_cycles;

/* ========================================================================
 *  函数声明
 * ======================================================================== */
void SystemClock_Config(void);
void Error_Handler(void);
static void gpio_init(void);
static void dwt_init(void);
static void uart_init(void);
static void gate_timer_init(void);
static void edge_counter_init(void);
static uint8_t measure_once(uint32_t *out_edges, uint32_t *out_cycles);
static uint64_t measure_frequency(uint32_t *out_edges, uint32_t *out_gate);
static void gen_init(void);
static uint8_t cmd_gen(const char *line);
static void uart_send(const char *s);
static void dump_raw_samples(void);
static void handle_command(const char *line);

/* ========================================================================
 *  时钟配置：HSE 8MHz -> PLL x9 = 72MHz
 *  ⚠️ 必须用 HSE（外部晶振）：内部 HSI 精度约 ±1%，会吃掉 1% 的全部余量
 * ======================================================================== */
void SystemClock_Config(void)
{
    RCC_OscInitTypeDef       RCC_OscInitStruct = {0};
    RCC_ClkInitTypeDef       RCC_ClkInitStruct = {0};

    RCC_OscInitStruct.OscillatorType      = RCC_OSCILLATORTYPE_HSE;
    RCC_OscInitStruct.HSEState            = RCC_HSE_ON;
    RCC_OscInitStruct.HSEPredivValue      = RCC_HSE_PREDIV_DIV1;
    RCC_OscInitStruct.HSIState            = RCC_HSI_ON;
    RCC_OscInitStruct.PLL.PLLState        = RCC_PLL_ON;
    RCC_OscInitStruct.PLL.PLLSource       = RCC_PLLSOURCE_HSE;
    RCC_OscInitStruct.PLL.PLLMUL          = RCC_PLL_MUL9;   /* 8 x 9 = 72MHz */
    if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK) {
        Error_Handler();
    }

    RCC_ClkInitStruct.ClockType      = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK
                                     | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    RCC_ClkInitStruct.SYSCLKSource   = RCC_SYSCLKSOURCE_PLLCLK;
    RCC_ClkInitStruct.AHBCLKDivider  = RCC_SYSCLK_DIV1;       /* 72MHz */
    RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;         /* 36MHz */
    RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;         /* 72MHz */
    if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_2) != HAL_OK) {
        Error_Handler();
    }
}

/* ========================================================================
 *  DWT 周期计数器
 *
 *  CYCCNT 每经过一个 CPU 时钟周期增加 1。设 CPU 时钟为 72 MHz：
 *      时间(秒) ≈ (结束 CYCCNT - 开始 CYCCNT) / 72000000
 *  它可以测量软件视角下的窗口长度，减小部分计时偏差。
 *  注意：计算仍假定 CPU 时钟恰好为 72 MHz，不能校正晶振的绝对偏差；
 *  TIM4 与 DWT 的启动/停止时刻也没有完全硬件同步。
 * ======================================================================== */
static void dwt_init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0;
    DWT->CTRL  |= DWT_CTRL_CYCCNTENA_Msk;
}

/* ========================================================================
 *  GPIO 初始化
 *
 *  ⚠️ 本文件覆盖了 CubeMX 生成的 main.c，所以引脚复用必须自己配。
 *     若漏了这一步，引脚仍是默认的模拟/浮空状态，串口无输出、也数不到边沿。
 *
 *  PA9  = USART1_TX  -> 复用推挽
 *  PA10 = USART1_RX  -> 浮空输入
 *  PB6  = TIM4_CH1   -> 浮空输入（外部时钟从 TI1FP1 进）
 * ======================================================================== */
static void gpio_init(void)
{
    GPIO_InitTypeDef GPIO_InitStruct = {0};

    /* 外设时钟 */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();
    __HAL_RCC_AFIO_CLK_ENABLE();
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_TIM4_CLK_ENABLE();

    /* PA9 = USART1_TX */
    GPIO_InitStruct.Pin   = GPIO_PIN_9;
    GPIO_InitStruct.Mode  = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PA10 = USART1_RX */
    GPIO_InitStruct.Pin  = GPIO_PIN_10;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* PB6 = TIM4_CH1 */
    GPIO_InitStruct.Pin  = GPIO_PIN_6;
    GPIO_InitStruct.Mode = GPIO_MODE_INPUT;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
}

/* ========================================================================
 *  USART1：PA9=TX，PA10=RX，115200 8N1，中断接收
 * ======================================================================== */
static void uart_init(void)
{
    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 115200;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    if (HAL_UART_Init(&huart1) != HAL_OK) {
        Error_Handler();
    }
    HAL_NVIC_SetPriority(USART1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&g_rx_byte, 1);
}

/* ========================================================================
 *  TIM2：闸门定时器
 *    72MHz / 7200 = 10 kHz，0.1 ms 一个 tick
 *    ARR=499 -> 500 tick = 50 ms
 * ======================================================================== */
static void gate_timer_init(void)
{
    TIM_ClockConfigTypeDef  sClockSourceConfig = {0};
    TIM_MasterConfigTypeDef sMasterConfig      = {0};

    htim2.Instance               = TIM2;
    htim2.Init.Prescaler         = GATE_PSC;
    htim2.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim2.Init.Period            = GATE_ARR;
    htim2.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim2) != HAL_OK) {
        Error_Handler();
    }
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim2, &sClockSourceConfig) != HAL_OK) {
        Error_Handler();
    }
    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim2, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }
    HAL_NVIC_SetPriority(TIM2_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(TIM2_IRQn);
}

/* ========================================================================
 *  TIM4：边沿计数器（外部时钟模式 1）
 *    PB6 = TIM4_CH1 = TI1FP1，上升沿使计数器 +1
 *    16 位，最大 65535
 * ======================================================================== */
static void edge_counter_init(void)
{
    TIM_ClockConfigTypeDef        sClockSourceConfig = {0};
    TIM_SlaveConfigTypeDef        sSlaveConfig       = {0};
    TIM_MasterConfigTypeDef       sMasterConfig      = {0};
    TIM_IC_InitTypeDef            sConfigIC          = {0};

    htim4.Instance               = TIM4;
    htim4.Init.Prescaler         = 0;
    htim4.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim4.Init.Period            = 65535;
    htim4.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    if (HAL_TIM_Base_Init(&htim4) != HAL_OK) {
        Error_Handler();
    }

    /* HAL 基础配置；实际计数时钟随后在外部时钟模式 1 中切换为 PB6 输入边沿 */
    sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
    if (HAL_TIM_ConfigClockSource(&htim4, &sClockSourceConfig) != HAL_OK) {
        Error_Handler();
    }

    /* 输入捕获通道 1：直连、上升沿、无滤波、不分频 */
    sConfigIC.ICPolarity  = TIM_INPUTCHANNELPOLARITY_RISING;
    sConfigIC.ICSelection = TIM_ICSELECTION_DIRECTTI;
    sConfigIC.ICPrescaler = TIM_ICPSC_DIV1;
    sConfigIC.ICFilter    = 0;
    if (HAL_TIM_IC_ConfigChannel(&htim4, &sConfigIC, TIM_CHANNEL_1) != HAL_OK) {
        Error_Handler();
    }

    /* 从模式：外部时钟模式 1（TI1FP1 上升沿驱动计数器） */
    sSlaveConfig.SlaveMode        = TIM_SLAVEMODE_EXTERNAL1;
    sSlaveConfig.InputTrigger     = TIM_TS_TI1FP1;
    sSlaveConfig.TriggerPolarity  = TIM_TRIGGERPOLARITY_RISING;
    sSlaveConfig.TriggerPrescaler = TIM_TRIGGERPRESCALER_DIV1;
    sSlaveConfig.TriggerFilter    = 0;
    if (HAL_TIM_SlaveConfigSynchro(&htim4, &sSlaveConfig) != HAL_OK) {
        Error_Handler();
    }

    sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
    sMasterConfig.MasterSlaveMode     = TIM_MASTERSLAVEMODE_DISABLE;
    if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK) {
        Error_Handler();
    }
}

/* ========================================================================
 *  中断回调
 *
 *  ⚠️ 注意：CubeMX 生成的 Core/Src/stm32f1xx_it.c 里已经有
 *      TIM2_IRQHandler() 和 USART1_IRQHandler()，它们分别调用
 *      HAL_TIM_IRQHandler() 和 HAL_UART_IRQHandler()。
 *
 *      所以这里【不能】再自己定义同名中断函数，否则链接会报重复符号。
 *      正确做法是实现 HAL 的回调函数，由 HAL 的中断处理程序调用我们。
 * ======================================================================== */

/** @brief TIM2 更新中断（闸门 50 ms 到）由 HAL 转发到这里 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM2) return;

    HAL_TIM_Base_Stop_IT(&htim2);

    /* 记录从 g_gate_start 到本次回调执行时的 CPU 周期数。
     * 回调本身存在中断响应延迟；读数未必严格对应 TIM4 的计数窗口。 */
    g_gate_cycles = DWT->CYCCNT - g_gate_start;
    g_gate_done   = 1;
}

/** @brief USART1 收到 1 个字节（由 HAL_UART_IRQHandler 转发） */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
    if (huart->Instance != USART1) return;

    if (g_rx_byte == '\r' || g_rx_byte == '\n') {
        if (g_rx_len > 0) {
            g_rx_buf[g_rx_len] = '\0';
            g_rx_ready = 1;
        }
    } else if (g_rx_len < RX_BUF_LEN - 1) {
        g_rx_buf[g_rx_len++] = g_rx_byte;
    }
    HAL_UART_Receive_IT(&huart1, (uint8_t *)&g_rx_byte, 1);
}

/* ========================================================================
 *  单次测量
 *
 *  流程：
 *    1. 清 TIM4 计数
 *    2. 启动 TIM2（50 ms 后中断）
 *    3. 同时记下 DWT 起点
 *    4. 等待 g_gate_done（带超时）
 *    5. 读 TIM4 计数 N、DWT 周期数 T_cycles
 *
 *  @return 1 = 闸门计时正常结束（即使 edges=0），0 = 等待中断超时
 * ======================================================================== */
static uint8_t measure_once(uint32_t *out_edges, uint32_t *out_cycles)
{
    uint32_t t0;

    g_gate_done  = 0;
    g_gate_cycles = 0;

    /* 从零开始统计本次输入的上升沿；TIM4 是外部硬件计数器 */
    __HAL_TIM_SET_COUNTER(&htim4, 0);
    __HAL_TIM_ENABLE(&htim4);

    /* DWT 记录时间起点；注意 TIM4 已略早于此刻启动 */
    g_gate_start = DWT->CYCCNT;
    __HAL_TIM_SET_COUNTER(&htim2, 0);
    __HAL_TIM_CLEAR_IT(&htim2, TIM_IT_UPDATE);
    HAL_TIM_Base_Start_IT(&htim2);

    t0 = HAL_GetTick();
    while (!g_gate_done) {
        if ((HAL_GetTick() - t0) > MEASURE_TIMEOUT_MS) {
            HAL_TIM_Base_Stop_IT(&htim2);
            __HAL_TIM_DISABLE(&htim4);
            if (out_edges)  *out_edges  = 0;
            if (out_cycles) *out_cycles = 0;
            return 0;
        }
    }

    /* 主循环读计数值时，TIM4 仍可能在计数；这是现有版本的边界误差来源之一 */
    if (out_edges)  *out_edges  = (uint32_t)__HAL_TIM_GET_COUNTER(&htim4);
    if (out_cycles) *out_cycles = g_gate_cycles;

    __HAL_TIM_DISABLE(&htim4);
    return 1;
}

/* ========================================================================
 *  内置信号发生器：只用于自环调试，不是外部测量所需的命令
 *
 *  原理：TIM1_CH1 输出 PWM 方波到 PA8，精度由 72MHz 晶振决定。
 *
 *  用法：
 *    1. 串口发  gen 100000     -> PA8 输出 100 kHz 方波
 *    2. 用杜邦线把 PA8 接到 B6  （自环）
 *    3. 串口发  start          -> 测出来应该就是 100000 左右
 *    4. 串口发  gen off        -> 停止输出
 *
 *  ⚠️ 注意：自环时信号源和计数器用同一个晶振，
 *     所以它验证的是【计数逻辑/溢出/闸门】是否正确，
 *     不能替代"用独立标准源校准精度"。
 *     外部信号发生器接入比较器时，只需发送 start；严禁将 PA8 的输出
 *     与比较器输出同时驱动 PB6，否则可能造成输出冲突。
 * ======================================================================== */
static TIM_HandleTypeDef htim1;

static void gen_init(void)
{
    TIM_OC_InitTypeDef      sConfigOC = {0};
    GPIO_InitTypeDef        gpio    = {0};

    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /* PA8 = TIM1_CH1，复用推挽 */
    gpio.Pin   = GPIO_PIN_8;
    gpio.Mode  = GPIO_MODE_AF_PP;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &gpio);

    htim1.Instance               = TIM1;
    htim1.Init.Prescaler         = 0;
    htim1.Init.CounterMode       = TIM_COUNTERMODE_UP;
    htim1.Init.Period            = 71;          /* 72MHz/(71+1)=1MHz */
    htim1.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
    htim1.Init.RepetitionCounter = 0;
    htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
    HAL_TIM_PWM_Init(&htim1);

    sConfigOC.OCMode       = TIM_OCMODE_PWM1;
    sConfigOC.Pulse        = 36;                /* 50% 占空比 */
    sConfigOC.OCPolarity   = TIM_OCPOLARITY_HIGH;
    sConfigOC.OCNPolarity  = TIM_OCNPOLARITY_HIGH;
    sConfigOC.OCFastMode   = TIM_OCFAST_DISABLE;
    sConfigOC.OCIdleState  = TIM_OCIDLESTATE_RESET;
    sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
    HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1);
}

/** @brief 启动 PA8 方波输出。hz 允许范围 1 kHz ~ 1 MHz */
static void gen_start(uint32_t hz)
{
    uint32_t arr;

    if (hz < 1000UL || hz > 1000000UL) {
        uart_send("gen: frequency must be 1000..1000000 Hz\r\n");
        return;
    }

    arr = 72000000UL / hz;          /* 72MHz / f */
    if (arr > 0) arr -= 1;
    if (arr > 65535UL) arr = 65535UL;

    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);

    __HAL_TIM_SET_PRESCALER(&htim1, 0);
    __HAL_TIM_SET_AUTORELOAD(&htim1, arr);
    __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, (arr + 1UL) / 2UL);
    __HAL_TIM_SET_COUNTER(&htim1, 0);

    HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_1);
}

static void gen_stop(void)
{
    HAL_TIM_PWM_Stop(&htim1, TIM_CHANNEL_1);
}

/**
 * @brief 处理 "gen <hz>" / "gen off" 命令
 * @return 1 = 是我的命令，已处理
 */
static uint8_t cmd_gen(const char *line)
{
    char msg[96];
    const char *p = line;
    unsigned long f = 0;

    if (strncmp(p, "gen", 3) != 0) return 0;
    p += 3;
    while (*p == ' ') p++;

    if (strncmp(p, "off", 3) == 0) {
        gen_stop();
        uart_send("gen: PA8 output stopped.\r\n");
        return 1;
    }

    if (*p == '\0') {
        uart_send("usage: gen <hz>   e.g. gen 100000\r\n");
        uart_send("       gen off\r\n");
        return 1;
    }

    while (*p >= '0' && *p <= '9') {
        f = f * 10UL + (unsigned long)(*p - '0');
        p++;
    }

    if (f == 0) {
        uart_send("gen: bad frequency.\r\n");
        return 1;
    }

    gen_start((uint32_t)f);

    snprintf(msg, sizeof(msg),
             "gen: PA8 (TIM1_CH1) outputs %lu Hz square.\r\n"
             "     now jumper PA8 -> B6, then send \"start\".\r\n",
             f);
    uart_send(msg);
    return 1;
}

/* ========================================================================
 *  完整测量：连测 5 次 + 中位数滤波
 *  @return 频率（mHz），0 = 无有效信号
 * ======================================================================== */
static uint64_t measure_frequency(uint32_t *out_edges, uint32_t *out_gate)
{
    uint32_t edges[SAMPLE_TIMES];
    uint32_t cycles[SAMPLE_TIMES];
    uint32_t good[SAMPLE_TIMES];
    uint32_t good_cycles[SAMPLE_TIMES];
    int      n = 0;

    for (int i = 0; i < SAMPLE_TIMES; i++) {
        uint32_t e = 0, c = 0;
        if (measure_once(&e, &c) && c > 0) {
            edges[i]  = e;
            cycles[i] = c;
        } else {
            edges[i]  = 0;
            cycles[i] = 0;
        }
        HAL_Delay(20);
    }

    /* 先根据上升沿数筛选异常点：偏离中位数超过 8% 的样本被剔除 */
    n = filter_samples(edges, SAMPLE_TIMES, good);
    if (n <= 0) return 0;

    /* 闸门时间跟着同样的筛选逻辑挑出来 */
    {
        uint32_t med = median_u32(edges, SAMPLE_TIMES);
        int m = 0;
        for (int i = 0; i < SAMPLE_TIMES && m < n; i++) {
            uint64_t diff = (edges[i] > med) ? (uint64_t)(edges[i] - med)
                                             : (uint64_t)(med - edges[i]);
            if (edges[i] >= FREQ_MIN_EDGE_COUNT &&
                diff * 100ULL <= (uint64_t)med * FREQ_TOLERANCE_PCT) {
                good_cycles[m++] = cycles[i];
            }
        }
    }

    {
        /* 当前实现分别取计数值和周期数的中位数，而非逐次计算频率后取中位数。
         * 这是已验收版本的简化策略；学习时要知道它并非严格配对测量。 */
        uint32_t med_edges  = median_u32(good, n);
        uint32_t med_cycles = median_u32(good_cycles, n);

        if (out_edges) *out_edges = med_edges;
        if (out_gate)  *out_gate  = med_cycles;

        return freq_millihz(med_edges, med_cycles, FREQ_CYCCLK_HZ);
    }
}

/* ========================================================================
 *  串口命令处理
 * ======================================================================== */
static void uart_send(const char *s)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)s, (uint16_t)strlen(s), 200);
}

/**
 * @brief 调试用：打印 5 次原始数据（硬件联调时最有用）
 *
 * 判断方法：
 *   全部 TIMEOUT / N=0  -> 方波没进 PB6（查接线、共地）
 *   N 抖动很大          -> 方波有毛刺或丢沿（查模拟前端）
 *   N 约 2 倍           -> 可能有多余上升沿、输入噪声或计时/配置错误，需示波器确认
 *   闸门不是 50 ms      -> 时钟/定时器配置有问题
 */
static void dump_raw_samples(void)
{
    char msg[128];
    uint32_t e, c;

    uart_send("\r\n[raw] 5 samples: idx  edges   gate_ms   f_Hz\r\n");
    for (int i = 0; i < SAMPLE_TIMES; i++) {
        e = c = 0;
        if (measure_once(&e, &c) && c > 0) {
            uint64_t mhz = freq_millihz(e, c, FREQ_CYCCLK_HZ);
            snprintf(msg, sizeof(msg),
                     "      %d  %6lu  %8.4f  %10.2f\r\n",
                     i + 1,
                     (unsigned long)e,
                     (double)c * 1000.0 / (double)FREQ_CYCCLK_HZ,
                     (double)mhz / 1000.0);
        } else {
            snprintf(msg, sizeof(msg), "      %d  TIMEOUT (no edges)\r\n", i + 1);
        }
        uart_send(msg);
        HAL_Delay(20);
    }
    uart_send("[raw] judge:\r\n");
    uart_send("   all N=0        -> signal not on PB6 / no common GND\r\n");
    uart_send("   N jumps wildly -> noise / missing edges\r\n");
    uart_send("   N ~2x expected -> extra edges / gate timing issue\r\n");
}

/** @brief 忽略大小写和首尾空白，判断是不是 "start" */
static uint8_t cmd_is_start(const char *line)
{
    char tmp[RX_BUF_LEN];
    int  i = 0, j = 0;

    while (line[i] == ' ' || line[i] == '\t') i++;
    while (line[i] && j < RX_BUF_LEN - 1) {
        char c = line[i++];
        if (c >= 'A' && c <= 'Z') c = (char)(c - 'A' + 'a');
        tmp[j++] = c;
    }
    while (j > 0 && (tmp[j - 1] == ' ' || tmp[j - 1] == '\t')) j--;
    tmp[j] = '\0';

    return (uint8_t)(strcmp(tmp, "start") == 0);
}

static void handle_command(const char *line)
{
    if (cmd_is_start(line)) {
        uint32_t edges = 0, cycles = 0;
        uint64_t mhz;
        char num[32];
        char msg[128];

        uart_send("\r\nMeasuring... (gate 50 ms x 5)\r\n");

        mhz = measure_frequency(&edges, &cycles);

        if (mhz == 0) {
            uart_send("ERROR: no signal detected.\r\n");
            uart_send("  check: 1) comparator output on PB6  2) common GND  3) amplitude\r\n");
            return;
        }

        format_hz(mhz, num, sizeof(num));
        snprintf(msg, sizeof(msg), "freq = %s Hz\r\n", num);
        uart_send(msg);

        {
            uint32_t ppm = estimate_error_ppm(edges, cycles, FREQ_XTAL_PPM);
            snprintf(msg, sizeof(msg),
                     "  (N=%lu, gate=%.3f ms, theory error ~ %lu ppm = %.4f%%)\r\n",
                     (unsigned long)edges,
                     (double)cycles * 1000.0 / (double)FREQ_CYCCLK_HZ,
                     (unsigned long)ppm, ppm / 10000.0);
            uart_send(msg);
        }
    } else if (cmd_gen(line)) {
        /* 已由 cmd_gen 处理 */
    } else if (strcmp(line,"raw") == 0) {
        dump_raw_samples();
    } else if (strcmp(line, "?") == 0 || strcmp(line, "help") == 0) {
        uart_send("commands:\r\n");
        uart_send("  start - measure frequency (5 samples, median)\r\n");
        uart_send("  raw   - dump 5 raw samples (debug)\r\n");
        uart_send("  gen <hz> - output square on PA8 (1000..1000000)\r\n");
        uart_send("  gen off  - stop PA8 output\r\n");
        uart_send("  help  - this list\r\n");
    } else {
        uart_send("unknown command. type \"start\" to measure.\r\n");
    }
}

/* ========================================================================
 *  主函数
 * ======================================================================== */
int main(void)
{
    uint8_t cmd_copy[RX_BUF_LEN];
    uint8_t has_cmd;

    HAL_Init();
    SystemClock_Config();

    gpio_init();
    dwt_init();
    uart_init();
    gate_timer_init();
    edge_counter_init();
    gen_init();

    uart_send("\r\n==================================\r\n");
    uart_send(" Simple Frequency Counter  (C-Problem)\r\n");
    uart_send(" MCU: STM32F103C8T6 @72MHz\r\n");
    uart_send(" gate: 50 ms x5, median filtered\r\n");
    uart_send(" input: PB6 (TIM4_CH1)\r\n");
    uart_send(" type \"start\" to measure\r\n");
    uart_send(" type \"raw\"  to dump raw samples\r\n");
    uart_send("==================================\r\n");

    while (1) {
        has_cmd = 0;

        __disable_irq();
        if (g_rx_ready) {
            memcpy(cmd_copy, (const void *)g_rx_buf, RX_BUF_LEN);
            g_rx_len   = 0;
            g_rx_ready = 0;
            has_cmd    = 1;
        }
        __enable_irq();

        if (has_cmd) {
            handle_command((const char *)cmd_copy);
        }
    }
}

/* ========================================================================
 *  错误处理
 * ======================================================================== */
void Error_Handler(void)
{
    __disable_irq();
    while (1) {
        /* 停在这里：通常是时钟配置失败（晶振没起振） */
    }
}

#ifdef USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;
}
#endif