#include "stm32f4xx_hal.h"
#include <stdio.h>

#define RELAY_PORT    GPIOB
#define RELAY_PIN     GPIO_PIN_0
#define CONTACT_PORT  GPIOB
#define CONTACT_PIN   GPIO_PIN_1

#define N_MEAS        10
#define RELAY_ON      GPIO_PIN_RESET   
#define RELAY_OFF     GPIO_PIN_SET

static UART_HandleTypeDef huart1;
static TIM_HandleTypeDef  htim2;

volatile uint8_t  armed      = 0;   
volatile uint32_t edge_count = 0;   
volatile uint32_t t_first    = 0;   

typedef struct
{
    uint32_t sum;
    uint32_t min;
    uint32_t max;
    int      count;
} Stats;

static void GPIO_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    HAL_GPIO_WritePin(RELAY_PORT, RELAY_PIN, RELAY_OFF);
    g.Pin   = RELAY_PIN;
    g.Mode = GPIO_MODE_OUTPUT_OD;
    g.Pull  = GPIO_NOPULL;
    g.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(RELAY_PORT, &g);

    g.Pin  = CONTACT_PIN;
    g.Mode = GPIO_MODE_IT_RISING_FALLING;
    g.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(CONTACT_PORT, &g);

    HAL_NVIC_SetPriority(EXTI1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(EXTI1_IRQn);
}

static void UART1_Init(void)
{
    GPIO_InitTypeDef g = {0};

    __HAL_RCC_USART1_CLK_ENABLE();

    g.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
    g.Mode      = GPIO_MODE_AF_PP;
    g.Pull      = GPIO_NOPULL;
    g.Speed     = GPIO_SPEED_FREQ_VERY_HIGH;
    g.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &g);

    huart1.Instance          = USART1;
    huart1.Init.BaudRate     = 115200;
    huart1.Init.WordLength   = UART_WORDLENGTH_8B;
    huart1.Init.StopBits     = UART_STOPBITS_1;
    huart1.Init.Parity       = UART_PARITY_NONE;
    huart1.Init.Mode         = UART_MODE_TX_RX;
    huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
    huart1.Init.OverSampling = UART_OVERSAMPLING_16;
    HAL_UART_Init(&huart1);
}

static void TIM2_Init(void)
{
    __HAL_RCC_TIM2_CLK_ENABLE();

    htim2.Instance           = TIM2;
    htim2.Init.Prescaler     = (SystemCoreClock / 1000000U) - 1; 
    htim2.Init.CounterMode   = TIM_COUNTERMODE_UP;
    htim2.Init.Period        = 0xFFFFFFFF;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    HAL_TIM_Base_Init(&htim2);
    HAL_TIM_Base_Start(&htim2);
}

int _write(int fd, char *ptr, int len)
{
    (void)fd;
    HAL_UART_Transmit(&huart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

void SysTick_Handler(void)
{
    HAL_IncTick();
}

void EXTI1_IRQHandler(void)
{
    HAL_GPIO_EXTI_IRQHandler(CONTACT_PIN);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
    if (GPIO_Pin == CONTACT_PIN && armed)
    {
        if (edge_count == 0)
        {
            t_first = __HAL_TIM_GET_COUNTER(&htim2);  
        }
        edge_count++; 
    }
}

static int measure_us(GPIO_PinState coil_level, uint32_t *result_us)
{
    edge_count = 0;
    armed = 1;

    uint32_t t0 = __HAL_TIM_GET_COUNTER(&htim2); 
    HAL_GPIO_WritePin(RELAY_PORT, RELAY_PIN, coil_level);

    uint32_t started = HAL_GetTick();
    while (edge_count == 0)  
    {
        if (HAL_GetTick() - started > 200)
        {
            armed = 0;
            return -1;
        }
    }

    *result_us = t_first - t0;                 
    return 0;
}

static void stats_add(Stats *s, uint32_t us)
{
    s->sum += us;
    if (us < s->min) s->min = us;
    if (us > s->max) s->max = us;
    s->count++;
}

static void print_ms(const char *label, uint32_t us)
{
    printf("%s%lu.%03lu ms", label,
           (unsigned long)(us / 1000), (unsigned long)(us % 1000));
}

static void print_stats(const char *name, const Stats *s)
{
    if (s->count == 0)
    {
        printf("%s: no data\r\n", name);
        return;
    }
    printf("%s (%d/%d ok): ", name, s->count, N_MEAS);
    print_ms("avg ", s->sum / s->count);
    print_ms(", min ", s->min);
    print_ms(", max ", s->max);
    printf("\r\n");
}

static void run_one(const char *name, int n, GPIO_PinState level, Stats *s)
{
    uint32_t us;

    if (measure_us(level, &us) == 0)
    {
        HAL_Delay(50);   
        armed = 0;                     

        stats_add(s, us);
        printf("%s #%d: ", name, n);
        print_ms("", us);
        printf(", bounces: %lu\r\n", (unsigned long)(edge_count - 1));
    }
    else
    {
        printf("%s #%d: timeout (no contact edge)\r\n", name, n);
    }
    HAL_Delay(200);     
}

int main(void)
{
    HAL_Init();
    GPIO_Init();
    UART1_Init();
    TIM2_Init();

    Stats on  = {0, 0xFFFFFFFF, 0, 0};
    Stats off = {0, 0xFFFFFFFF, 0, 0};

    HAL_Delay(500);

    for (int i = 0; i < 4; i++)
{
    HAL_GPIO_WritePin(RELAY_PORT, RELAY_PIN, (i % 2) ? RELAY_OFF : RELAY_ON);
    HAL_Delay(1000);
    printf("coil=%s, PB1=%d\r\n", (i % 2) ? "OFF" : "ON ",
           HAL_GPIO_ReadPin(CONTACT_PORT, CONTACT_PIN));
}

    printf("\r\n=== Relay timing, %d measurements ===\r\n", N_MEAS);

    for (int i = 1; i <= N_MEAS; i++)
    {
        run_one("ON ",  i, RELAY_ON,  &on);
        run_one("OFF",  i, RELAY_OFF, &off);
    }

    printf("--- Results ---\r\n");
    print_stats("Operate (ON) ", &on);
    print_stats("Release (OFF)", &off);

    while (1)
    {
    }
}
