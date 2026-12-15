/**
 * ******************************************************************************
 * @file    main.c
 * @author  Embedded Systems Engineer
 * @brief   STM32F407 Bare-Metal DC Motor Controller Using L298N
 *          Target: STM32F407 Discovery / Custom Board (72MHz SysClk)
 * ******************************************************************************
 */

#include "stm32f4xx.h"
#include <stdint.h>
#include <stdbool.h>

/* ==========================================================================
 * 1. MACROS & CONSTANTS
 * ==========================================================================
 */
#define ARR_VAL          3599U // Auto-Reload Register value for 20 kHz PWM @ 72 MHz timer clock
#define DEBOUNCE_MS      20U   // Button debounce interval
#define DOUBLE_CLICK_MS  500U  // Double-click detection window
#define LONG_PRESS_MS    500U  // Long-press detection threshold

/* Motor States / Modes */
typedef enum {
    MOTOR_STOPPED = 0,
    MOTOR_CONTINUOUS_90,
    MOTOR_DISTURBANCE_PATTERN
} MotorMode_t;

/* ==========================================================================
 * 2. LIVE EXPRESSIONS / DEBUG VARIABLES (Section 7)
 * ==========================================================================
 */
volatile uint8_t  debug_rawPressed       = 0;
volatile uint8_t  debug_stablePressed    = 0;
volatile uint8_t  debug_clickPending     = 0;
volatile uint8_t  debug_secondPress      = 0;
volatile uint8_t  debug_longPressHandled = 0;
volatile uint32_t debug_pressStartTime   = 0;
volatile uint32_t debug_msTicks          = 0;
volatile uint32_t motorMode              = MOTOR_STOPPED;
volatile uint32_t debug_pwmDuty          = 0;
volatile uint32_t debug_patternIndex     = 0;
volatile uint32_t debug_TIM3_CCR1        = 0;
volatile uint32_t debug_TIM3_ARR         = 0;

/* ==========================================================================
 * 3. FUNCTION PROTOTYPES
 * ==========================================================================
 */
void Clock_Init_72MHz(void);
void GPIO_Init(void);
void TIM3_PWM_Init(void);
void SysTick_Init(void);
void Motor_SetPWM(uint32_t duty_cycle_percent);
void Button_Task(void);
void Motor_Task(void);
uint32_t Get_Ticks(void);

/* ==========================================================================
 * 4. SYSTEM INITIALIZATION FUNCTIONS
 * ==========================================================================
 */

/**
 * @brief Configures System Clock to 72MHz using HSI (High-Speed Internal) 16MHz
 *        PLL (Phase-Locked Loop) configuration:
 *        VCO input = HSI / M = 16MHz / 16 = 1MHz
 *        VCO output = VCO input * N = 1MHz * 144 = 144MHz
 *        SYSCLK = VCO output / P = 144MHz / 2 = 72MHz
 *        APB1 Prescaler = 2 (APB1 = 36MHz, APB1 Timer Clock = 72MHz)
 *        APB2 Prescaler = 1 (APB2 = 72MHz)
 */
void Clock_Init_72MHz(void) {
    // Enable HSI and wait for it to be ready
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY));

    // Enable Power Controller (PWR) clock
    RCC->APB1ENR |= RCC_APB1ENR_PWREN;

    // Set Flash Latency (2 wait states for 72 MHz @ 3.3V)
    FLASH->ACR &= ~FLASH_ACR_LATENCY;
    FLASH->ACR |= FLASH_ACR_LATENCY_2WS;

    // Configure PLL parameters:
    // M = 16, N = 144, P = 2 (Represented by '00' in register), Source = HSI
    RCC->PLLCFGR = (16 << RCC_PLLCFGR_PLLM_Pos) |
                   (144 << RCC_PLLCFGR_PLLN_Pos) |
                   (0 << RCC_PLLCFGR_PLLP_Pos)   |
                   RCC_PLLCFGR_PLLSRC_HSI;

    // Enable PLL and wait for lock
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY));

    // Configure Bus Prescalers
    RCC->CFGR &= ~RCC_CFGR_HPRE;  // AHB Prescaler = 1 (SYSCLK = 72MHz)
    RCC->CFGR |= RCC_CFGR_PPRE1_DIV2; // APB1 Prescaler = 2 (APB1 = 36MHz, APB1 Timer = 72MHz)
    RCC->CFGR |= RCC_CFGR_PPRE2_DIV1; // APB2 Prescaler = 1 (APB2 = 72MHz)

    // Select PLL as system clock source
    RCC->CFGR &= ~RCC_CFGR_SW;
    RCC->CFGR |= RCC_CFGR_SW_PLL;
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL);
}

/**
 * @brief Configures I/O Pins for L298N Interface and Pushbutton Input
 */
void GPIO_Init(void) {
    // Enable GPIOA and GPIOB Clocks in AHB1ENR (AHB1 Peripheral Clock Enable Register)
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOAEN | RCC_AHB1ENR_GPIOBEN;

    /* --- Pushbutton Init (PB0) --- */
    /* --- Onboard User Pushbutton Init (PA0) --- */

    // PA0: Input mode
    GPIOA->MODER &= ~GPIO_MODER_MODER0;

    // Enable internal pull-down
    GPIOA->PUPDR &= ~GPIO_PUPDR_PUPDR0;
    GPIOA->PUPDR |= GPIO_PUPDR_PUPDR0_1;
    /* --- L298N Channel B Control Init --- */
    // PA7 -> IN3 (Direction Pin 1) -> Output Mode (01)
    GPIOA->MODER &= ~GPIO_MODER_MODER7;
    GPIOA->MODER |= GPIO_MODER_MODER7_0;

    // PB1 -> IN4 (Direction Pin 2) -> Output Mode (01)
    GPIOB->MODER &= ~GPIO_MODER_MODER1;
    GPIOB->MODER |= GPIO_MODER_MODER1_0;

    // Default state: Keep outputs Low (Motor Safe/Coast state)
    GPIOA->BSRR = GPIO_BSRR_BR7;
    GPIOB->BSRR = GPIO_BSRR_BR1;

    /* --- PWM Pin Config (PA6) -> TIM3_CH1 --- */
    GPIOA->MODER &= ~GPIO_MODER_MODER6;
    GPIOA->MODER |= GPIO_MODER_MODER6_1;     // Alternate Function Mode (10)

    // Map PA6 to Alternate Function 2 (TIM3)
    GPIOA->AFR[0] &= ~(0xF << (6 * 4));      // Clear pin 6 AF configuration
    GPIOA->AFR[0] |= (2U << (6 * 4));        // Set AF2 (0010) for pin 6
}

/**
 * @brief Configures Timer 3 Channel 1 for 20 kHz PWM Generation
 */
void TIM3_PWM_Init(void) {
    // Enable TIM3 peripheral clock (APB1 Timer Clock = 72MHz)
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;

    // Prescaler = 0 -> Timer counts at 72 MHz
    TIM3->PSC = 0;

    // ARR = 3599 -> PWM frequency = 72,000,000 / (3599 + 1) = 20,000 Hz (20 kHz)
    TIM3->ARR = ARR_VAL;
    debug_TIM3_ARR = ARR_VAL;

    // Configure Channel 1 to PWM Mode 1 (OC1M = 110) & Enable Output Preload (OC1PE = 1)
    TIM3->CCMR1 &= ~TIM_CCMR1_OC1M;
    TIM3->CCMR1 |= (6U << TIM_CCMR1_OC1M_Pos) | TIM_CCMR1_OC1PE;

    // Set Output Polarity to Active High (CC1P = 0) & Enable Channel 1 Output (CC1E = 1)
    TIM3->CCER &= ~TIM_CCER_CC1P;
    TIM3->CCER |= TIM_CCER_CC1E;

    // Initialize Duty Cycle to 0%
    TIM3->CCR1 = 0;
    debug_TIM3_CCR1 = 0;

    // Enable Timer 3 Counter
    TIM3->CR1 |= TIM_CR1_CEN;
}

/**
 * @brief Configures the SysTick timer to trigger an interrupt every 1 millisecond
 */
void SysTick_Init(void) {
    // System Clock (72MHz) / 1000 = 72,000 cycles for 1 ms
    SysTick->LOAD = (72000000U / 1000U) - 1U;
    SysTick->VAL  = 0U; // Clear current value register

    // Select Processor Clock Source, Enable Interrupt, Enable Counter
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk   |
                    SysTick_CTRL_ENABLE_Msk;
}

/* ==========================================================================
 * 5. INTERRUPT HANDLERS
 * ==========================================================================
 */
void SysTick_Handler(void) {
    debug_msTicks++;
}

uint32_t Get_Ticks(void) {
    return debug_msTicks;
}

/* ==========================================================================
 * 6. MOTOR & SYSTEM LOGIC FUNCTIONS
 * ==========================================================================
 */

/**
 * @brief Configures H-Bridge Direction and PWM Duty Cycle
 */
void Motor_SetPWM(uint32_t duty_cycle_percent) {
    if (duty_cycle_percent > 100) {
        duty_cycle_percent = 100;
    }

    debug_pwmDuty = duty_cycle_percent;

    if (duty_cycle_percent == 0) {
        // Coast / Stop condition (Both direction inputs LOW)
        GPIOA->BSRR = GPIO_BSRR_BR7;
        GPIOB->BSRR = GPIO_BSRR_BR1;
        TIM3->CCR1 = 0;
    } else {
        // Forward direction: IN3 = High (PA7), IN4 = Low (PB1)
        GPIOA->BSRR = GPIO_BSRR_BS7;
        GPIOB->BSRR = GPIO_BSRR_BR1;

        // ARR calculation: CCR1 = ((ARR + 1) * Duty) / 100
        uint32_t ccr_value = ((ARR_VAL + 1) * duty_cycle_percent) / 100;
        TIM3->CCR1 = ccr_value;
    }
    debug_TIM3_CCR1 = TIM3->CCR1;
}

/**
 * @brief Non-blocking State Machine for Debouncing and Button Timing Logic
 */
void Button_Task(void) {
    static uint32_t lastDebounceTime = 0;
    static uint8_t  lastRawState     = 1; // Pull-up active (1 = unpressed)
    static uint8_t  buttonState      = 1; // Debounced state
    static uint32_t lastReleaseTime  = 0;

    // 1. Read raw active-low input pin (PB0)
    // Read onboard button on PA0 (active-high)
    uint8_t rawRead = (GPIOA->IDR & GPIO_IDR_IDR_0) ? 0U : 1U;

    debug_rawPressed = !rawRead;

    // 2. Software Debouncing
    if (rawRead != lastRawState) {
        lastDebounceTime = Get_Ticks();
        lastRawState = rawRead;
    }

    if ((Get_Ticks() - lastDebounceTime) >= DEBOUNCE_MS) {
        if (rawRead != buttonState) {
            buttonState = rawRead;
            debug_stablePressed = !buttonState;

            if (buttonState == 0) {
                // Button Pressed Event
                debug_pressStartTime = Get_Ticks();
                debug_longPressHandled = 0;
            } else {
                // Button Released Event
                uint32_t pressDuration = Get_Ticks() - debug_pressStartTime;

                if (pressDuration < LONG_PRESS_MS) {
                    if (debug_clickPending) {
                        // Double click registered
                        motorMode = MOTOR_DISTURBANCE_PATTERN;
                        debug_clickPending = 0;
                        debug_secondPress = 1;
                    } else {
                        // First click registered, wait for second click window
                        debug_clickPending = 1;
                        lastReleaseTime = Get_Ticks();
                        debug_secondPress = 0;
                    }
                }
            }
        }
    }

    // 3. Handle Ongoing Long Press State (While holding down)
    if (buttonState == 0 && !debug_longPressHandled) {
        if ((Get_Ticks() - debug_pressStartTime) >= LONG_PRESS_MS) {
            motorMode = MOTOR_STOPPED;
            debug_longPressHandled = 1;
            debug_clickPending = 0; // Cancel pending double click sequence
        }
    }

    // 4. Double-click Window Timeout Handler (Single-click confirmed)
    if (debug_clickPending && ((Get_Ticks() - lastReleaseTime) >= DOUBLE_CLICK_MS)) {
        motorMode = MOTOR_CONTINUOUS_90;
        debug_clickPending = 0;
    }
}

/**
 * @brief Executes Motor Speed/Disturbance Schedules Non-blockingly
 */
void Motor_Task(void) {
    static MotorMode_t activeMode = MOTOR_STOPPED;
    static uint32_t modeTimer = 0;

    // Disturbance PWM sequence list: Duty Cycles and Duration (1 second each)
    static const uint32_t pattern_duty[4] = {90, 70, 65, 80};

    // State initialization transition handling
    if (motorMode != activeMode) {
        activeMode = (MotorMode_t)motorMode;
        modeTimer = Get_Ticks();
        debug_patternIndex = 0;

        if (activeMode == MOTOR_STOPPED) {
            Motor_SetPWM(0);
        } else if (activeMode == MOTOR_CONTINUOUS_90) {
            Motor_SetPWM(90);
        } else if (activeMode == MOTOR_DISTURBANCE_PATTERN) {
            Motor_SetPWM(pattern_duty[0]);
        }
    }

    // Non-blocking loop update for Disturbance Mode
    if (activeMode == MOTOR_DISTURBANCE_PATTERN) {
        if ((Get_Ticks() - modeTimer) >= 1000) { // 1000ms Step duration
            modeTimer = Get_Ticks();
            debug_patternIndex = (debug_patternIndex + 1) % 4;
            Motor_SetPWM(pattern_duty[debug_patternIndex]);
        }
    }
}

/* ==========================================================================
 * 7. SYSTEM MAIN ENTRY POINT
 * ==========================================================================
 */
int main(void) {
    // Initialize System
    Clock_Init_72MHz();
    GPIO_Init();
    TIM3_PWM_Init();
    SysTick_Init();

    // Main Execution Loop
    while (1) {
        Button_Task();
        Motor_Task();
    }
}
