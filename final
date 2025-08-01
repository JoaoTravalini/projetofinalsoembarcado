/**
 ******************************************************************************
 * @file    main.c
 * @author  Seu Nome (Modificado)
 * @version V13.0
 * @date    22-Junho-2025
 * @brief   Sistema de Efeitos de Iluminação com Display LCD - Versão Refatorada
 ******************************************************************************
 */

#include "stm32f10x.h"
#include "cmsis_os.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

// ===================================================================
// 1. HARDWARE PIN MAPPING
// ===================================================================
// --- LEDs ---
#define LED1_PIN 0  // PA0
#define LED2_PIN 1  // PA1
#define LED3_PIN 2  // PA2
#define LED4_PIN 15 // PA15
#define LED5_PIN 8  // PA8
#define LED6_PIN 6  // PA6
#define LED7_PIN 5  // PA5
#define LED8_PIN 11 // PA11

// Array of LED pins for easy access
const uint8_t g_led_pins[8] = {
    LED1_PIN, LED2_PIN, LED3_PIN, LED4_PIN,
    LED5_PIN, LED6_PIN, LED7_PIN, LED8_PIN
};

// --- Switches (Buttons) ---
#define SW_Y_PIN 12 // PB12 (SW1)
#define SW_A_PIN 13 // PB13 (SW2)
#define SW_X_PIN 14 // PB14 (SW3)
#define SW_B_PIN 15 // PB15 (SW4)
#define SW_C_PIN 5  // PB5 (SW5)
#define SW_D_PIN 4  // PB4 (SW6)
#define SW_E_PIN 3  // PB3 (SW7)
#define SW_F_PIN 3  // PA3 (SW8)
#define SW_G_PIN 4  // PA4 (SW9)
#define SW_H_PIN 8  // PB8 (SW10)
#define SW_I_PIN 9  // PB9 (SW11)

// --- Additional Peripherals ---
#define POT_PIN 1   // PB1 (ADC Channel 9)
#define BUZZER_PIN 0 // PB0 (TIM3 Channel 3)

// --- LCD ---
#define LCD_RS_PIN 15  // PA15 (shared with LED4)
#define LCD_EN_PIN 12  // PA12
#define LCD_D4_PIN 8   // PA8 (shared with LED5)
#define LCD_D5_PIN 6   // PA6 (shared with LED6)
#define LCD_D6_PIN 5   // PA5 (shared with LED7)
#define LCD_D7_PIN 11  // PA11 (shared with LED8)

// ===================================================================
// 2. GLOBAL DEFINITIONS AND VARIABLES
// ===================================================================
#define MODE_PULSE    10
#define MODE_SCANNER  20
#define MODE_VUMETER  30

#define DEFAULT_DELAY 600
#define MIN_DELAY 100
#define MAX_DELAY 8000
#define CLICK_DEBOUNCE_TIME 300 // ms
#define POT_STABILITY_TIME 400 // ms to consider potentiometer stable

volatile uint8_t g_system_mode = MODE_PULSE;
volatile uint16_t g_pot_value = 0;
volatile uint8_t g_is_sound_on = 0; // Start muted
volatile uint16_t g_current_delay_ms = DEFAULT_DELAY;
volatile uint16_t g_target_delay_ms = DEFAULT_DELAY;
volatile uint16_t g_pending_delay_ms = DEFAULT_DELAY;
volatile uint32_t g_last_speed_click_tick = 0;
volatile uint8_t g_is_pot_speed_control_active = 0; // 0 = Inactive, 1 = Active
volatile uint16_t g_delay_before_pot_ms = DEFAULT_DELAY;

// Potentiometer stability control
volatile uint16_t g_last_stable_pot_value = 0;
volatile uint32_t g_last_pot_change_time = 0;
volatile uint8_t g_is_pot_stable = 1; // Start as stable

// Speed levels for potentiometer control
const uint16_t delay_levels[8] = { 2500, 2000, 1500, 1000, 600, 300, 150, 100 };

// LED state control
volatile uint32_t g_led_output_state = 0;
volatile uint32_t g_prev_led_output_state = 0xFFFFFFFF;

// LCD control
volatile uint8_t g_is_lcd_refresh_needed = 1;

// ===================================================================
// 3. FUNCTION AND THREAD PROTOTYPES
// ===================================================================
void initializePeripherals(void);
void ledFxThread(void const *argument);
void buttonReaderThread(void const *argument);
void adcReaderThread(void const *argument);
void buzzerControlThread(void const *argument);
void delaySmootherThread(void const *argument);
void lcdUpdateThread(void const *argument);

// LED helper functions
void displayVuMeterOnLeds(uint16_t value);
uint8_t calculateVuLevel(uint16_t adc_value);
void applyLedChanges(void);

// LCD helper functions
void lcdInit(void);
void lcdSendCommand(uint8_t cmd);
void lcdSendData(uint8_t data);
void lcdPrint(char *str);
void lcdSetCursor(uint8_t row, uint8_t col);
void lcdDelay(uint32_t count);
void lcdSendByte(uint8_t data, uint8_t is_data);
void lcdSendNibble(uint8_t data);
void lcdClear(void);
void displayVuLevelOnLcd(uint8_t level);

// ===================================================================
// 4. THREAD DEFINITIONS
// ===================================================================
osThreadDef(ledFxThread, osPriorityNormal, 1, 0);
osThreadDef(buttonReaderThread, osPriorityNormal, 1, 0);
osThreadDef(adcReaderThread, osPriorityNormal, 1, 0);
osThreadDef(buzzerControlThread, osPriorityNormal, 1, 0);
osThreadDef(delaySmootherThread, osPriorityNormal, 1, 0);
osThreadDef(lcdUpdateThread, osPriorityBelowNormal, 1, 0);

osThreadId id_led_fx_thread;
osThreadId id_button_reader_thread;
osThreadId id_adc_reader_thread;
osThreadId id_buzzer_control_thread;
osThreadId id_delay_smoother_thread;
osThreadId id_lcd_update_thread;

// ===================================================================
// 5. SYSTEM INITIALIZATION
// ===================================================================
void initializePeripherals() {
    // Enable clocks for GPIOA, GPIOB, AFIO, and ADC1
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN | RCC_APB2ENR_IOPBEN | RCC_APB2ENR_AFIOEN | RCC_APB2ENR_ADC1EN;
    // Enable clock for TIM3
    RCC->APB1ENR |= RCC_APB1ENR_TIM3EN;
    
    // Disable JTAG to free up PB3, PB4, PA15
    AFIO->MAPR |= AFIO_MAPR_SWJ_CFG_JTAGDISABLE;
    osDelay(50);

    // --- Configure LEDs (Port A) as Output ---
    GPIOA->CRL &= ~((0xF<<(4*0)) | (0xF<<(4*1)) | (0xF<<(4*2)) | (0xF<<(4*5)) | (0xF<<(4*6)) | (0xF<<(4*7)));
    GPIOA->CRH &= ~((0xF<<(4*(8-8))) | (0xF<<(4*(11-8))) | (0xF<<(4*(15-8))));
    GPIOA->CRL |= (3<<(4*0)) | (3<<(4*1)) | (3<<(4*2)) | (3<<(4*5)) | (3<<(4*6)) | (3<<(4*7));
    GPIOA->CRH |= (3<<(4*(8-8))) | (3<<(4*(11-8))) | (3<<(4*(15-8)));

    // --- Configure Buttons as Input with Pull-up ---
    // Port B (lower pins)
    GPIOB->CRL &= ~((0xF<<(4*SW_E_PIN)) | (0xF<<(4*SW_D_PIN)) | (0xF<<(4*SW_C_PIN)));
    GPIOB->CRL |= (8<<(4*SW_E_PIN)) | (8<<(4*SW_D_PIN)) | (8<<(4*SW_C_PIN));
    GPIOB->ODR |= (1<<SW_E_PIN) | (1<<SW_D_PIN) | (1<<SW_C_PIN);
    // Port B (higher pins)
    GPIOB->CRH &= ~((0xF<<(4*(SW_Y_PIN-8))) | (0xF<<(4*(SW_A_PIN-8))) | (0xF<<(4*(SW_X_PIN-8))) | (0xF<<(4*(SW_B_PIN-8))) | (0xF<<(4*(SW_H_PIN-8))) | (0xF<<(4*(SW_I_PIN-8))));
    GPIOB->CRH |= (8<<(4*(SW_Y_PIN-8))) | (8<<(4*(SW_A_PIN-8))) | (8<<(4*(SW_X_PIN-8))) | (8<<(4*(SW_B_PIN-8))) | (8<<(4*(SW_H_PIN-8))) | (8<<(4*(SW_I_PIN-8)));
    GPIOB->ODR |= (1<<SW_Y_PIN) | (1<<SW_A_PIN) | (1<<SW_X_PIN) | (1<<SW_B_PIN) | (1<<SW_H_PIN) | (1<<SW_I_PIN);
    // Port A
    GPIOA->CRL &= ~((0xF << (4*SW_F_PIN)) | (0xF << (4*SW_G_PIN)));
    GPIOA->CRL |= (8 << (4*SW_F_PIN)) | (8 << (4*SW_G_PIN));
    GPIOA->ODR |= (1 << SW_F_PIN) | (1 << SW_G_PIN);

    // --- Configure Potentiometer (PB1) and Buzzer (PB0) ---
    GPIOB->CRL &= ~((0xF<<(4*POT_PIN)) | (0xF<<(4*BUZZER_PIN)));
    GPIOB->CRL |= (0 << (4*POT_PIN));       // Analog Input for Potentiometer
    GPIOB->CRL |= (0xB << (4*BUZZER_PIN));   // Alternate function push-pull for Buzzer (50MHz)

    // --- Configure ADC1 ---
    ADC1->CR2 |= ADC_CR2_ADON; // Turn ADC on
    osDelay(1);
    ADC1->CR2 |= ADC_CR2_CAL; // Calibrate ADC
    while (ADC1->CR2 & ADC_CR2_CAL);
    ADC1->SQR3 = 9; // Set channel 9 (PB1) as the one to be converted

    // --- Configure Timer 3 for Buzzer (PWM) ---
    TIM3->PSC = 71; // Prescaler (Clock/(71+1))
    TIM3->CR1 |= TIM_CR1_ARPE; // Auto-reload preload enable
    TIM3->CCMR2 |= TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3M_2; // PWM mode 1
    TIM3->CCMR2 |= TIM_CCMR2_OC3PE; // Output compare 3 preload enable
    TIM3->ARR = 4000; // Period (determines frequency)
    TIM3->CCR3 = 0;   // Duty cycle 0% (starts muted)
    TIM3->CCER |= TIM_CCER_CC3E; // Enable channel 3
    TIM3->EGR |= TIM_EGR_UG;   // Update registers
    TIM3->CR1 &= ~TIM_CR1_CEN; // Initially disabled

    // --- Configure LCD Pins as Output ---
    // PA15 (RS)
    GPIOA->CRH &= ~(0xF << 28);
    GPIOA->CRH |= (0x3 << 28);
    // PA12 (EN)
    GPIOA->CRH &= ~(0xF << 16);
    GPIOA->CRH |= (0x3 << 16);
    // PA8 (D4)
    GPIOA->CRH &= ~0xF;
    GPIOA->CRH |= 0x3;
    // PA6 (D5)
    GPIOA->CRL &= ~(0xF << 24);
    GPIOA->CRL |= (0x3 << 24);
    // PA5 (D6)
    GPIOA->CRL &= ~(0xF << 20);
    GPIOA->CRL |= (0x3 << 20);
    // PA11 (D7)
    GPIOA->CRH &= ~(0xF << 12);
    GPIOA->CRH |= (0x3 << 12);
    
    // Turn off all LEDs initially
    GPIOA->BRR = 0xFFFF;
    g_prev_led_output_state = 0;
    g_led_output_state = 0;
    
    // Initialize LCD
    lcdInit();
    
    // Initial startup message
    lcdClear();
    lcdPrint("SISTEMA DE EFEITOS");
    lcdSetCursor(1, 0);
    lcdPrint("Inicializando...");
    osDelay(2500);
    
    // Set initial display state
    g_is_lcd_refresh_needed = 1;
    g_last_stable_pot_value = 0;
    g_last_pot_change_time = osKernelSysTick();
}

// ===================================================================
// 6. THREAD IMPLEMENTATIONS
// ===================================================================

void adcReaderThread(void const *argument) {
    (void)argument;
    static uint16_t last_read_value = 0;
    
    for (;;) {
        ADC1->CR2 |= ADC_CR2_ADON; // Start ADC conversion
        while (!(ADC1->SR & ADC_SR_EOC)); // Wait for End of Conversion
        uint16_t new_read_value = ADC1->DR;
        
        g_pot_value = new_read_value;
        
        // Check if the value has changed significantly to detect movement
        if (abs((int16_t)(new_read_value - last_read_value)) > 50) {
            g_last_pot_change_time = osKernelSysTick();
            g_is_pot_stable = 0;
            last_read_value = new_read_value;
        }
        // If it hasn't changed for a while, consider it stable
        else if (!g_is_pot_stable && (osKernelSysTick() - g_last_pot_change_time) > POT_STABILITY_TIME) {
            g_is_pot_stable = 1;
            g_last_stable_pot_value = new_read_value;
            g_is_lcd_refresh_needed = 1; // Signal LCD to update
        }
        
        osDelay(100);
    }
}

void buttonReaderThread(void const *argument) {
    (void)argument;
    uint32_t port_b_prev_state = 0xFFFFFFFF;
    uint32_t port_a_prev_state = 0xFFFFFFFF;

    for (;;) {
        uint32_t port_b_current_state = GPIOB->IDR;
        uint32_t port_a_current_state = GPIOA->IDR;

        // Mode selection buttons with LCD feedback
        if ((port_b_prev_state & (1 << SW_C_PIN)) && !(port_b_current_state & (1 << SW_C_PIN))) {
            g_system_mode = MODE_PULSE;
            lcdClear();
            lcdPrint("Novo Efeito:");
            lcdSetCursor(1, 0);
            lcdPrint("Efeito Pulsante");
            osDelay(1000);
            g_is_lcd_refresh_needed = 1;
        }
        if ((port_b_prev_state & (1 << SW_D_PIN)) && !(port_b_current_state & (1 << SW_D_PIN))) {
            g_system_mode = MODE_SCANNER;
            lcdClear();
            lcdPrint("Novo Efeito:");
            lcdSetCursor(1, 0);
            lcdPrint("Efeito Scanner");
            osDelay(1000);
            g_is_lcd_refresh_needed = 1;
        }
        if ((port_b_prev_state & (1 << SW_E_PIN)) && !(port_b_current_state & (1 << SW_E_PIN))) {
            g_system_mode = MODE_VUMETER;
            lcdClear();
            lcdPrint("Novo Efeito:");
            lcdSetCursor(1, 0);
            lcdPrint("Medidor VU");
            osDelay(1000);
            g_is_lcd_refresh_needed = 1;
        }
        
        // Sound toggle button
        if ((port_a_prev_state & (1 << SW_F_PIN)) && !(port_a_current_state & (1 << SW_F_PIN))) {
            g_is_sound_on = !g_is_sound_on;
            g_is_lcd_refresh_needed = 1;
        }

        uint8_t delay_changed_by_button = 0;
        // Potentiometer speed control toggle
        if ((port_b_prev_state & (1 << SW_B_PIN)) && !(port_b_current_state & (1 << SW_B_PIN))) {
            g_is_pot_speed_control_active = !g_is_pot_speed_control_active;
            if (g_is_pot_speed_control_active) {
                g_delay_before_pot_ms = g_pending_delay_ms;
            } else {
                g_pending_delay_ms = g_delay_before_pot_ms;
                delay_changed_by_button = 1;
            }
            g_is_lcd_refresh_needed = 1;
        }

        // Manual speed control buttons
        if ((port_b_prev_state & (1 << SW_Y_PIN)) && !(port_b_current_state & (1 << SW_Y_PIN))) { // Faster
            g_is_pot_speed_control_active = 0;
            g_pending_delay_ms /= 2;
            if (g_pending_delay_ms < MIN_DELAY) g_pending_delay_ms = MIN_DELAY;
            delay_changed_by_button = 1;
            g_is_lcd_refresh_needed = 1;
        }
        if ((port_b_prev_state & (1 << SW_A_PIN)) && !(port_b_current_state & (1 << SW_A_PIN))) { // Slower
            g_is_pot_speed_control_active = 0;
            g_pending_delay_ms *= 2;
            if (g_pending_delay_ms > MAX_DELAY) g_pending_delay_ms = MAX_DELAY;
            delay_changed_by_button = 1;
            g_is_lcd_refresh_needed = 1;
        }
        if ((port_b_prev_state & (1 << SW_X_PIN)) && !(port_b_current_state & (1 << SW_X_PIN))) { // Reset to default
            g_is_pot_speed_control_active = 0;
            g_pending_delay_ms = DEFAULT_DELAY;
            delay_changed_by_button = 1;
            g_is_lcd_refresh_needed = 1;
        }
        // Additional speed presets
        if ((port_a_prev_state & (1 << SW_G_PIN)) && !(port_a_current_state & (1 << SW_G_PIN))) {
            g_is_pot_speed_control_active = 0;
            g_pending_delay_ms = 500;
            delay_changed_by_button = 1;
            g_is_lcd_refresh_needed = 1;
        }
        if ((port_b_prev_state & (1 << SW_H_PIN)) && !(port_b_current_state & (1 << SW_H_PIN))) {
            g_is_pot_speed_control_active = 0;
            g_pending_delay_ms = 2000;
            delay_changed_by_button = 1;
            g_is_lcd_refresh_needed = 1;
        }
        if ((port_b_prev_state & (1 << SW_I_PIN)) && !(port_b_current_state & (1 << SW_I_PIN))) {
            g_is_pot_speed_control_active = 0;
            g_pending_delay_ms = 8000;
            delay_changed_by_button = 1;
            g_is_lcd_refresh_needed = 1;
        }

        if (delay_changed_by_button) {
            g_last_speed_click_tick = osKernelSysTick();
        }

        port_b_prev_state = port_b_current_state;
        port_a_prev_state = port_a_current_state;

        osDelay(20);
    }
}

void delaySmootherThread(void const *argument) {
    (void)argument;
    for (;;) {
        // If pot control is active, target delay is set by pot level
        if (g_is_pot_speed_control_active) {
            uint8_t level = calculateVuLevel(g_pot_value);
            if (level > 0) {
                g_target_delay_ms = delay_levels[level - 1];
            } else {
                g_target_delay_ms = MAX_DELAY;
            }
        } 
        // Otherwise, check if a pending delay from a button press should be applied
        else {
            if (g_last_speed_click_tick > 0) {
                if ((osKernelSysTick() - g_last_speed_click_tick) > CLICK_DEBOUNCE_TIME) {
                    g_target_delay_ms = g_pending_delay_ms;
                    g_last_speed_click_tick = 0; // Reset tick to apply only once
                }
            }
        }

        // Smoothly transition from current delay to target delay
        if (g_current_delay_ms != g_target_delay_ms) {
            int32_t diff = g_target_delay_ms - g_current_delay_ms;
            int32_t step = diff / 48; // Smoothing factor; smaller is slower

            if (step == 0) {
                step = (diff > 0) ? 1 : -1;
            }
            g_current_delay_ms += step;
            g_is_lcd_refresh_needed = 1;
        }
        osDelay(15);
    }
}

void buzzerControlThread(void const *argument) {
    (void)argument;
    // Frequencies for C4 to C5 notes. F_out = 1,000,000 / ARR
    const uint16_t tone_frequencies[] = { 3822, 3405, 3033, 2863, 2551, 2272, 2024, 1911 };
    uint8_t prev_level = 0;
	
    for (;;) {
        // Buzzer is only active if sound is on AND in VU Meter mode
        if (g_is_sound_on && (g_system_mode == MODE_VUMETER)) {
            uint8_t current_level = calculateVuLevel(g_pot_value);
            if (current_level > 0) {
                // If level changed, update frequency
                if (current_level != prev_level) { 
                    TIM3->ARR = tone_frequencies[current_level - 1];
                    TIM3->CCR3 = TIM3->ARR / 2; // 50% duty cycle for the tone
                    prev_level = current_level;
                }
                TIM3->CR1 |= TIM_CR1_CEN; // Turn timer on
            } else {
                TIM3->CR1 &= ~TIM_CR1_CEN; // Turn timer off for level 0
                prev_level = 0;
            }
        } else {
            TIM3->CR1 &= ~TIM_CR1_CEN; // Ensure timer is off if sound is disabled or not in VU mode
            prev_level = 0;
        }
        osDelay(50);
    }
}

void ledFxThread(void const *argument) {
    (void)argument;
    const uint32_t OUTER_LEDS = (1<<LED1_PIN)|(1<<LED8_PIN)|(1<<LED2_PIN)|(1<<LED7_PIN);
    const uint32_t INNER_LEDS = (1<<LED3_PIN)|(1<<LED6_PIN)|(1<<LED4_PIN)|(1<<LED5_PIN);
    
    int8_t scanner_pos = 0;
    int8_t scanner_dir = 1;

    // Initial delay to allow system to stabilize
    osDelay(3000);

    for (;;) {
        switch (g_system_mode) {
            case MODE_PULSE:
                g_led_output_state = OUTER_LEDS;
                applyLedChanges();
                osDelay(g_current_delay_ms);
                
                g_led_output_state = INNER_LEDS;
                applyLedChanges();
                osDelay(g_current_delay_ms);
                break;
                
            case MODE_SCANNER:
                g_led_output_state = (1 << g_led_pins[scanner_pos]);
                applyLedChanges();

                scanner_pos += scanner_dir;
                if (scanner_pos >= 7 || scanner_pos <= 0) {
                    scanner_dir *= -1; // Reverse direction
                }
                osDelay(g_current_delay_ms);
                break;
                
            case MODE_VUMETER:
                displayVuMeterOnLeds(g_pot_value);
                osDelay(50); // Fast refresh rate for responsiveness
                break;
        }
    }
}

void lcdUpdateThread(void const *argument) {
    (void)argument;
    char text_buffer[17];
    static uint8_t last_mode_displayed = 0;
    static uint16_t last_delay_displayed = 0;
    static uint8_t last_sound_state_displayed = 0;
    static uint8_t last_pot_mode_displayed = 0;
    static uint8_t last_vu_level_displayed = 0;
    
    for (;;) {
        uint8_t update_is_required = g_is_lcd_refresh_needed;
        
        // Specific check for VU meter mode to update on level change
        if (g_system_mode == MODE_VUMETER) {
            uint8_t current_level = calculateVuLevel(g_pot_value);
            if (current_level != last_vu_level_displayed) {
                update_is_required = 1;
                last_vu_level_displayed = current_level;
            }
        }
        // General check for changes in other modes
        else {
            if (last_mode_displayed != g_system_mode || 
                last_delay_displayed != g_current_delay_ms || 
                last_sound_state_displayed != g_is_sound_on ||
                last_pot_mode_displayed != g_is_pot_speed_control_active) {
                update_is_required = 1;
            }
        }
        
        if (update_is_required) {
            // Update the first line: Mode Name
            lcdSetCursor(0, 0);
            switch (g_system_mode) {
                case MODE_PULSE:   lcdPrint("Efeito: Pulsante "); break;
                case MODE_SCANNER: lcdPrint("Efeito: Scanner  "); break;
                case MODE_VUMETER: lcdPrint("Efeito: Medidor VU"); break;
            }
            
            // Update the second line: Status
            lcdSetCursor(1, 0);
            if (g_system_mode == MODE_VUMETER) {
                displayVuLevelOnLcd(last_vu_level_displayed);
            } else {
                snprintf(text_buffer, 17, "Velo:%04dms T:%s", 
                        g_current_delay_ms, 
                        g_is_sound_on ? "ON " : "OFF");
                lcdPrint(text_buffer);
            }
            
            // Update last known states
            last_mode_displayed = g_system_mode;
            last_delay_displayed = g_current_delay_ms;
            last_sound_state_displayed = g_is_sound_on;
            last_pot_mode_displayed = g_is_pot_speed_control_active;
            g_is_lcd_refresh_needed = 0; // Reset refresh flag
        }
        osDelay(200);
    }
}

// ===================================================================
// 7. LED HELPER FUNCTIONS
// ===================================================================

void applyLedChanges(void) {
    if (g_led_output_state != g_prev_led_output_state) {
        GPIOA->BRR = 0xFFFF; // Clear all relevant pins
        GPIOA->BSRR = g_led_output_state; // Set the new state
        g_prev_led_output_state = g_led_output_state;
    }
}

uint8_t calculateVuLevel(uint16_t adc_value) {
    const uint16_t adc_step = 4096 / 8;
    if (adc_value >= adc_step * 7) return 8;
    if (adc_value >= adc_step * 6) return 7;
    if (adc_value >= adc_step * 5) return 6;
    if (adc_value >= adc_step * 4) return 5;
    if (adc_value >= adc_step * 3) return 4;
    if (adc_value >= adc_step * 2) return 3;
    if (adc_value >= adc_step * 1) return 2;
    if (adc_value > 20) return 1; // Small threshold to avoid noise at 0
    return 0;
}

void displayVuMeterOnLeds(uint16_t value) {
    uint8_t level = calculateVuLevel(value);
    g_led_output_state = 0;
    if (level > 0) {
        for (uint8_t i = 0; i < level; i++) {
            g_led_output_state |= (1 << g_led_pins[i]);
        }
    }
    applyLedChanges();
}

// ===================================================================
// 8. LCD DRIVER FUNCTIONS
// ===================================================================

void lcdDelay(uint32_t count) {
    for (volatile uint32_t i = 0; i < count; i++);
}

void lcdSendNibble(uint8_t nibble_data) {
    // Clear data bits first
    GPIOA->BRR = (1 << LCD_D4_PIN) | (1 << LCD_D5_PIN) | (1 << LCD_D6_PIN) | (1 << LCD_D7_PIN);
    
    // Set new data bits
    if (nibble_data & 0x01) GPIOA->BSRR = (1 << LCD_D4_PIN);
    if (nibble_data & 0x02) GPIOA->BSRR = (1 << LCD_D5_PIN);
    if (nibble_data & 0x04) GPIOA->BSRR = (1 << LCD_D6_PIN);
    if (nibble_data & 0x08) GPIOA->BSRR = (1 << LCD_D7_PIN);
    
    // Pulse the Enable pin
    GPIOA->BSRR = (1 << LCD_EN_PIN);
    lcdDelay(1000);
    GPIOA->BRR = (1 << LCD_EN_PIN);
    lcdDelay(1000);
}

void lcdSendByte(uint8_t data, uint8_t is_data) {
    if (is_data) {
        GPIOA->BSRR = (1 << LCD_RS_PIN); // Data mode
    } else {
        GPIOA->BRR = (1 << LCD_RS_PIN);  // Command mode
    }
    
    lcdSendNibble(data >> 4);     // Send higher nibble
    lcdSendNibble(data & 0x0F);   // Send lower nibble
    lcdDelay(2000);
}

void lcdSendCommand(uint8_t cmd) {
    lcdSendByte(cmd, 0);
}

void lcdSendData(uint8_t data) {
    lcdSendByte(data, 1);
}

void lcdPrint(char *str) {
    while (*str) {
        lcdSendData(*str++);
    }
}

void lcdSetCursor(uint8_t row, uint8_t col) {
    uint8_t address = (row == 0) ? (0x80 + col) : (0xC0 + col);
    lcdSendCommand(address);
}

void lcdClear(void) {
    lcdSendCommand(0x01); // Clear display command
    lcdDelay(2000);
}

void displayVuLevelOnLcd(uint8_t level) {
    char buffer[17];
    // Display the numerical level and a graphical bar
    snprintf(buffer, 17, "Nivel: %d ", level);
    uint8_t pos = strlen(buffer);
    for (uint8_t i = 0; i < 8; i++) {
        if (pos < 16) {
           buffer[pos++] = (i < level) ? 0xFF : '-'; // Use full block character for the bar
        }
    }
    buffer[pos] = '\0';
    lcdPrint(buffer);
}

void lcdInit(void) {
    // Initial long delay for LCD power-up stabilization
    lcdDelay(50000);
    
    // Initialization sequence for 4-bit mode
    lcdSendNibble(0x03);
    lcdDelay(5000);
    lcdSendNibble(0x03);
    lcdDelay(200);
    lcdSendNibble(0x03);
    lcdDelay(200);
    lcdSendNibble(0x02); // Switch to 4-bit interface
    lcdDelay(200);
    
    // Final display configuration
    lcdSendCommand(0x28); // 4-bit mode, 2 lines, 5x8 font
    lcdSendCommand(0x0C); // Display ON, cursor OFF
    lcdSendCommand(0x06); // Entry mode: increment cursor, no display shift
    lcdClear();
}

// ===================================================================
// 9. MAIN FUNCTION
// ===================================================================
int main(void) {
    osKernelInitialize();
    initializePeripherals();

    // Create all threads
    id_led_fx_thread = osThreadCreate(osThread(ledFxThread), NULL);
    id_button_reader_thread = osThreadCreate(osThread(buttonReaderThread), NULL);
    id_adc_reader_thread = osThreadCreate(osThread(adcReaderThread), NULL);
    id_buzzer_control_thread = osThreadCreate(osThread(buzzerControlThread), NULL);
    id_delay_smoother_thread = osThreadCreate(osThread(delaySmootherThread), NULL);
    id_lcd_update_thread = osThreadCreate(osThread(lcdUpdateThread), NULL);
    
    osKernelStart();
    while (1) {}
}