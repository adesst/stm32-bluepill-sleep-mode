Introduction
============

My STM32 somehow got __WFI(); which turn down the CPU clock
to enter the sleep mode causing the board is un-connectable
or simply "bricked" since it got traps at the early sleep mode.

Solution
========

Find your STM32, mine is at (since i am using eclipse based IDE), Stm32CubeIDE.2.1.1

```$ pwd
/opt/st/stm32cubeide_2.1.1/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.linux64_2.2.400.202601091506/tools/bin
$ cd /opt/st/stm32cubeide_2.1.1/plugins/com.st.stm32cube.ide.mcu.externaltools.cubeprogrammer.linux64_2.2.400.202601091506/tools/bin
$ ./STM32_Programmer_CLI -c port=SWD -e all
```
The command simple wipe everything in the Flash memory.

The Code that "traps" the sleep
===============================

```#include <stdint.h>
#include "stm32f1xx.h" // Replace with your specific CMSIS register definitions header

#if !defined(__SOFT_FP__) && defined(__ARM_FP)
  #warning "FPU is not initialized, but the project is compiling for an FPU. Please initialize the FPU before use."
#endif

// State definitions for our IR State Machine
typedef enum {
    IR_STATE_IDLE,
    IR_STATE_LEADER,
    IR_STATE_DATA
} ir_state_t;

volatile ir_state_t ir_state  = IR_STATE_IDLE;
volatile uint32_t ir_raw_data = 0;
volatile uint8_t bit_count    = 0;
volatile uint8_t data_ready   = 0;

void System_Timer_Cfg(void){
    // Enable HSE (External 8MHz Crystal)
    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY)); // Wait until HSE is stable

    // Configure Flash Latency (Critical for 72MHz)
    // FLASH_ACR_LATENCY_2 = 2 Wait States (required for 48MHz < SYSCLK <= 72MHz)
    FLASH->ACR |= FLASH_ACR_LATENCY_2;

    // Configure PLL: Source = HSE, Multiplier = 9 (8MHz * 9 = 72MHz)
    // Clear PLL source and multiplier bits first
    RCC->CFGR &= ~(RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL);

    // Set HSE as source and MUL9
    RCC->CFGR |=  (RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL9);

    // Configure Bus Prescalers
    // HCLK (AHB) = SYSCLK / 1  (72MHz)
    // PCLK1 (APB1) = HCLK / 2  (36MHz - Max for APB1)
    // PCLK2 (APB2) = HCLK / 1  (72MHz)
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1;  // AHB Prescaler
    RCC->CFGR |= RCC_CFGR_PPRE1_DIV2; // APB1 Prescaler
    RCC->CFGR |= RCC_CFGR_PPRE2_DIV1; // APB2 Prescaler

    // Enable PLL
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)); // Wait until PLL is locked

    // Switch System Clock to PLL
    RCC->CFGR &= ~RCC_CFGR_SW;      // Clear bits
    RCC->CFGR |= RCC_CFGR_SW_PLL;   // Select PLL as System Clock
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL); // Wait for switch
}

void ir_init(void) {
    // Enable Clocks for GPIOA and TIM2
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    // Configure TIM2 for Input Capture on Channel 1 (PA0)
    TIM2->PSC = 72 - 1;   // 72MHz / 72 = 1MHz -> 1 tick = 1 microsecond
    TIM2->ARR = 0xFFFF;   // Max auto-reload value

    // Configure CC1 channel as input, mapped on TI1
    TIM2->CCMR1 &= ~TIM_CCMR1_CC1S;
    TIM2->CCMR1 |= TIM_CCMR1_CC1S_0; // 01: CC1 channel is configured as input

    // Configure filter and polarity (Falling edge trigger by default, CC1P = 1)
    TIM2->CCER |= TIM_CCER_CC1P;     // Capture on falling edge
    TIM2->CCER |= TIM_CCER_CC1E;     // Enable Capture

    // Writing 0 to the SR register clears all event flags.
    TIM2->SR = 0;

    // Enable Interrupts
    TIM2->DIER |= TIM_DIER_CC1IE;    // Enable Capture 1 Interrupt
    NVIC_EnableIRQ(TIM2_IRQn);       // Enable TIM2 IRQ in NVIC

    // Start Timer
    TIM2->CR1 |= TIM_CR1_CEN;
}

void TIM2_IRQHandler(void) {
    // Check if the capture interrupt flag is set
    if (TIM2->SR & TIM_SR_CC1IF) {
        static uint32_t last_capture = 0;
        uint32_t current_capture     = TIM2->CCR1;
        uint32_t pulse_width;

        // Handle counter overflow/wrap-around
        if (current_capture >= last_capture) {
            pulse_width = current_capture - last_capture;
        } 
        else {
            pulse_width = (0xFFFF - last_capture) + current_capture + 1;
        }
        last_capture = current_capture;

        // --- NEC IR State Machine ---
        switch (ir_state) {
            case IR_STATE_IDLE:
                // Looking for the start of the leader pulse
                // Since we capture falling edges, 
                // the time between the start of the
                // leader pulse and the first bit is roughly 
                // 9ms + 4.5ms = 13.5ms (13500 us)
                if (pulse_width > 13000 && pulse_width < 14000) {
                    ir_state = IR_STATE_DATA;
                    bit_count = 0;
                    ir_raw_data = 0;
                }
                break;

            case IR_STATE_DATA:
				        // Logical '0' -> shift in a 0
                ir_raw_data >>= 1;

                // Total time from one falling edge to the next:
                // Logical 0: 1.125 ms (1125 us)
                // Logical 1: 2.25 ms (2250 us)
                if (pulse_width > 1000 && pulse_width < 1300) {
                	  // Logical '0': Bit 31 is already 0 after the shift.
                    // We just increment the counter.
                    bit_count++;
                }
                else if (pulse_width > 2000 && pulse_width < 2500) {
                    // Logical '1' -> shift in a 1
                    ir_raw_data |= (1UL << 31);
                    bit_count++;
                }
                else {
                    // Glitch or Repeat code received, reset state machine
                    ir_state = IR_STATE_IDLE;
                }

                // Once we hit 32 bits, we have a complete frame
                if (bit_count >= 32) {
                    data_ready = 1;
                    ir_state   = IR_STATE_IDLE;
                }
                break;

            default:
                ir_state = IR_STATE_IDLE;
                break;
        }

        // FORCE-CLEAR ALL FLAGS AT THE END OF THE ISR
        // This wipes out CC1IF, UIF (Overflows), and overcapture flags.
        // It guarantees the CPU can escape the handler back to main().
        TIM2->SR = 0;
    }
}

void delay_us(uint32_t us) {
    // Reset timer counter
    uint32_t start = TIM2->CNT;
    // Wait until the counter reaches the desired microsecond count
    while ((TIM2->CNT - start) < us);
}

void delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        delay_us(1000); // Call microsecond delay 1000 times
    }
}

// Led on PC13
// Bluepill has the Green Led at PC13
void LED_PC13_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    // Configure PC13 as Output (Mode 00, CNF 00)
    GPIOC->CRH      &= ~(0xF << GPIO_CRH_MODE13_Pos); // Clear bits
    GPIOC->CRH      |=  (0x2 << GPIO_CRH_MODE13_Pos); // Output mode, max speed 2 MHz
}

int main(void) {
    LED_PC13_Init();
    System_Timer_Cfg();
    ir_init();

    const uint8_t cmd_enter  = 0x14;
    const uint8_t addr_enter = 0x80;
    uint8_t address 		     = 0;
    uint8_t command 		     = 0;

    while (1) {
        if (data_ready) {
        	  // Turn on PC13
        	  GPIOC->ODR &= ~GPIO_ODR_ODR13;

            // Extract fields from the 32-bit packet
            // Address is 16 bit
            // Command is 16 bit
            address = (ir_raw_data & 0xFF);
            command = ((ir_raw_data >> 16) & 0xFF);

            // Verify integrity by checking inverted bytes
            if ((address == addr_enter) && (command == cmd_enter)) {
                // SUCCESS! Valid IR Data in 'command' and 'address' vars.
                // Do something cool here (e.g., toggle an LED)
                // You could use the debugger to see the `Enter` key
                // I am using Samsung TV's Remote :D
                if (command == 0x14) { // Example remote button code
                    // Toggle Onboard LED PC13
                }

                for(uint32_t idx=0; idx < 4; idx++){
                    GPIOC->ODR ^= GPIO_ODR_ODR13;
                    delay_ms(500);
                }
            }

            // Reset flag to look for next press
            data_ready  = 0;
        }
        else if ( ir_state == IR_STATE_IDLE) {
            // Clear the Cortex-M3 DeepSleep bit just to be sure we only do regular Sleep
            SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;

            __WFI();

            // WOKE UP!
            // The moment a falling edge hits PA0, the TIM2 interrupt fires,
            // processes the pulse, and execution resumes right here.
        }
        else if (allow_sleep == 0 && ir_state == IR_STATE_IDLE) {
        	  for(int idx=0; idx < 4; idx++){
        	  	  GPIOC->ODR ^= GPIO_ODR_ODR13;
        	  	  delay_ms(125);
        	  }
        }
    }
}
```

The Fixed
=========

```#include <stdint.h>
#include "stm32f1xx.h" // Replace with your specific CMSIS register definitions header

#if !defined(__SOFT_FP__) && defined(__ARM_FP)
  #warning "FPU is not initialized, but the project is compiling for an FPU. Please initialize the FPU before use."
#endif

// State definitions for our IR State Machine
typedef enum {
    IR_STATE_IDLE,
    IR_STATE_LEADER,
    IR_STATE_DATA
} ir_state_t;

volatile ir_state_t ir_state  = IR_STATE_IDLE;
volatile uint32_t ir_raw_data = 0;
volatile uint8_t bit_count    = 0;
volatile uint8_t data_ready   = 0;
volatile uint8_t allow_sleep  = 0;

void System_Timer_Cfg(void){
    // Enable HSE (External 8MHz Crystal)
    RCC->CR |= RCC_CR_HSEON;
    while (!(RCC->CR & RCC_CR_HSERDY)); // Wait until HSE is stable

    // Configure Flash Latency (Critical for 72MHz)
    // FLASH_ACR_LATENCY_2 = 2 Wait States (required for 48MHz < SYSCLK <= 72MHz)
    FLASH->ACR |= FLASH_ACR_LATENCY_2;

    // Configure PLL: Source = HSE, Multiplier = 9 (8MHz * 9 = 72MHz)
    // Clear PLL source and multiplier bits first
    RCC->CFGR &= ~(RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL);

    // Set HSE as source and MUL9
    RCC->CFGR |=  (RCC_CFGR_PLLSRC | RCC_CFGR_PLLMULL9);

    // Configure Bus Prescalers
    // HCLK (AHB) = SYSCLK / 1  (72MHz)
    // PCLK1 (APB1) = HCLK / 2  (36MHz - Max for APB1)
    // PCLK2 (APB2) = HCLK / 1  (72MHz)
    RCC->CFGR |= RCC_CFGR_HPRE_DIV1;  // AHB Prescaler
    RCC->CFGR |= RCC_CFGR_PPRE1_DIV2; // APB1 Prescaler
    RCC->CFGR |= RCC_CFGR_PPRE2_DIV1; // APB2 Prescaler

    // Enable PLL
    RCC->CR |= RCC_CR_PLLON;
    while (!(RCC->CR & RCC_CR_PLLRDY)); // Wait until PLL is locked

    // Switch System Clock to PLL
    RCC->CFGR &= ~RCC_CFGR_SW;      // Clear bits
    RCC->CFGR |= RCC_CFGR_SW_PLL;   // Select PLL as System Clock
    while ((RCC->CFGR & RCC_CFGR_SWS) != RCC_CFGR_SWS_PLL); // Wait for switch
}

//
// Setup the PA1 if pulled low to GND
// Then skip the Sleep and delay for 4x 125ms
//
void ir_init(void) {
    // Enable Clocks for GPIOA and TIM2
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_TIM2EN;

    // Configure PA0 as Input Floating (or Pull-up)
    GPIOA->CRL   &= ~(GPIO_CRL_MODE0 | GPIO_CRL_CNF0);
    GPIOA->CRL   |= GPIO_CRL_CNF0_0; // Input Floating

    // Internal Pull-up 3.3V
    GPIOA->ODR   |= (1UL << 0); //Select Pull-Up (writing 1 to ODR for input pin)

	  // !!RESCUE PIN: Configure PA1 (Input Pull-Up)
    // Clear CNF1[1:0] and MODE1[1:0] bits (Bits 7:4)
    GPIOA->CRL   &= ~(GPIO_CRL_MODE1 | GPIO_CRL_CNF1);
    GPIOA->CRL   |= GPIO_CRL_CNF1_1; // Input with pull-up/pull-down
    GPIOA->ODR   |= (1UL << 1);      // Set bit 1 high to select Pull-Up

    // Give the voltage a tiny fraction of a microsecond to stabilize on the pin
	__NOP(); __NOP();

    // !!Check the Rescue Condition: Is PA1 connected to GND?
    // GPIOA->IDR reads the physical state of the pins.
    if ((GPIOA->IDR & (1UL << 1)) == 0) {
        allow_sleep = 0; // Jumper detected! Lock the MCU in awake mode.
    }

    // Configure TIM2 for Input Capture on Channel 1 (PA0)
    TIM2->PSC    = 72 - 1;   // 72MHz / 72 = 1MHz -> 1 tick = 1 microsecond
    TIM2->ARR    = 0xFFFF;   // Max auto-reload value

    // Configure CC1 channel as input, mapped on TI1
    TIM2->CCMR1 &= ~TIM_CCMR1_CC1S;
    TIM2->CCMR1 |= TIM_CCMR1_CC1S_0; // 01: CC1 channel is configured as input

    // Configure filter and polarity (Falling edge trigger by default, CC1P = 1)
    TIM2->CCER  |= TIM_CCER_CC1P;     // Capture on falling edge
    TIM2->CCER  |= TIM_CCER_CC1E;     // Enable Capture

    // ========================================================
    // Writing 0 to the SR register clears all event flags.
    // ========================================================
    TIM2->SR = 0;

    // Enable Interrupts
    TIM2->DIER |= TIM_DIER_CC1IE;    // Enable Capture 1 Interrupt
    NVIC_EnableIRQ(TIM2_IRQn);       // Enable TIM2 IRQ in NVIC

    // Start Timer
    TIM2->CR1 |= TIM_CR1_CEN;
}

void TIM2_IRQHandler(void) {
    // Check if the capture interrupt flag is set
    if (TIM2->SR & TIM_SR_CC1IF) {
        static uint32_t last_capture = 0;
        uint32_t current_capture     = TIM2->CCR1;
        uint32_t pulse_width;

        // Handle counter overflow/wrap-around
        if (current_capture >= last_capture) {
            pulse_width = current_capture - last_capture;
        } 
        else {
            pulse_width = (0xFFFF - last_capture) + current_capture + 1;
        }
        last_capture = current_capture;

        // --- NEC IR State Machine ---
        switch (ir_state) {
            case IR_STATE_IDLE:
                // Looking for the start of the leader pulse
                // Since we capture falling edges, 
                // the time between the start of the
                // leader pulse and the first bit is roughly 
                // 9ms + 4.5ms = 13.5ms (13500 us)
                if (pulse_width > 13000 && pulse_width < 14000) {
                    ir_state = IR_STATE_DATA;
                    bit_count = 0;
                    ir_raw_data = 0;
                }
                break;

            case IR_STATE_DATA:
                // Logical '0' -> shift in a 0
                ir_raw_data >>= 1;

                // Total time from one falling edge to the next:
                // Logical 0: 1.125 ms (1125 us)
                // Logical 1: 2.25 ms (2250 us)
                if (pulse_width > 1000 && pulse_width < 1300) {
                    // Logical '0': Bit 31 is already 0 after the shift.
                    // We just increment the counter.
                    bit_count++;
                }
                else if (pulse_width > 2000 && pulse_width < 2500) {
                    // Logical '1' -> shift in a 1
                    ir_raw_data |= (1UL << 31);
                    bit_count++;
                }
                else {
                    // Glitch or Repeat code received, reset state machine
                    ir_state = IR_STATE_IDLE;
                }

                // Once we hit 32 bits, we have a complete frame
                if (bit_count >= 32) {
                    data_ready = 1;
                    ir_state = IR_STATE_IDLE;
                }
                break;

            default:
                ir_state = IR_STATE_IDLE;
                break;
        }

        // FORCE-CLEAR ALL FLAGS AT THE END OF THE ISR
        // This wipes out CC1IF, UIF (Overflows), and overcapture flags.
        // It guarantees the CPU can escape the handler back to main().
        TIM2->SR = 0;
    }
}

void delay_us(uint32_t us) {
    // Reset timer counter
    uint32_t start = TIM2->CNT;
    // Wait until the counter reaches the desired microsecond count
    while ((TIM2->CNT - start) < us);
}

void delay_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        delay_us(1000); // Call microsecond delay 1000 times
    }
}

// Led on PC13
// Bluepill has the Green Led at PC13
void LED_PC13_Init(void) {
    RCC->APB2ENR |= RCC_APB2ENR_IOPCEN;
    // 2. Configure PC13 as Output (Mode 00, CNF 00)
    GPIOC->CRH      &= ~(0xF << GPIO_CRH_MODE13_Pos); // Clear bits
    GPIOC->CRH      |=  (0x2 << GPIO_CRH_MODE13_Pos); // Output mode, max speed 2 MHz
}

int main(void) {
    LED_PC13_Init();
    System_Timer_Cfg();
    ir_init();

    const uint8_t cmd_enter  = 0x14;
    const uint8_t addr_enter = 0x80;
    uint8_t address 		     = 0;
    uint8_t command 		     = 0;

    while (1) {
        if (data_ready) {
        	  // Turn on PC13
        	  GPIOC->ODR &= ~GPIO_ODR_ODR13;

            // Extract fields from the 32-bit packet
            // Address is 16 bit
            // Command is 16 bit
            address = (ir_raw_data & 0xFF);
            command = ((ir_raw_data >> 16) & 0xFF);

            // Verify integrity by checking inverted bytes
            if ((address == addr_enter) && (command == cmd_enter)) {
                // SUCCESS! Valid IR Data in 'command' and 'address' vars.
                // Do something cool here (e.g., toggle an LED)
                // You could use the debugger to see the `Enter` key
                // I am using Samsung TV's Remote :D
                if (command == 0x14) { // Example remote button code
                    // Toggle Onboard LED PC13
                }

                for(uint32_t idx=0; idx < 4; idx++){
                    GPIOC->ODR ^= GPIO_ODR_ODR13;
                    delay_ms(500);
                }
            }

            // Reset flag to look for next press
            data_ready  = 0;
        }
        else if ( (allow_sleep == 1) && ir_state == IR_STATE_IDLE) {
        	  // The IR line is dead silent, and the state machine is waiting.
            // Turn OFF the LED before going to sleep (Setting the bit turns it OFF)
            GPIOC->ODR |= GPIO_ODR_ODR13;

            // Clear the Cortex-M3 DeepSleep bit just to be sure we only do regular Sleep
            SCB->SCR &= ~SCB_SCR_SLEEPDEEP_Msk;

            // Request regular Sleep Mode on next instruction
            // This turns off the CPU clock. Peripherals like TIM2 stay fully alive.
			      __WFI();
            GPIOC->ODR &= ~GPIO_ODR_ODR13; // Turn LED ON

            // WOKE UP!
            // The moment a falling edge hits PA0, the TIM2 interrupt fires,
            // processes the pulse, and execution resumes right here.
        }
        else if (allow_sleep == 0 && ir_state == IR_STATE_IDLE) {
            // Here we delay a bit
        	  for(uint32_t idx=0; idx < 4; idx++){
        	  	  GPIOC->ODR ^= GPIO_ODR_ODR13;
        	  	  delay_ms(125);
        	  }

            if ((GPIOA->IDR & (1UL << 1)) == 0) {
                allow_sleep = 0; // Jumper detected! Lock the MCU in awake mode.
            }
            else {
                allow_sleep = 1;
            }
        }
    }
}
```

Hope it helps ^^
