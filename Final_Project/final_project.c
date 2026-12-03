/**
 * V. Hunter Adams
 * DDS of sine wave on MCP4822 DAC w/ ISR
 * 
 * Modified example code from Raspberry Pi
 * Copyright (c) 2020 Raspberry Pi (Trading) Ltd.
 *
 * SPDX-License-Identifier: BSD-3-Clause
 *
   GPIO 5 (pin 7) Chip select
   GPIO 6 (pin 9) SCK/spi0_sclk
   GPIO 7 (pin 10) MOSI/spi0_tx
   GPIO 2 (pin 4) GPIO output for timing ISR
   3.3v (pin 36) -> VCC on DAC 
   GND (pin 3)  -> GND on DAC 
 */

#include <stdio.h>
#include <math.h>
#include <string.h>
#include "pico/stdlib.h"
#include "hardware/timer.h"
#include "hardware/irq.h"
#include "hardware/spi.h"
#include "hardware/i2c.h"

#include "pt_cornell_rp2040_v1_4.h"


#include "kick.h" //kick sound
#include "snare.h"
#include "closed_hat.h"

#define LED_PIN 25
#define KEYPAD_SDA 18 //Green - pin 17
#define KEYPAD_SCL 19 // Yellow - pin 16
#define KEYPAD_INT 16 // Brown - pin 20


#define KEYPAD_ADDR 0x2E //address of the keypad

// Low-level alarm infrastructure we'll be using
#define ALARM_NUM 0
#define ALARM_IRQ timer_hardware_alarm_get_irq_num(timer_hw, ALARM_NUM)

//DDS parameters
#define Fs 50000
#define DELAY 20 // 1/Fs (in microseconds)

#define SOUND_NUM 3
// For Sound DDS

// pointer to where samples are

bool looper_enabled = false;

uint8_t looper_order[20] = {0};

uint64_t looper_time_between[20] = {0};
uint8_t looper_current_index = 0;
uint64_t last_time = 0;
uint64_t loop_duration = 0;

uint8_t playback_index = 0;
uint64_t playback_last_time = 0;
bool looper_playing = false;
uint64_t recording_start_time = 0;

static const uint16_t *sound_data[SOUND_NUM] = {
    kick_samples,
    snare_samples,
    closed_hat_samples
};
// number of samples
static uint32_t sound_length[SOUND_NUM] = {
    [0] = KICK_NUM_SAMPLES,
    [1] = SNARE_NUM_SAMPLES,
    [2] = CLOSED_HAT_NUM_SAMPLES
};
// if a button requested the sound (button was pressed)
static volatile bool requested[SOUND_NUM] = {false};

// where in the sample you are
static uint32_t sample_index[SOUND_NUM] = {0};

// check if each button is playing
static bool playing[SOUND_NUM] = {false};

static uint64_t led_off_time[16] = {0};

// SPI data
uint16_t DAC_data ; // output value

//DAC parameters
// A-channel, 1x, active
#define DAC_config_chan_A 0b0011000000000000
// B-channel, 1x, active
#define DAC_config_chan_B 0b1011000000000000

//SPI configurations
#define PIN_MISO 4
#define PIN_CS   5
#define PIN_SCK  6
#define PIN_MOSI 7
#define SPI_PORT spi0


//GPIO for timing the ISR
#define ISR_GPIO 2

// Alarm ISR
static void alarm_irq(void) {

    // Assert a GPIO when we enter the interrupt
    gpio_put(ISR_GPIO, 1) ;

    // Clear the alarm irq
    hw_clear_bits(&timer_hw->intr, 1u << ALARM_NUM);

    // Reset the alarm register
    timer_hw->alarm[ALARM_NUM] = timer_hw->timerawl + DELAY ;

    int32_t mixed_sample = 0;
    for (int i = 0; i < SOUND_NUM; i++){
        if (requested[i]) {
            requested[i] = false;
            sample_index[i] = 0; 
            playing[i] = true;
        }
        if (!playing[i]) {
            continue;
        }

        mixed_sample += (int32_t) sound_data[i][sample_index[i]] - 2048;

        sample_index[i] ++;

        if (sample_index[i] >= sound_length[i]) {
            playing[i] = false;
        }
    }
    mixed_sample /= SOUND_NUM;

    mixed_sample += 2048;

    if (mixed_sample > 4095){
        mixed_sample = 4095;
    }
    if (mixed_sample < 0){
        mixed_sample = 0;
    } 

    DAC_data = DAC_config_chan_B | mixed_sample;
    spi_write16_blocking(SPI_PORT, &DAC_data, 1);

    gpio_put(ISR_GPIO, 0);
}

bool read_val(int reg, uint8_t *data, int len, int delay){
    uint8_t command[2] = {0x10, reg}; // it can only occupy 2 bytes (so not ints)

    int written = i2c_write_timeout_us(i2c1, KEYPAD_ADDR, command, 2, false, 10000);
    if (written != 2){
        return false; //failed transmission
    }
    sleep_us(delay);
    int received = i2c_read_timeout_us(i2c1, KEYPAD_ADDR, data, len, false, 10000);
    return received == len; // expected to be true
}

bool keypad_led_init(void) {
    uint8_t pin_cmd[] = {0x0E, 0x01, 0x03};
    uint8_t length_cmd[] = {0x0E, 0x03, 0x00, 0x30};
    int a = i2c_write_timeout_us(i2c1, KEYPAD_ADDR, pin_cmd, 3, false, 10000);
    int b = i2c_write_timeout_us(i2c1, KEYPAD_ADDR, length_cmd, 4, false, 10000);

    return a==3 && b == 4;
}

void keypad_set_led(uint8_t button, bool on){
    if (button >= 16){
        return;
    }
    uint16_t offset = button * 3; // each led is 3 bytes
    int green = 0;
    if (on){
        green = 20;
    }
    else {
        green = 0;
    }
    uint8_t cmd[] = {0x0E,0x04, (uint8_t) (offset >> 8), (uint8_t) (offset), green, 0, 0};

    int written = i2c_write_timeout_us(i2c1, KEYPAD_ADDR, cmd, 7, false, 10000);
    if (written != 7){
        return;
    }
    uint8_t show_cmd[] = {0x0E, 0x05};
    i2c_write_timeout_us(i2c1, KEYPAD_ADDR, show_cmd, 2, false, 10000);
}

static PT_THREAD(protothread_keypad(struct pt *pt)) {
    PT_BEGIN(pt);

    static uint8_t count;
    static uint8_t events[32];
    static int n;

    while (1){
        count = 0;
        gpio_put(LED_PIN, !gpio_get(LED_PIN));
        if (read_val(0x04, &count, 1, 500) && count > 0){
            if (count > 30){
                count = 30;
            }
            n = count + 2;
            if (read_val(0x10, events, n, 1000)){
                for (int i = 0 ;  i< n; i++){
                    int key = (events[i] >> 2) & 0x3F;
                    int edge = events[i] & 0x03;
                    if (edge == 3 && key / 8 < 4 && key % 8 < 4){
                        int button = (key/8) * 4 + (key % 8);
                        printf("Button %d", button);
                        if (button == 15) {

                            if (!looper_enabled && !looper_playing) {
                                looper_enabled = true;
                                looper_current_index = 0;
                                recording_start_time = time_us_64();
                                last_time = recording_start_time;

                                keypad_set_led(15, true);
                            }

                            else if (looper_enabled) {
                                looper_enabled = false;
                                loop_duration = time_us_64() - recording_start_time;
                                looper_playing = (looper_current_index > 0);

                                playback_index = 0;
                                playback_last_time = time_us_64();
                            }

                            else {
                                looper_playing = false;
                                keypad_set_led(15, false);
                            }
                        }
                        else if (button < SOUND_NUM){
                            keypad_set_led(button, true);

                            led_off_time[button] = time_us_64() + 100000; // on for a .01 seconds

                            requested[button] = true;
                            if (looper_enabled && looper_current_index < 20) {

                                uint64_t now = time_us_64();
                                looper_time_between[looper_current_index] = now - recording_start_time;
                                looper_order[looper_current_index] = button;
                                looper_current_index++;
                            }
                        }
                    }
                }
            }
        }
        for (int i = 0; i < 16; i++) {
            if (led_off_time[i] != 0 &&
                time_us_64() >= led_off_time[i]) {

                keypad_set_led(i, false);
                led_off_time[i] = 0;
            }
        }
        
        if (looper_playing && looper_current_index > 0 && loop_duration > 0) {

            uint64_t elapsed = time_us_64() - playback_last_time;

            if (elapsed >= loop_duration) {
                uint64_t completed_loops = elapsed / loop_duration;
                playback_last_time += completed_loops * loop_duration;
                playback_index = 0;

                elapsed = time_us_64() - playback_last_time;
            }
            while (playback_index < looper_current_index &&
                elapsed >= looper_time_between[playback_index]) {

                uint8_t button = looper_order[playback_index];

                if (button < SOUND_NUM) {
                    requested[button] = true;
                }

                playback_index++;
            }
        }

        PT_YIELD_usec(10000);
    }
    PT_END(pt);
}

int main() {
    // Initialize stdio
    stdio_init_all();
    printf("Hello, DAC!\n");

    // Initialize SPI channel (channel, baud rate set to 20MHz)
    spi_init(SPI_PORT, 20000000) ;
    // Format (channel, data bits per transfer, polarity, phase, order)
    spi_set_format(SPI_PORT, 16, 0, 0, 0);

    // Setup the ISR-timing GPIO
    gpio_init(ISR_GPIO) ;
    gpio_set_dir(ISR_GPIO, GPIO_OUT);
    gpio_put(ISR_GPIO, 0) ;

    // Map SPI signals to GPIO ports
    gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
    gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
    gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);
    gpio_set_function(PIN_CS, GPIO_FUNC_SPI) ;

    gpio_init(LED_PIN);
    gpio_set_dir(LED_PIN, GPIO_OUT);
    gpio_put(LED_PIN, 0);

    // Enable the interrupt for the alarm (we're using Alarm 0)
    hw_set_bits(&timer_hw->inte, 1u << ALARM_NUM) ;
    // Associate an interrupt handler with the ALARM_IRQ
    irq_set_exclusive_handler(ALARM_IRQ, alarm_irq) ;
    // Enable the alarm interrupt
    irq_set_enabled(ALARM_IRQ, true) ;
    // Write the lower 32 bits of the target time to the alarm register, arming it.
    timer_hw->alarm[ALARM_NUM] = timer_hw->timerawl + DELAY ;

    i2c_init(i2c1, 100000);

    gpio_set_function(KEYPAD_SDA, GPIO_FUNC_I2C);
    gpio_set_function(KEYPAD_SCL, GPIO_FUNC_I2C);

    gpio_pull_up(KEYPAD_SDA);
    gpio_pull_up(KEYPAD_SCL);
    
    sleep_ms(100);

    if (!keypad_led_init()) {
        printf("Failed to initialize keypad LEDs\n");
    }
    else{
        for (int i = 0; i < 16; i++) {
            keypad_set_led(i, false); // turn all off by default
        }
    }

    //configure buttons
    for (int i = 0 ; i < 16; i++){
        uint8_t key = (i/4)*8 + (i%4);
        uint8_t command[4] = {0x10,0x01,key,0x11}; // tells the keypad to record events for that key
        int result = i2c_write_timeout_us(i2c1, KEYPAD_ADDR, command, 4, false, 10000);
        if (result != 4){
          printf("Button %d failed: I2C result = %d\n", i, result);
        }
    }
    pt_add_thread(protothread_keypad);
    pt_schedule_start;
    return 0;
}