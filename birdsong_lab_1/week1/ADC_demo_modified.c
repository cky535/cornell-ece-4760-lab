
/*
Simple ADC/Protothreads demo

Schedules a single thread, reads/prints ADC value

 */

#include "hardware/gpio.h"
#include "hardware/timer.h"
#include "hardware/structs/timer.h"
#include "hardware/adc.h"
#include "pico/stdlib.h"
#include "pico/multicore.h"

#include <stdio.h>
#include <string.h>
#include "stdlib.h"

// ==========================================
// === protothreads globals
// ==========================================
// protothreads header
#include "pt_cornell_rp2040_v1_4.h"

#include <math.h>
#include "hardware/irq.h"
#include "hardware/spi.h"

#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/sync.h"
#include "hardware/clocks.h"

// Low-level alarm infrastructure we'll be using
#define ALARM_NUM 0
#define ALARM_IRQ timer_hardware_alarm_get_irq_num(timer_hw, ALARM_NUM)

//DDS parameters
#define two32 4294967296.0 // 2^32 
#define Fs 50000
#define DELAY 20 // 1/Fs (in microseconds)

#define LED_PIN 25
#define ADC_PIN 26
#define ADC_MUX 0

// Keypad pin configurations
#define BASE_KEYPAD_PIN 9
#define KEYROWS         4
#define NUMKEYS         12

#define LED             25

#define NOT_PRESSED 0
#define MAYBE_PRESSED 1
#define PRESSED 2
#define Maybe_UNPRESSED 3

#define max_keys 9
#define max_samples 5000

float recordings[max_keys][max_samples];
int recording_length[max_keys] = {0};
bool recording_valid[max_keys] = {false};

int debounce_state = NOT_PRESSED;
int possible_key = -1;
int stable_key = -1;

bool record_mode = false;
bool compose_mode = false;
bool recording_active = false;
int recording_key = -1;

bool playback_active = false;
bool play_compose = false;
int playback_key = -1;
int playback_index = 0;
int current_key_index = 0;
int compose_play_index = 0;

int key_order_compose[10] = {0};

unsigned int keycodes[NUMKEYS] = {      0x57, 0x6E, 0x5E, 0x3E, 0x6D,
                                        0x5D, 0x3D, 0x6B, 0x5B, 0x3B,
                                        0x67, 0x37} ;
unsigned int scancodes[KEYROWS] = {   0xE, 0xD, 0xB, 0x7} ;
unsigned int button = 0x70 ;


char keytext[40];
int prev_key = 0;

// the DDS units:
volatile unsigned int phase_accum_main;
volatile unsigned int phase_incr_main = (800.0*two32)/Fs ;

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

// DDS sine table
#define sine_table_size 256
volatile int sin_table[sine_table_size] ;
volatile bool sound_enabled = false;
// Alarm ISR
static void alarm_irq(void) {

    // Assert a GPIO when we enter the interrupt
    gpio_put(ISR_GPIO, 1) ;

    // Clear the alarm irq
    hw_clear_bits(&timer_hw->intr, 1u << ALARM_NUM);

    // Reset the alarm register
    timer_hw->alarm[ALARM_NUM] = timer_hw->timerawl + DELAY ;

    if (sound_enabled){
      // DDS phase and sine table lookup
      phase_accum_main += phase_incr_main  ;
      DAC_data = (DAC_config_chan_B | ((sin_table[phase_accum_main>>24] + 2048) & 0xffff))  ;
    }
    else{
      DAC_data = DAC_config_chan_B | 2048;
    }
    // Perform an SPI transaction
    spi_write16_blocking(SPI_PORT, &DAC_data, 1) ;

    // De-assert the GPIO when we leave the interrupt
    gpio_put(ISR_GPIO, 0) ;

}

// ==================================================
// === toggle25 thread 
// ==================================================
//  
static PT_THREAD (protothread_toggle25(struct pt *pt))
{
    PT_BEGIN(pt);

    // Some variables
    static int i ;
    static uint32_t keypad ;
    static unsigned int adc_val ;

    static int press_event;
    static int release_event;

    while(1) {
      // toggle gpio 25
      gpio_put(LED_PIN, !gpio_get(LED_PIN));

      press_event = -1;
      release_event = -1;
      // Read the ADC
      adc_val = adc_read() ;
      // for 0 mode
      if (!playback_active && !recording_active) {
        phase_incr_main = (adc_val * two32) / Fs;
      }

      // Print the value
      // printf("ADC value: %d\n", adc_val) ;
      

      // Scan the keypad!
      for (i=0; i<KEYROWS; i++) {
          // Set a row high
          gpio_put_masked((0xF << BASE_KEYPAD_PIN),
                          (scancodes[i] << BASE_KEYPAD_PIN)) ;
          // Small delay required
          sleep_us(1) ;
          // Read the keycode
          keypad = ((gpio_get_all() >> BASE_KEYPAD_PIN) & 0x7F) ;
          // Break if button(s) are pressed
          if ((~keypad) & button) break ;
      }
      // If we found a button . . .
      if ((~keypad) & button) {
          // Look for a valid keycode.
          for (i=0; i<NUMKEYS; i++) {
              if (keypad == keycodes[i]) break ;
          }
          // If we don't find one, report invalid keycode
          if (i==NUMKEYS) (i = -1) ;
      }
      // Otherwise, indicate invalid/non-pressed buttons
      else (i=-1) ;

      switch (debounce_state){
        case NOT_PRESSED:
          if (i >= 0){
            possible_key = i;
            debounce_state = MAYBE_PRESSED;
          }
          break;
        
        case MAYBE_PRESSED:
          if (i == possible_key){
            stable_key = possible_key;
            press_event = stable_key;

            debounce_state = PRESSED;
          }
          else{
            possible_key = -1;
            debounce_state = NOT_PRESSED;
          }
          break;
        case PRESSED:
          if (i != stable_key){
            debounce_state = Maybe_UNPRESSED;
          }
          break;
        case Maybe_UNPRESSED:
          if (i == stable_key) {
            debounce_state = PRESSED;
          }
          else{
            release_event = stable_key;

            stable_key = -1;
            possible_key = -1;
            debounce_state = NOT_PRESSED;
          }
          break;
      }
      
      if (release_event == 0){
        sound_enabled = !sound_enabled;
      }
      if (release_event == 10){
        record_mode = true;
        playback_active = false;
        sound_enabled = false;
        playback_key = -1;
        playback_index = 0;
      }
      if (release_event == 11){

        if (compose_mode == true){
          compose_mode = false;
          play_compose = true;
          compose_play_index = 0;
        }
        else{
          play_compose = false;
          record_mode = false;
          playback_active = false;
          sound_enabled = false;
          playback_key = -1;
          playback_index = 0;
          compose_mode = true;
          current_key_index = 0;
          memset(key_order_compose, 0, sizeof(key_order_compose));
          printf("11 pressed") ;
        }

      }

      if (compose_mode && press_event >= 1 && press_event <= 9){
        if (current_key_index < 10 && recording_valid[press_event -1]){
          key_order_compose[current_key_index] = press_event;
          current_key_index++;
        }
      }


      if (record_mode && press_event >= 1 && press_event <= 9){
        recording_key = press_event;
        recording_length[recording_key - 1] = 0;
        recording_valid[recording_key - 1] = false;
        recording_active = true;
        playback_active = false;

        sound_enabled = true;

      }

      if (recording_active){

        if (stable_key == recording_key){
          if (recording_length[recording_key - 1] < max_samples){
            recordings[recording_key-1][recording_length[recording_key-1]] = adc_val;
            recording_length[recording_key-1]++;
          }
        }

        phase_incr_main = (adc_val*two32)/Fs;
      }

      //release the button logic
      if (recording_active && release_event == recording_key) {
        recording_active = false;

        if (recording_length[recording_key-1] > 0) {
            recording_valid[recording_key-1] = true;
        }
        recording_key = -1;
        record_mode = false;

        sound_enabled = false;
      }
      //pressed a saved key
      else if (!compose_mode && !record_mode && !recording_active && !playback_active && release_event >= 1 && release_event <= 9) {
          if (recording_valid[release_event -1]) {

              playback_key = release_event;
              playback_index = 0;
              playback_active = true;

              sound_enabled = true;
          }
      }
      // Print key to terminal
      // printf("\n%d", i) ;
      // Yield
      PT_YIELD_usec(10000) ;
    } // END WHILE(1)
    // every thread ends with PT_END(pt);
    PT_END(pt);
} // end blink thread

// ==================================================
// === PLAYBACK THREAD 
// ==================================================
static PT_THREAD (protothread_playback(struct pt *pt))
{
  PT_BEGIN(pt);
  while(1){
    if (play_compose && !playback_active) {
      //finished playing
      if (compose_play_index >= current_key_index){
        play_compose = false;
        compose_play_index = 0;
        playback_key = -1;
        playback_index = 0;
        sound_enabled = false;
      }
      else {
        if (recording_valid[key_order_compose[compose_play_index]-1]){
          playback_key = key_order_compose[compose_play_index];
          playback_index = 0;
          playback_active = true;
          sound_enabled = true;

        }
        else{
          compose_play_index++;
        }
        
      }
    }
    //playback
    else if (playback_active) {
      if (playback_index < recording_length[playback_key-1]) {

          float frequency = recordings[playback_key-1][playback_index];

          phase_incr_main =
              (frequency * two32) / Fs;
          playback_index++;
      }
      else {
          playback_active = false;

          playback_key = -1;
          playback_index = 0;
          sound_enabled = false;
          if (play_compose){
            compose_play_index++;
          }
      }
    }

    
    PT_YIELD_usec(1000) ;


  }

  PT_END(pt);
}
// ========================================
// === core 0 main
// ========================================
int main(){
  set_sys_clock_khz(150000, true) ;

  stdio_init_all();
  printf("Hello, DAC!\n");


  // Initialize SPI channel (channel, baud rate set to 20MHz)
  spi_init(SPI_PORT, 20000000) ;
  // Format (channel, data bits per transfer, polarity, phase, order)
  spi_set_format(SPI_PORT, 16, 0, 0, 0);

  // Setup the ISR-timing GPIO
  gpio_init(ISR_GPIO) ;
  gpio_set_dir(ISR_GPIO, true);
  gpio_put(ISR_GPIO, 0) ;

  // Map SPI signals to GPIO ports
  gpio_set_function(PIN_MISO, GPIO_FUNC_SPI);
  gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
  gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);
  gpio_set_function(PIN_CS, GPIO_FUNC_SPI) ;

  // === build the sine lookup table =======
  // scaled to produce values between 0 and 4096
  int ii;
  for (ii = 0; ii < sine_table_size; ii++){
        sin_table[ii] = (int)(2047*sin((float)ii*6.283/(float)sine_table_size));
  }

  // Enable the interrupt for the alarm (we're using Alarm 0)
  hw_set_bits(&timer_hw->inte, 1u << ALARM_NUM) ;
  // Associate an interrupt handler with the ALARM_IRQ
  irq_set_exclusive_handler(ALARM_IRQ, alarm_irq) ;
  // Enable the alarm interrupt
  irq_set_enabled(ALARM_IRQ, true) ;
  // Write the lower 32 bits of the target time to the alarm register, arming it.
  timer_hw->alarm[ALARM_NUM] = timer_hw->timerawl + DELAY ;

  //===  start the serial i/o ==================
  // announce the threader version on system reset
  // if there is a seral terminal attached
  printf("\n\rProtothreads RP2040 v1.4\n\r");

  // Setup the ADC
  adc_init() ;
  adc_gpio_init(ADC_PIN) ;
  adc_select_input(ADC_MUX) ;

  // set up LED gpio 25
  gpio_init(LED_PIN) ;  
  gpio_set_dir(LED_PIN, GPIO_OUT) ;
  gpio_put(LED_PIN, true);

  ////////////////// KEYPAD INITS ///////////////////////
  // Initialize the keypad GPIO's
  gpio_init_mask((0x7F << BASE_KEYPAD_PIN)) ;
  gpio_set_dir((BASE_KEYPAD_PIN+4), GPIO_IN);
  gpio_set_dir((BASE_KEYPAD_PIN+5), GPIO_IN);
  gpio_set_dir((BASE_KEYPAD_PIN+6), GPIO_IN);
  // Set row-pins to output
  gpio_set_dir_out_masked((0xF << BASE_KEYPAD_PIN)) ;
  // Set all output pins to low
  gpio_put_masked((0xF << BASE_KEYPAD_PIN), (0xF << BASE_KEYPAD_PIN)) ;
  // Turn on pulldown resistors for column pins (on by default)
  gpio_pull_up((BASE_KEYPAD_PIN+4)) ;
  gpio_pull_up((BASE_KEYPAD_PIN+5)) ;
  gpio_pull_up((BASE_KEYPAD_PIN+6)) ;
  // === config threads ========================
  pt_add_thread(protothread_toggle25);
  pt_add_thread(protothread_playback);
  
  // === initalize the scheduler ===============
  pt_schedule_start ;
  
} // end main
