
/**
 * Hunter Adams (vha3@cornell.edu)
 * 
 * This demonstration animates two balls bouncing about the screen.
 * Through a serial interface, the user can change the ball color.
 *
 * HARDWARE CONNECTIONS
  - GPIO 16 ---> VGA Hsync
  - GPIO 17 ---> VGA Vsync
  - GPIO 18 ---> VGA Green lo-bit --> 470 ohm resistor --> VGA_Green
  - GPIO 19 ---> VGA Green hi_bit --> 330 ohm resistor --> VGA_Green
  - GPIO 20 ---> 330 ohm resistor ---> VGA-Blue
  - GPIO 21 ---> 330 ohm resistor ---> VGA-Red
  - RP2040 GND ---> VGA-GND
 *
 * RESOURCES USED
 *  - PIO state machines 0, 1, and 2 on PIO instance 0
 *  - DMA channels (2, by claim mechanism)
 *  - 153.6 kBytes of RAM (for pixel color data)
 *
 */

// Include the VGA grahics library
#include "VGA/vga16_graphics_v3.h"
extern char * current_draw_buffer;

// Include standard libraries
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>
// Include Pico libraries
#include "pico/stdlib.h"
#include "pico/divider.h"
#include "pico/multicore.h"
#include "pico/sync.h"
// Include hardware libraries
#include "hardware/pio.h"
#include "hardware/dma.h"
#include "hardware/clocks.h"
#include "hardware/pll.h"
// Include protothreads
#include "pt_cornell_rp2040_v1_4.h"

#include "hardware/gpio.h"
#include "hardware/spi.h"

#include "hardware/vreg.h"


// === the fixed point macros ========================================
// typedef signed int fix15 ;
// #define multfix15(a,b) ((fix15)((((signed long long)(a))*((signed long long)(b)))>>15))
// #define float2fix15(a) ((fix15)((a)*32768.0)) // 2^15
// #define fix2float15(a) ((float)(a)/32768.0)
// #define absfix15(a) abs(a) 
// #define int2fix15(a) ((fix15)(a << 15))
// #define fix2int15(a) ((int)(a >> 15))
// #define char2fix15(a) (fix15)(((fix15)(a)) << 15)
// #define divfix(a,b) (fix15)(div_s64s64( (((signed long long)(a)) << 15), ((signed long long)(b))))

typedef signed short fix15;

#define multfix15(a,b) ((fix15)((((signed long long)(a))*((signed long long)(b))) >> 5))
#define float2fix15(a) ((fix15)((a) * 32.0f))
#define fix2float15(a) ((float)(a) / 32.0f)
#define absfix15(a) abs(a)
#define int2fix15(a) ((fix15)((a) << 5))
#define fix2int15(a) ((int)((a) >> 5))
#define char2fix15(a) ((fix15)(((fix15)(a)) << 5))
#define divfix(a,b) ((fix15)((((signed long long)(a)) << 5) / (signed long long)(b)))

// Wall detection
#define hitBottom(b) (b>int2fix15(400))
#define hitTop(b) (b<int2fix15(85))
#define hitLeft(a) (a<int2fix15(BALL_RADIUS))
#define hitRight(a) (a>int2fix15(639-BALL_RADIUS))

// uS per frame
#define FRAME_RATE 33000

// Number of samples per period in sine table
#define SOUND_SIZE 256

// A-channel, 1x, active
#define DAC_config_chan_A 0b0011000000000000

//SPI configurations
#define PIN_MISO 4
#define PIN_CS   5
#define PIN_SCK  6
#define PIN_MOSI 7
#define SPI_PORT spi0

// alpha max beta min
// #define ALPHA float2fix15(0.960)
// #define BETA float2fix15(0.398)

#define ALPHA 31
#define BETA 13

// DEFINE FOR BALLS
// the color of the boid
char color = WHITE ;

volatile bool button_mode = true;

#define MAX_BALLS 26000
fix15 ball_x[MAX_BALLS];
fix15 ball_y[MAX_BALLS];
fix15 ball_vx[MAX_BALLS];
fix15 ball_vy[MAX_BALLS];

#define NUM_PEGS 136
#define NUM_INITIAL_BALLS 25000

int num_balls = NUM_INITIAL_BALLS;
int total_fallen_through = 0;
bool finished_sound = true;

#define BALL_RADIUS 2
#define PEG_RADIUS 6
// #define GRAVITY float2fix15(0.37)
#define GRAVITY 12
fix15 bounciness = 16;

// DEFINE FOR PEGS
#define NUM_ROWS 16
#define PEGS_PER_ROW 12

#define NOT_PRESSED 0
#define MAYBE_PRESSED 1
#define PRESSED 2
#define MAYBE_UNPRESSED 3

volatile int debounce_state = NOT_PRESSED;
volatile bool button_press_event = false;

#define HIST_BINS 17
#define HIST_BOTTOM 470
#define HIST_HEIGHT 70
int histogram[HIST_BINS] = {0};

// board area
//#define BOARD_START_Y 95
//#define BOARD_ROWS 306
//#define BOARD_ROW_BYTES 320
//#define BOARD_COPY_BYTES (BOARD_ROWS * BOARD_ROW_BYTES)

//uint8_t board_buffer[BOARD_COPY_BYTES];
//int board_dma_chan;

// Create a semaphore
semaphore_t draw_semaphore ;

unsigned short sound [SOUND_SIZE];
int data_chan;


// // Make draw circle more efficient
// static const int ball_widths_per_row[9] = {5,7,9,9,9,9,7,5};
// static const int peg_widths_per_row[13] = {1, 7, 9, 10, 11, 11, 12, 11, 11, 10, 9, 7, 1};

void fastFillBalls(int x, int y, int radius){
  // for (int row = 0; row < 9; row++) {
  //   int width = ball_widths_per_row[row];
  //   int start_x = x - width / 2;
  //   int draw_y = y + row - 4;

  //   drawHLine(start_x, draw_y, width, WHITE);
  // }

  // use memset bc faster than for loop
  short both_color = WHITE | (WHITE << 4);
  memset(current_draw_buffer + 320*(y-2) + ((x-2) >> 1), both_color, 2);
  memset(current_draw_buffer + 320*(y-1) + ((x-2) >> 1), both_color, 2);
  memset(current_draw_buffer + 320*y + ((x-2) >> 1), both_color, 2);
  memset(current_draw_buffer + 320*(y+1) + ((x-2) >> 1), both_color, 2);
}
// void fastFillPegs(int x, int y, int radius){
//   for (int row = 0; row < 13; row++) {
//     int width = peg_widths_per_row[row];
//     int start_x = x - width / 2;
//     int draw_y = y + row - 6;

//     drawHLine(start_x, draw_y, width, WHITE);
//     }
// }

void setupSound(){
  // Setup SPI
  spi_init(SPI_PORT, 20000000);
  spi_set_format(SPI_PORT, 16, 0, 0, 0);

  gpio_set_function(PIN_CS, GPIO_FUNC_SPI);
  gpio_set_function(PIN_SCK, GPIO_FUNC_SPI);
  gpio_set_function(PIN_MOSI, GPIO_FUNC_SPI);

  // Make sine wave
  for (int i = 0; i < SOUND_SIZE; i++) {
      int value = 2047 * sin((float)i * 6.283 / SOUND_SIZE) + 2047;
      sound[i] = DAC_config_chan_A | (value & 0x0fff);
  }

  // Get DMA channe;
  data_chan = dma_claim_unused_channel(true);

  // Setup DMA
  dma_channel_config c = dma_channel_get_default_config(data_chan);

  channel_config_set_transfer_data_size(&c, DMA_SIZE_16);
  channel_config_set_read_increment(&c, true);
  channel_config_set_write_increment(&c, false);

  // run DMA at ~44 Hz
  dma_timer_set_fraction(0, 0x0017, 0xffff);
  channel_config_set_dreq(&c, 0x3b);

  // configure DMA
  dma_channel_configure(data_chan, &c, &spi_get_hw(SPI_PORT)->dr, sound, SOUND_SIZE, false);
}


void playSound()
{
  if (!dma_channel_is_busy(data_chan)){
    dma_channel_set_read_addr(data_chan, sound, false);
    dma_channel_set_trans_count(data_chan, SOUND_SIZE, true);
  }
}

void gpio_callback(uint gpio, uint32_t event_mask) {
  for (int i = 0; i < HIST_BINS; i++) {
    histogram[i] = 0;
  }
  total_fallen_through = 0;
  if (gpio_get(14)) {
    if (button_mode) {
      num_balls+=5;
    }
    else {
      bounciness += 1;
    }
  }
  else {
    if (button_mode) {
      num_balls-=5;
    }
    else {
      bounciness -= 1;
    }  
  }
}

// Create a boid
void spawn_ball(int b)
{
    // Start balls at slightly different x positions
    // ball_x[b] = int2fix15(315 + (rand() % 11));
    // ball_y[b] = int2fix15(85);

    // // Small random initial horizontal velocity
    // ball_vx[b] = (rand() % 65) - 32;
    // ball_vy[b] = 0;

    // Small Gaussian-like random variation in X
    int random_x = (rand() % 5) + (rand() % 5) + (rand() % 5);
    random_x -= 6;

    // Small random variation in Y
    int random_y = rand() % 7;
    random_y -= 3;

    ball_x[b] = int2fix15(320 + random_x);
    ball_y[b] = int2fix15(85 + random_y);

    // Random horizontal velocity
    ball_vx[b] = (rand() % 65) - 32;

    // Start with no vertical velocity
    ball_vy[b] = 0;
}

// makes the 16 row galton board display
void setup_pegs(void) {
  for (int row = 0; row < NUM_ROWS; row++) {
    int num_pegs = row + 1;
    for (int peg = 0; peg < num_pegs; peg++) {
      int x = 320 - (row*38)/2 + peg*38;
      int y = 105 + row*19;
      drawCircle(x, y, PEG_RADIUS, WHITE);
    }
  }
}

//void saveBoard(void){
  //clearLowFrame(0, BLACK);
  //setup_pegs();
  //memcpy(board_buffer, current_draw_buffer + BOARD_START_Y * 320, BOARD_COPY_BYTES);
//}


void button_press(void){
bool button_pressed = (gpio_get(13) == 0);

  switch (debounce_state) {

    case NOT_PRESSED:
      if (button_pressed) {
        debounce_state = MAYBE_PRESSED;
      }
      break;

    case MAYBE_PRESSED:
      if (button_pressed) {
        debounce_state = PRESSED;
        button_mode = !button_mode;

        for (int i = 0; i < HIST_BINS; i++) {
          histogram[i] = 0;
        }
        total_fallen_through = 0;
      }
      else {
        debounce_state = NOT_PRESSED;
      }
      break;

    case PRESSED:
      if (!button_pressed) {
        debounce_state = MAYBE_UNPRESSED;
      }
      break;

    case MAYBE_UNPRESSED:
      if (!button_pressed) {
        debounce_state = NOT_PRESSED;
      }
      else {
        debounce_state = PRESSED;
      }
      break;
    }
}

// Draw the boundaries
void drawArena() {

  setup_pegs();

  // fillCircle(320, 190, PEG_RADIUS, WHITE); 
}
void draw_hist(){
  int max_count = 1;

  for (int i = 0; i < HIST_BINS; i++) {
    if (histogram[i] > max_count) {
        max_count = histogram[i]; 
    }
  }
  for (int i = 0; i < HIST_BINS; i++) {
    int height = histogram[i] * HIST_HEIGHT / max_count;

    int first_peg_x = 320 - (15 * 38) / 2;
    int bin_center_x = first_peg_x + i * 38;

    drawRect(
        bin_center_x - 30 / 2,
        HIST_BOTTOM - height,
        30, 
        height,
        WHITE
    );

    // Display count underneath each histogram bar
    char count_text[20];

    if (histogram[i] >= 1000) {
      sprintf(count_text, "%.1fk", histogram[i] / 1000.0);
    }
    else {
      sprintf(count_text, "%d", histogram[i]);
    }

    drawTextGLCD(bin_center_x - 13, HIST_BOTTOM - 5, count_text, WHITE, BLACK);
  }
}

void update_display(){
  char text[40];
  sprintf(text, "Num_Balls: %d", num_balls);
  drawTextVGA437(10, 10, text, WHITE, BLACK);
  
  sprintf(text, "Bounciness: %.2f", fix2float15(bounciness));
  drawTextVGA437(10, 25, text, WHITE, BLACK);

  sprintf(text, "Total_fallen: %d", total_fallen_through);
  drawTextVGA437(10, 40, text, WHITE, BLACK);

  uint64_t seconds_elapsed = time_us_64() / 1000000;

  sprintf(text, "Time: %llu s", seconds_elapsed);
  drawTextVGA437(10, 55, text, WHITE, BLACK);
}

// collision physics (based on pseudocode)
void collisionPhysics(int b)
{
  // Update ball position
  ball_x[b] = ball_x[b] + ball_vx[b];
  ball_y[b] = ball_y[b] + ball_vy[b];


  fix15 dx = 0;
  fix15 dy = 0;

  fix15 peg_x = 0;
  fix15 peg_y = 0;
  
  int32_t min_dist_sq = INT32_MAX;
  // For efficiency, first see what row the ball is and only check that row
  int row = (fix2int15(ball_y[b]) - 105) / 19;
  for (int r = row; r <= row+1; r++){
    if (r < 0 || r >= NUM_ROWS){
      continue;
    }
    int first_x = 320 - (r * 38) / 2;
    int peg = (fix2int15(ball_x[b]) - first_x + 19) / 38;
    
    if (peg < 0){
      peg = 0;
    }
    if (peg > r){
      peg = r;
    }
    fix15 current_peg_x = int2fix15(first_x + peg * 38);

    fix15 current_peg_y = int2fix15(105 + r * 19);

    fix15 current_dx = ball_x[b] - current_peg_x;
    fix15 current_dy = ball_y[b] - current_peg_y;

    int32_t dx32 = current_dx;
    int32_t dy32 = current_dy;

    int32_t dist_sq = dx32 * dx32 + dy32 * dy32;

    // check if this row is better
    if (dist_sq < min_dist_sq) {
      min_dist_sq = dist_sq;

      dx = current_dx;
      dy = current_dy;

      peg_x = current_peg_x;
      peg_y = current_peg_y;
    }
  }
  
  fix15 collision_distance = int2fix15(BALL_RADIUS + PEG_RADIUS);

  fix15 abs_dx = absfix15(dx);
  fix15 abs_dy = absfix15(dy);

  fix15 max_val = (abs_dx > abs_dy) ? abs_dx : abs_dy;
  fix15 min_val = (abs_dx > abs_dy) ? abs_dy : abs_dx;

  fix15 distance = multfix15(ALPHA, max_val) + multfix15(BETA, min_val);

  // distances < collision distance?
  if ((abs_dx < collision_distance) && (abs_dy < collision_distance)) {

    if ((distance < collision_distance) && (distance != 0)) {
      
      playSound();

      // Normal vector from peg to ball
      // fix15 normal_x = divfix(dx, distance);
      // fix15 normal_y = divfix(dy, distance);
      fix15 inverse_distance = divfix(int2fix15(1), distance);
      fix15 normal_x = multfix15(dx, inverse_distance);
      fix15 normal_y = multfix15(dy, inverse_distance);
      fix15 velocity_toward_peg = multfix15(normal_x, ball_vx[b]) + multfix15(normal_y, ball_vy[b]);

      // Collision physics
      fix15 intermediate_term = -2 * (multfix15(normal_x, ball_vx[b]) + multfix15(normal_y, ball_vy[b]));

      // Move ball outside peg
      ball_x[b] = peg_x + multfix15(normal_x, int2fix15(BALL_RADIUS + PEG_RADIUS + 1));

      ball_y[b] = peg_y + multfix15(normal_y, int2fix15(BALL_RADIUS + PEG_RADIUS + 1));

      // Update velocity
      ball_vx[b] = ball_vx[b] + multfix15(normal_x, intermediate_term);
      ball_vy[b] = ball_vy[b] + multfix15(normal_y, intermediate_term);

      // Remove some energy
      ball_vx[b] = multfix15(bounciness, ball_vx[b]);
      ball_vy[b] = multfix15(bounciness, ball_vy[b]);

      // Prevent velocity from becoming zero
      if (ball_vx[b] == 0) {
          ball_vx[b] = (dx >= 0) ? 2 : -2;
      }

      if (ball_vy[b] == 0) {
          ball_vy[b] = (dy >= 0) ? 2 : -2;
      }
    }
  }

  // Respawn if ball falls through bottom
  if (hitBottom(ball_y[b])) {
    total_fallen_through++;

    int first_x = 320 - (15 * 38) / 2;
    int x = fix2int15(ball_x[b]);

    int bin = (x - first_x + 19) / 38;

    if (bin < 0)
        bin = 0;

    if (bin >= HIST_BINS)
        bin = HIST_BINS - 1;

    histogram[bin]++;
    spawn_ball(b);
    
  }

  // Bounce off sides
  if (hitLeft(ball_x[b]) || hitRight(ball_x[b])) {
    ball_vx[b] = -ball_vx[b];
  }

  // Bounce off top
  if (hitTop(ball_y[b])) {
    ball_vy[b] = -ball_vy[b];
  }

  // Apply gravity
  ball_vy[b] = ball_vy[b] + GRAVITY;
}

// CONFIGURE DMA CHANNEL
//void setupBoardDMA(void){
  //board_dma_chan = dma_claim_unused_channel(true);

  ///dma_channel_config c = dma_channel_get_default_config(board_dma_chan);

  //channel_config_set_transfer_data_size(&c, DMA_SIZE_32);
  //channel_config_set_read_increment(&c, true);
  //channel_config_set_write_increment(&c, true);

  //dma_channel_configure(board_dma_chan, &c, NULL, NULL, BOARD_COPY_BYTES / 4, false);

//}

// copy board every frame
//void restoreBoard(void){
  //dma_channel_set_read_addr(board_dma_chan, board_buffer, false);

  //dma_channel_set_write_addr(board_dma_chan, current_draw_buffer + BOARD_START_Y * 320, false);

  //dma_channel_set_trans_count(board_dma_chan, BOARD_COPY_BYTES / 4, true);

  //dma_channel_wait_for_finish_blocking(board_dma_chan);

//}

// ==================================================
// === users serial input thread
// ==================================================
static PT_THREAD (protothread_serial(struct pt *pt))
{
    PT_BEGIN(pt);
    // stores user input
    static int user_input ;
    // wait for 0.1 sec
    PT_YIELD_usec(1000000) ;
    // announce the threader version
    sprintf(pt_serial_out_buffer, "Protothreads RP2040 v1.4\n\r");
    // non-blocking write
    serial_write ;
      while(1) {
        // print prompt
        sprintf(pt_serial_out_buffer, "input a number in the range 1-15: ");
        // non-blocking write
        serial_write ;
        // spawn a thread to do the non-blocking serial read
        serial_read ;
        // convert input string to number
        sscanf(pt_serial_in_buffer,"%d", &user_input) ;
        // update boid color
        if ((user_input > 0) && (user_input < 16)) {
          color = (char)user_input ;
        }
      } // END WHILE(1)
  PT_END(pt);
} // timer thread


// Animation on core 0
static PT_THREAD (protothread_anim(struct pt *pt))
{
  // Mark beginning of thread
  PT_BEGIN(pt);

  // Spawn a boid
  for (int b = 0; b < MAX_BALLS; b++) {
      spawn_ball(b);
  }

  while(1) {
    // Wait for the signal that the buffer's changed
    PT_YIELD_UNTIL(pt, draw_start_signal()) ;
    uint64_t frame_start = time_us_64();
    // Clear the buffer
    clearLowFrame(0, BLACK);
    setup_pegs();
    // Signal core 1 that it can start drawing
    PT_SEM_SDK_SIGNAL(pt, &draw_semaphore) ;

    // draw the boundaries
    //drawArena() ;
    update_display();

    
    for (int b = num_balls/2; b < num_balls; b++) {
      // update boid's position and velocity
      collisionPhysics(b);
      // draw the boid at its new position
      fastFillBalls(fix2int15(ball_x[b]), fix2int15(ball_y[b]), BALL_RADIUS); 
    }      // draw the boid at its new position

    uint64_t frame_time = time_us_64() - frame_start;

    if (frame_time > 16667) {
      gpio_put(25, 1);
    }
    else {
      gpio_put(25, 0);
    }
    // NEVER exit while
  } // END WHILE(1)
  PT_END(pt);
} // animation thread


// Animation on core 1
static PT_THREAD (protothread_anim1(struct pt *pt))
{
    // Mark beginning of thread
    PT_BEGIN(pt);

    // Spawn a boid
    while(1) {
      // Wait for the signal from core 0
      PT_SEM_SDK_WAIT(pt, &draw_semaphore) ;
      // update boid's position and velocity
      button_press();
      draw_hist();

      for (int b = 0; b < num_balls/2; b++) {
        // update boid's position and velocity
        collisionPhysics(b);
        // draw the boid at its new position
        fastFillBalls(fix2int15(ball_x[b]), fix2int15(ball_y[b]), BALL_RADIUS); 
      }      // draw the boid at its new position
     // NEVER exit while
    } // END WHILE(1)
  PT_END(pt);
} // animation thread

// ========================================
// === core 1 main -- started in main below
// ========================================
void core1_main(){
  // Add animation thread
  pt_add_thread(protothread_anim1);
  // Start the scheduler
  pt_schedule_start ;

}

// ========================================
// === main
// ========================================
// USE ONLY C-sdk library
int main(){
  
  // Set the internal core voltage regulator to 1.30V
  vreg_set_voltage(VREG_VOLTAGE_1_30);
  set_sys_clock_khz(375000, true) ;
  // initialize stio
  stdio_init_all() ;

  // initialize VGA
  initVGA() ;

  // Initialize the semaphore
  // Arguments: pointer to sem, initial count, max count
  sem_init(&draw_semaphore, 0, 1) ;
  
  //Setup Sound
  setupSound();

  // start core 1 
  multicore_reset_core1();
  multicore_launch_core1(&core1_main);
  printf("GPIO interrupt\n");

  gpio_init(15);
  gpio_set_dir(15, GPIO_IN);
  gpio_pull_up(15);

  gpio_init(14);
  gpio_set_dir(14, GPIO_IN);
  gpio_pull_up(14);

  gpio_init(25);
  gpio_set_dir(25, GPIO_OUT);

  gpio_init(13);
  gpio_set_dir(13, GPIO_IN);
  gpio_pull_up(13);

  gpio_set_irq_enabled_with_callback(
      15,
      GPIO_IRQ_EDGE_FALL,
      true,
      &gpio_callback
  );

  // add threads
  // pt_add_thread(protothread_serial);
  pt_add_thread(protothread_anim);

  // start scheduler
  pt_schedule_start ;
} 
