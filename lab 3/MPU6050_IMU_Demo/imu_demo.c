/**
 * V. Hunter Adams (vha3@cornell.edu)
 * 
 * This demonstration utilizes the MPU6050.
 * It gathers raw accelerometer/gyro measurements, scales
 * them, and plots them to the VGA display. The top plot
 * shows gyro measurements, bottom plot shows accelerometer
 * measurements.
 * 
 * HARDWARE CONNECTIONS
 *  - GPIO 16 ---> VGA Hsync
 *  - GPIO 17 ---> VGA Vsync
 *  - GPIO 18 ---> 470 ohm resistor ---> VGA Green
 *  - GPIO 19 ---> 330 ohm resistor ---> VGA Green
 *  - GPIO 20 ---> 330 ohm resistor ---> VGA Blue
 *  - GPIO 21 ---> 330 ohm resistor ---> VGA Red
 *  - RP2040 GND ---> VGA GND
 *  - GPIO 8 ---> MPU6050 SDA
 *  - GPIO 9 ---> MPU6050 SCL
 *  - 3.3v ---> MPU6050 VCC
 *  - RP2040 GND ---> MPU6050 GND
 */
 
// Include standard libraries
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <string.h>

// Include PICO libraries
#include "pico/stdlib.h"
#include "pico/multicore.h"

// Include hardware libraries
#include "hardware/pwm.h"
#include "hardware/dma.h"
#include "hardware/irq.h"
#include "hardware/adc.h"
#include "hardware/pio.h"
#include "hardware/i2c.h"
#include "hardware/clocks.h"
#include "hardware/sync.h"

// Include custom libraries
#include "VGA/vga16_graphics_v3.h"
#include "mpu6050.h"
#include "pt_cornell_rp2040_v1_4.h"

// We will start drawing at column 81
#define LEFT_EDGE 81 

// Rescale the measurements for display
#define OLD_RANGE 500.  // (+/- 250)
#define NEW_RANGE 150.  // (looks nice on VGA)
#define OLD_MIN -250. 
#define OLD_MAX 250. 
#define ACCEL_SCALE 120.0

// Place the plots
#define TOP_PLOT_BOTTOM 230
#define BOTTOM_PLOT_BOTTOM 430
#define PLOT_WIDTH 530

// Button and sequence settings
#define BUTTON_PIN 14

#define HORIZONTAL_ANGLE 0.0f
#define UP_ANGLE 30.0f
#define DOWN_ANGLE -30.0f

volatile bool sequence_active = false;
volatile bool motor_enabled = false;
volatile uint64_t sequence_start = 0;

// Arrays in which raw measurements will be stored
fix15 acceleration[3], gyro[3];

// IMU angles in degrees
float accel_angle = 0.0f;
float gyro_angle_delta = 0.0f;
float gyro_angle = 0.0f;
float beam_angle = -90.0f;

// Complementary filter weights
#define GYRO_WEIGHT 0.999f
#define ACCEL_WEIGHT 0.001f

// Circular display buffers for angles
float accel_angle_buffer[PLOT_WIDTH];
float gyro_angle_buffer[PLOT_WIDTH];
float beam_angle_buffer[PLOT_WIDTH];
float motor_buffer[PLOT_WIDTH];

// Pointer to head of buffer
volatile int head = 0 ;

// character array
char screentext[40];

// draw speed
volatile int threshold = 50 ;

// Some macros for max/min/abs
#define min(a,b) ((a<b) ? a:b)
#define max(a,b) ((a<b) ? b:a)
#define abs(a) ((a>0) ? a:-a)

float filtered_ax = 0.0f;
float filtered_ay = 0.0f;
float filtered_control = 0.0f;

// semaphore
static struct pt_sem vga_semaphore ;

// Some paramters for PWM
#define WRAPVAL 6000
#define CLKDIV  25.0

// GPIO we're using for PWM
#define PWM_OUT 4

uint slice_num;
volatile int control = 0;
volatile float old_control = 0;

void update_beam_angle(float dt) {
    // Convert sensor readings to floating point
    float ax_g = fix2float15(acceleration[0]);
    float ay_g = fix2float15(acceleration[2]);
    float gyro_z = fix2float15(gyro[1]);

    // Calculate angle from accelerometer (degrees)
    filtered_ax += ((ax_g - filtered_ax) / 128.0f);
    filtered_ay += ((ay_g - filtered_ay) / 128.0f);
    accel_angle = atan2f(-filtered_ax, filtered_ay) * (180.0f / (float)M_PI);

    // Calculate change in angle from gyroscope
    gyro_angle_delta = gyro_z * dt;

    // Integrate gyroscope rate
    gyro_angle += gyro_angle_delta;

    // Complementary filter
    beam_angle = GYRO_WEIGHT * (beam_angle + gyro_angle_delta) + ACCEL_WEIGHT * accel_angle;
}

// Configure VGA display
void drawAxes() {
    // Draw the static aspects of the display
    setTextSize(1) ;
    setTextColor(WHITE);

    // Draw bottom plot
    drawHLine(75, 430, 5, CYAN) ;
    drawHLine(75, 355, 5, CYAN) ;
    drawHLine(75, 280, 5, CYAN) ;
    drawVLine(80, 280, 150, CYAN) ;
    sprintf(screentext, "6000") ;
    setCursor(45, 275) ;
    writeString(screentext) ;
    sprintf(screentext, "3000") ;
    setCursor(45, 350) ;
    writeString(screentext) ;
    sprintf(screentext, "0") ;
    setCursor(45, 425) ;
    writeString(screentext) ;

    // Draw top plot - changed to graph angle of accel gyro beam
    drawHLine(75, 230, 5, CYAN) ;
    drawHLine(75, 155, 5, CYAN) ;
    drawHLine(75, 80, 5, CYAN) ;
    drawVLine(80, 80, 150, CYAN) ;
    sprintf(screentext, "0") ;
    setCursor(50, 150) ;
    writeString(screentext) ;
    sprintf(screentext, "+90") ;
    setCursor(45, 75) ;
    writeString(screentext) ;
    sprintf(screentext, "-90") ;
    setCursor(45, 225) ;
    writeString(screentext) ;
}

volatile int throttle = 10 ;
volatile float target_angle;
volatile float kp = 130.0f;
volatile float kd = 20.0f;
volatile float ki = 85.0f; // note this will be different from other students because we are accumulating it 1000 times a second (the error)
float integral_error = 0.0f;

float pid_control(float beam_angle, float target_angle){
    float error = target_angle - beam_angle;
    integral_error += error * 0.001f;

    if (integral_error > 250.0f) {
        integral_error = 250.0f;
    }
    if (integral_error < -250.0f) {
        integral_error = -250.0f;
    }

    return kp * error + ki * integral_error - kd * fix2float15(gyro[1]);
}

// Interrupt service routine
void on_pwm_wrap() {

    // Clear the interrupt flag that brought us here
    pwm_clear_irq(pwm_gpio_to_slice_num(5));
    mpu6050_read_raw(acceleration, gyro);
    update_beam_angle(0.001f);
    control = pid_control(beam_angle, target_angle);
    if (control > 4500) control = 4500;
    if (control < 0) control = 0;

    // Turn motor off when disabled
    if (!motor_enabled) control = 0;
    filtered_control += 0.01f * (control - filtered_control);

    // old_control = control;
    pwm_set_chan_level(slice_num, PWM_CHAN_A, control);
    gpio_put(14, !gpio_get(14));

    // Read the IMU
    // NOTE! This is in 15.16 fixed point. Accel in g's, gyro in deg/s
    // If you want these values in floating point, call fix2float15() on
    // the raw measurements.

    // Increment drawspeed controller
    throttle += 1 ;

    // Maintain a circular buffer for display
    if ((throttle >= threshold)) { 
        // Zero drawspeed controller
        throttle = 0 ;

        // Store calculated angles for plotting
        accel_angle_buffer[head] = accel_angle;
        gyro_angle_buffer[head] = gyro_angle;
        beam_angle_buffer[head] = beam_angle;
        motor_buffer[head] = filtered_control;

        // Move the pointer to the oldest data
        head = ((head+1) == PLOT_WIDTH) ? 0 : (head + 1) ;
    }
}

// protothread
static PT_THREAD (protothread_draw(struct pt *pt))
{
    PT_BEGIN(pt) ;

    static int start ;
    static int i ;
    // Draw axes
    drawAxes() ;
    // Copy to other buffer
    copy_buffer_to_other() ;

    while(1) {
        // Wait for a buffer swap
        PT_YIELD_UNTIL(pt, draw_start_signal()) ;
        gpio_put(15, !gpio_get(15)) ;
        
        // Clear the buffer, draw the axes
        clearLowFrame(0, BLACK) ;
        drawAxes() ;
        setTextSize(1);

        sprintf(screentext, "Target: %.2f", target_angle);
        setCursor(100, 10);
        writeString(screentext);

        sprintf(screentext, "Beam: %.2f", beam_angle);
        setCursor(250, 10);
        writeString(screentext);

        sprintf(screentext, "Control: %d", control);
        setCursor(400, 10);
        writeString(screentext);

        sprintf(screentext, "Integral Error: %.2f", integral_error);
        setCursor(100, 30);
        writeString(screentext);

        // Plot data oldest-->newest
        start = head ;
        for (i = 0; i < PLOT_WIDTH; i++) {
            drawPixel(LEFT_EDGE + i, BOTTOM_PLOT_BOTTOM - (int)(NEW_RANGE * (motor_buffer[start] / 6000.0f)), WHITE);
            // Accelerometer angle - WHITE
            drawPixel(LEFT_EDGE + i, (TOP_PLOT_BOTTOM -
                (int)(NEW_RANGE * ((accel_angle_buffer[start] + 90.0f) / 180.0f))), WHITE);  
            // Gyroscope angle - RED
            drawPixel(LEFT_EDGE + i, (TOP_PLOT_BOTTOM -
                (int)(NEW_RANGE * ((gyro_angle_buffer[start] + 90.0f) / 180.0f))), RED);
            // Complementary-filter angle - GREEN
            drawPixel(LEFT_EDGE + i, (TOP_PLOT_BOTTOM -
                (int)(NEW_RANGE * ((beam_angle_buffer[start] + 90.0f) / 180.0f))), GREEN);
            // Advance through circular buffer
            start = ((start + 1) == PLOT_WIDTH) ? 0 : (start + 1);
        }
    }
    PT_END(pt) ;
}

// User input thread. User can change draw speed
static PT_THREAD (protothread_serial(struct pt *pt))
{
    PT_BEGIN(pt) ;
    static char classifier ;
    static float value;
    while(1) {
        sprintf(pt_serial_out_buffer, "Command (a/p/i/d): ");
        serial_write;
        serial_read;

        sscanf(pt_serial_in_buffer, " %c", &classifier);

        sprintf(pt_serial_out_buffer, "Enter value: ");
        serial_write;
        serial_read;

        if (sscanf(pt_serial_in_buffer, "%f", &value) == 1) {
            if (classifier == 'a') {
                target_angle = value;
                integral_error = 0.0f;
            }
            else if (classifier == 'p') {
                kp = value;
            }
            else if (classifier == 'd') {
                kd = value;
            }
            else if (classifier == 'i') {
                ki = value;
                integral_error = 0.0f;
            }
            printf("Target: %.2f | Kp: %.2f | Ki: %.2f | Kd: %.2f\n", target_angle, kp, ki, kd);
        }
    }
    PT_END(pt) ;
 }

static PT_THREAD (protothread_blinky(struct pt *pt)){
    PT_BEGIN(pt);
    while (1){
        gpio_put(25, !gpio_get(25));
        PT_YIELD_usec(500000);
    }
    PT_END(pt);
}

// Button Configuration
static PT_THREAD(protothread_button(struct pt *pt)) {
    PT_BEGIN(pt);

    static bool was_pressed; 
    static bool pressed;
    static uint64_t elapsed;

    was_pressed = false;

    while (1) {
        pressed = (gpio_get(BUTTON_PIN) == 0);

        if (pressed) {
            // Holding button: motor off
            motor_enabled = false;
            sequence_active = false;
            integral_error = 0.0f;
            filtered_control = 0.0f;
        } else if (was_pressed) {
            // Button just released: start sequence
            sequence_start = time_us_64();
            sequence_active = true;
            target_angle = HORIZONTAL_ANGLE;
            integral_error = 0.0f;
            motor_enabled = true;
        } else if (sequence_active) {
            elapsed = time_us_64() - sequence_start;
            if (elapsed >= 15000000ULL) {
                target_angle = HORIZONTAL_ANGLE;
            }
            else if (elapsed >= 10000000ULL) {
                target_angle = DOWN_ANGLE;
            }
            else if (elapsed >= 5000000ULL) {
                target_angle = UP_ANGLE;
            }
        }
        was_pressed = pressed;
        PT_YIELD_usec(10000);
    }
    PT_END(pt);
}

// Entry point for core 1
void core1_entry() {
    gpio_init(15) ;
    gpio_set_dir(15, GPIO_OUT) ;
    gpio_put(15, 0) ;
    pt_add_thread(protothread_draw) ;
    pt_schedule_start ;
}

// main
int main() {
    // Overclock
    set_sys_clock_khz(150000, true) ;

    // Initialize stdio
    stdio_init_all();

    // Initialize VGA
    initVGA() ;

    ////////////////////////////////////////////////////////////////////////
    ///////////////////////// I2C CONFIGURATION ////////////////////////////
    i2c_init(I2C_CHAN, I2C_BAUD_RATE) ;
    gpio_set_function(SDA_PIN, GPIO_FUNC_I2C) ;
    gpio_set_function(SCL_PIN, GPIO_FUNC_I2C) ;

    // MPU6050 initialization
    mpu6050_reset();
    mpu6050_read_raw(acceleration, gyro);

    ////////////////////////////////////////////////////////////////////////
    ///////////////////////// PWM CONFIGURATION ////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    // Tell GPIO's 4,5 that they allocated to the PWM
    gpio_set_function(5, GPIO_FUNC_PWM);
    gpio_set_function(4, GPIO_FUNC_PWM);

    // Find out which PWM slice is connected to GPIO 5 (it's slice 2, same for 4)
    slice_num = pwm_gpio_to_slice_num(5);

    // Mask our slice's IRQ output into the PWM block's single interrupt line,
    // and register our interrupt handler
    pwm_clear_irq(slice_num);
    pwm_set_irq_enabled(slice_num, true);
    irq_set_exclusive_handler(PWM_IRQ_WRAP, on_pwm_wrap);
    irq_set_enabled(PWM_IRQ_WRAP, true);

    // This section configures the period of the PWM signals
    pwm_set_wrap(slice_num, WRAPVAL) ;
    pwm_set_clkdiv(slice_num, CLKDIV) ;

    // This sets duty cycle
    pwm_set_chan_level(slice_num, PWM_CHAN_B, 0);
    pwm_set_chan_level(slice_num, PWM_CHAN_A, 0);

    // Start the channel
    pwm_set_mask_enabled((1u << slice_num));

    ////////////////////////////////////////////////////////////////////////
    ///////////////////////////// ROCK AND ROLL ////////////////////////////
    ////////////////////////////////////////////////////////////////////////
    // start core 1 
    multicore_reset_core1();
    multicore_launch_core1(core1_entry);

    // start core 0
    gpio_init(14) ;
    gpio_set_dir(14, GPIO_OUT) ;
    gpio_put(14, 0) ;
    gpio_init(14);
    gpio_set_dir(14, GPIO_IN);
    gpio_pull_up(14);

    // button pressing
    gpio_init(BUTTON_PIN);
    gpio_set_dir(BUTTON_PIN, GPIO_IN);
    gpio_pull_up(BUTTON_PIN);

    gpio_init(25) ;
    gpio_set_dir(25, GPIO_OUT) ;
    gpio_put(25, 0) ;
    pt_add_thread(protothread_serial) ;
    pt_add_thread(protothread_button);
    pt_add_thread(protothread_blinky);
    pt_schedule_start ;
}