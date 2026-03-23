/******************************************************************************
 * Project 6: Path Tracing – Line Sensor
 * Objective: Accurately trace a specified path.
 *
 * Components:
 *   • FRDM KL46Z
 *   • Breadboard, frames
 *   • Batteries, charger and holder
 *   • Motors with Encoders and motor driver
 *   • Wheels and ball castor
 *   • Connecting Wires, Ribbon cables, screws
 *   • Servo, HC-SR04 Ultrasonic Sensor, and mount
 *   • Two Line Sensors (labeled "QA")
 *
 * Description:
 *   This program builds on the encoder-based PID speed control and obstacle
 *   avoidance code from Project 5. In addition, it uses two ADC channels to read
 *   the line sensor values (mounted at the far left and right in front of the wheels)
 *   and adjusts the left/right motor speeds to keep the robot following a black line.
 *
 *   When the board is powered on, the robot waits for a start button press. After
 *   a 2-second delay it begins following the line while constantly checking for
 *   close objects using the HC-SR04 ultrasonic sensor. If an obstacle is detected,
 *   it stops, avoids the obstacle, and then returns to the line.
 *
 *   The robot also monitors the sensors to decide when one full circle is completed.
 *
 * Author:  Your Name
 * Date:    2025-03-02 (Modified for Project 6)
 ******************************************************************************/

#include "MKL46Z4.h"

// -----------------------------------------------------------------------------
// Pin Definitions (numeric indices)
// -----------------------------------------------------------------------------

// Motor A direction pins on Port B
#define AIN1_PIN                0U  // PTB0
#define AIN2_PIN                1U  // PTB1

// Motor B direction pins on Port C
#define BIN1_PIN                1U  // PTC1
#define BIN2_PIN                2U  // PTC2

// PWM pins on Port B
#define PWMA_PIN                2U  // PTB2, TPM2_CH0
#define PWMB_PIN                3U  // PTB3, TPM2_CH1

// Standby pin on Port B
#define STBY_PIN                9U  // PTB9

// Pushbuttons on Port C (active low)
#define SW1_PIN                 3U  // PTC3
#define SW2_PIN                 12U // PTC12

// Encoder pins on Port A
#define ENCODER_A_A_PIN         6U   // PTA6, Motor A Phase A
#define ENCODER_A_B_PIN         7U   // PTA7, Motor A Phase B
#define ENCODER_B_A_PIN         14U  // PTA14, Motor B Phase A
#define ENCODER_B_B_PIN         15U  // PTA15, Motor B Phase B

// Servo pin on Port A
#define SERVO_PIN               12U // PTA12, TPM1_CH0

// Ultrasonic sensor pins
#define TRIGGER_PIN             2U  // PTD2
#define ECHO_PIN                13U // PTA13, TPM1_CH1

// -----------------------------------------------------------------------------
// Line Sensor (ADC) Definitions
// -----------------------------------------------------------------------------
// These two ADC channels are associated with the line sensors on Port E pins 16 and 17.
// The channel numbers below are placeholders – please adjust them based on your board's ADC mapping.
#define LINE_SENSOR_LEFT_CHANNEL   3U   // ADC channel for left line sensor (PTE16)
#define LINE_SENSOR_RIGHT_CHANNEL  4U   // ADC channel for right line sensor (PTE17)
#define LINE_THRESHOLD             2000 // ADC threshold for detecting black (calibrate as needed)
#define BASE_SPEED                 50   // Base setpoint (pulses/100ms) for PID control
#define LINE_CORRECTION            10   // Correction factor for differential motor setpoints

// -----------------------------------------------------------------------------
// Global Variables for Encoder, PID, and Sensors
// -----------------------------------------------------------------------------
volatile int encoder_count_A = 0;  // Encoder count for Motor A
volatile int encoder_count_B = 0;  // Encoder count for Motor B
int setpoint_A = BASE_SPEED;       // Desired pulses per 100ms (magnitude)
int setpoint_B = BASE_SPEED;       // Desired pulses per 100ms (magnitude)
int prev_encoder_count_A = 0;
int prev_encoder_count_B = 0;
int integral_A = 0;
int prev_error_A = 0;
int integral_B = 0;
int prev_error_B = 0;
int pid_enabled = 0;
int move_counter = 0;

// PID constants (tuned for consistency across surfaces)
const int Kp = 2;                  // Proportional gain
const int Ki = 1;                  // Integral gain
const int Kd = 0;                  // Derivative gain (not used)
const int INTEGRAL_MAX = 1000;     // Anti-windup limit

// Ultrasonic sensor variables
volatile unsigned int echo_start = 0;
volatile unsigned int echo_end = 0;
volatile int echo_done = 0;

// SysTick timer for precise timing
volatile unsigned int millis = 0;

// -----------------------------------------------------------------------------
// Function Prototypes
// -----------------------------------------------------------------------------
static void delay(unsigned short ms);
static void delay_us(unsigned short us);
static void init_hardware(void);
static void init_ADC(void);
static uint16_t readADC(uint8_t channel);
static int readLineSensorLeft(void);
static int readLineSensorRight(void);
static void setMotorADir(unsigned int dir);
static void setMotorBDir(unsigned int dir);
static void stopMotors(void);
static void moveStraightPID(unsigned short seconds, int speed);
static void driveForwardPID(unsigned short ms, int speed);
static void turnRight90(void);
static void turnLeft90(void);
static void turnRight180(void);
static void setServoStraight(void);
static void setServoLeft(void);
static void setServoRight(void);
static int measureDistance(void);
static void avoidObstacle(void);

// -----------------------------------------------------------------------------
// Interrupt Handlers
// -----------------------------------------------------------------------------
void PORTA_IRQHandler(void)
{
    if (PORTA->ISFR & (1 << ENCODER_A_A_PIN))
    {
        if (PTA->PDIR & (1 << ENCODER_A_B_PIN))
            encoder_count_A--;
        else
            encoder_count_A++;
        PORTA->ISFR = (1 << ENCODER_A_A_PIN);
    }
    if (PORTA->ISFR & (1 << ENCODER_B_A_PIN))
    {
        if (PTA->PDIR & (1 << ENCODER_B_B_PIN))
            encoder_count_B--;
        else
            encoder_count_B++;
        PORTA->ISFR = (1 << ENCODER_B_A_PIN);
    }
}

void PIT_IRQHandler(void)
{
    if (PIT->CHANNEL[0].TFLG & (1 << 0))
    {
        PIT->CHANNEL[0].TFLG = (1 << 0);

        if (pid_enabled)
        {
            int speed_A = encoder_count_A - prev_encoder_count_A;
            int speed_B = encoder_count_B - prev_encoder_count_B;
            prev_encoder_count_A = encoder_count_A;
            prev_encoder_count_B = encoder_count_B;
            int abs_speed_A = (speed_A > 0) ? speed_A : -speed_A;
            int abs_speed_B = (speed_B > 0) ? speed_B : -speed_B;

            int error_A = setpoint_A - abs_speed_A;
            integral_A += error_A;
            if (integral_A > INTEGRAL_MAX) integral_A = INTEGRAL_MAX;
            if (integral_A < -INTEGRAL_MAX) integral_A = -INTEGRAL_MAX;
            int derivative_A = error_A - prev_error_A;
            prev_error_A = error_A;
            int output_A = Kp * error_A + Ki * integral_A + Kd * derivative_A;
            int duty_A = TPM2->CONTROLS[0].CnV + output_A;
            if (duty_A < 0) duty_A = 0;
            if (duty_A > TPM2->MOD) duty_A = TPM2->MOD;
            TPM2->CONTROLS[0].CnV = duty_A;

            int error_B = setpoint_B - abs_speed_B;
            integral_B += error_B;
            if (integral_B > INTEGRAL_MAX) integral_B = INTEGRAL_MAX;
            if (integral_B < -INTEGRAL_MAX) integral_B = -INTEGRAL_MAX;
            int derivative_B = error_B - prev_error_B;
            prev_error_B = error_B;
            int output_B = Kp * error_B + Ki * integral_B + Kd * derivative_B;
            int duty_B = TPM2->CONTROLS[1].CnV + output_B;
            if (duty_B < 0) duty_B = 0;
            if (duty_B > TPM2->MOD) duty_B = TPM2->MOD;
            TPM2->CONTROLS[1].CnV = duty_B;

            move_counter++;
            // Removed 6-second limit to allow continuous movement
        }
    }
}

void TPM1_IRQHandler(void)
{
    if (TPM1->STATUS & (1 << 1)) // CH1 flag
    {
        unsigned int timestamp = TPM1->CONTROLS[1].CnV;
        if (PTA->PDIR & (1 << ECHO_PIN)) // Echo high
            echo_start = timestamp;
        else // Echo low
        {
            echo_end = timestamp;
            echo_done = 1;
        }
        TPM1->STATUS = (1 << 1);
    }
}

void SysTick_Handler(void)
{
    millis++;
}

// -----------------------------------------------------------------------------
// MAIN
// -----------------------------------------------------------------------------
int main(void)
{
    init_hardware();
    PTB->PSOR = (1 << STBY_PIN); // Enable motor driver

    while (1)
    {
        if (!(PTC->PDIR & (1 << SW1_PIN)))
        {
            delay(50);
            while (!(PTC->PDIR & (1 << SW1_PIN))) {} // Wait for button release
            delay(2000); // Wait 2s as per specifications

            // Initialize motion and record starting time for full-circle detection
            unsigned int circle_start_time = millis;
            setMotorADir(1); // FORWARD
            setMotorBDir(1); // FORWARD
            pid_enabled = 1;
            setpoint_A = BASE_SPEED;
            setpoint_B = BASE_SPEED;

            while (pid_enabled)
            {
                // Keep servo straight
                setServoStraight();

                // Check for obstacles
                int distance = measureDistance();
                if (distance < 20 && distance != -1) // 20cm threshold
                {
                    stopMotors();
                    pid_enabled = 0;
                    avoidObstacle();
                    break;
                }

                // --- Line Sensor Based Steering Adjustment ---
                int left_line = readLineSensorLeft();
                int right_line = readLineSensorRight();

                // Simple differential control based on line sensor readings:
                // If only one sensor sees the black line (i.e. a value below LINE_THRESHOLD)
                // adjust motor setpoints so that the robot will turn toward the line.
                if ((left_line < LINE_THRESHOLD) && (right_line >= LINE_THRESHOLD))
                {
                    // Left sensor sees black: robot is deviating; slow left motor, speed up right motor
                    setpoint_A = BASE_SPEED - LINE_CORRECTION;
                    setpoint_B = BASE_SPEED + LINE_CORRECTION;
                }
                else if ((right_line < LINE_THRESHOLD) && (left_line >= LINE_THRESHOLD))
                {
                    // Right sensor sees black: robot is deviating the other way; slow right motor, speed up left motor
                    setpoint_A = BASE_SPEED + LINE_CORRECTION;
                    setpoint_B = BASE_SPEED - LINE_CORRECTION;
                }
                else
                {
                    // Otherwise, drive straight
                    setpoint_A = BASE_SPEED;
                    setpoint_B = BASE_SPEED;
                }

                // Check for "full circle" condition:
                // After an initial delay (here, 5 seconds), if both sensors detect black (i.e. the starting line),
                // assume the circle is complete and stop the robot.
                if ((millis - circle_start_time > 5000) &&
                    (left_line < LINE_THRESHOLD) && (right_line < LINE_THRESHOLD))
                {
                    stopMotors();
                    pid_enabled = 0;
                    break;
                }
                delay(100); // Loop every 100ms
            }
        }
    }
    return 0;
}

// -----------------------------------------------------------------------------
// HARDWARE INITIALIZATION
// -----------------------------------------------------------------------------
static void init_hardware(void)
{
    SystemCoreClockUpdate();

    // Enable clocks for PORTA, PORTB, PORTC, PORTD, and PORTE
    SIM->SCGC5 |= (1 << 9) | (1 << 10) | (1 << 11) | (1 << 12) | (1 << 13); // PORTA, B, C, D, and E
    // Enable clocks for TPM modules and PIT are already set in previous code
    SIM->SCGC6 |= (1 << 26) | (1 << 24) | (1 << 21);

    // ---------------------------
    // Motor and PWM Setup (unchanged)
    // ---------------------------
    // Motor A direction pins (GPIO)
    PORTB->PCR[AIN1_PIN] = (1 << 8);
    PORTB->PCR[AIN2_PIN] = (1 << 8);
    PTB->PDDR |= (1 << AIN1_PIN) | (1 << AIN2_PIN);

    // Motor B direction pins (GPIO)
    PORTC->PCR[BIN1_PIN] = (1 << 8);
    PORTC->PCR[BIN2_PIN] = (1 << 8);
    PTC->PDDR |= (1 << BIN1_PIN) | (1 << BIN2_PIN);

    // PWM pins (TPM2_CH0, TPM2_CH1)
    PORTB->PCR[PWMA_PIN] = (3 << 8);
    PORTB->PCR[PWMB_PIN] = (3 << 8);
    SIM->SOPT2 |= (1 << 24); // TPM clock = MCGFLLCLK (~20.97152 MHz)
    TPM2->SC = (0 << 3);     // Prescaler = 1
    TPM2->MOD = 2097;        // 10 kHz PWM
    TPM2->CONTROLS[0].CnSC = (1 << 5) | (1 << 3); // High-true PWM
    TPM2->CONTROLS[1].CnSC = (1 << 5) | (1 << 3);
    TPM2->CONTROLS[0].CnV = 0;
    TPM2->CONTROLS[1].CnV = 0;
    TPM2->SC |= (1 << 0);    // Enable TPM2

    // Standby pin (GPIO)
    PORTB->PCR[STBY_PIN] = (1 << 8);
    PTB->PDDR |= (1 << STBY_PIN);
    PTB->PCOR = (1 << STBY_PIN);

    // Switches (GPIO with pull-ups)
    PORTC->PCR[SW1_PIN] = (1 << 8) | (1 << 1) | (1 << 0);
    PORTC->PCR[SW2_PIN] = (1 << 8) | (1 << 1) | (1 << 0);
    PTC->PDDR &= ~((1 << SW1_PIN) | (1 << SW2_PIN));

    // Encoders (GPIO with interrupts on Phase A)
    PORTA->PCR[ENCODER_A_A_PIN] = (1 << 8) | (9 << 16);
    PORTA->PCR[ENCODER_A_B_PIN] = (1 << 8);
    PORTA->PCR[ENCODER_B_A_PIN] = (1 << 8) | (9 << 16);
    PORTA->PCR[ENCODER_B_B_PIN] = (1 << 8);
    NVIC->ISER[0] |= (1 << 30); // PORTA_IRQn = 30

    // PIT for 100ms intervals
    PIT->MCR = 0;
    PIT->CHANNEL[0].LDVAL = 2097152 - 1; // 100ms at 20.97152 MHz
    PIT->CHANNEL[0].TCTRL = (1 << 1) | (1 << 0);
    NVIC->ISER[0] |= (1 << 22); // PIT_IRQn = 22

    // Servo PWM on PTA12 (TPM1_CH0)
    PORTA->PCR[SERVO_PIN] = (3 << 8);
    SIM->SCGC6 |= (1 << 24); // Enable TPM1
    TPM1->SC = (7 << 3);     // Prescaler = 128, 163840 Hz
    TPM1->MOD = 3277;        // 50 Hz PWM
    TPM1->CONTROLS[0].CnSC = (1 << 5) | (1 << 3);
    TPM1->CONTROLS[0].CnV = 246; // Center position (90°)
    TPM1->SC |= (1 << 0);

    // Ultrasonic sensor
    PORTD->PCR[TRIGGER_PIN] = (1 << 8); // PTD2 as GPIO
    PTD->PDDR |= (1 << TRIGGER_PIN);
    PORTA->PCR[ECHO_PIN] = (3 << 8);    // PTA13 configured for TPM1_CH1 (input capture)
    TPM1->CONTROLS[1].CnSC = (1 << 6) | (1 << 2) | (1 << 3); // Input capture on both edges
    NVIC->ISER[0] |= (1 << 18); // TPM1_IRQn = 18

    // SysTick for 1ms ticks
    SysTick->LOAD = (20971520 / 1000) - 1; // 1ms at 20.97152 MHz
    SysTick->VAL = 0;
    SysTick->CTRL = (1 << 2) | (1 << 1) | (1 << 0); // Core clock, interrupt, enable

    // ---------------------------
    // ADC Initialization for Line Sensors
    // ---------------------------
    init_ADC();
}

// -----------------------------------------------------------------------------
// ADC INITIALIZATION and Reading Functions
// -----------------------------------------------------------------------------
static void init_ADC(void)
{
    // Enable clock for ADC0 (assume bit 27 in SIM->SCGC6 corresponds to ADC0)
    SIM->SCGC6 |= (1 << 27);

    // Configure PORTE pins 16 and 17 for analog input (line sensors)
    PORTE->PCR[16] = 0; // MUX = 0 for analog function (no digital input)
    PORTE->PCR[17] = 0;

    // Configure ADC0:
    // Set 12-bit conversion (MODE=1) with default settings.
    // (Adjust additional parameters such as sample time if needed.)
    ADC0->CFG1 = (1 << 2);  // This sets MODE=1 (12-bit) with default clock/divider
}

static uint16_t readADC(uint8_t channel)
{
    // Start conversion on specified channel.
    ADC0->SC1[0] = channel;
    // Wait for conversion to complete (COCO bit in SC1[0] becomes 1)
    while (!(ADC0->SC1[0] & (1 << 7))) {}
    return ADC0->R[0];
}

static int readLineSensorLeft(void)
{
    return (int)readADC(LINE_SENSOR_LEFT_CHANNEL);
}

static int readLineSensorRight(void)
{
    return (int)readADC(LINE_SENSOR_RIGHT_CHANNEL);
}

// -----------------------------------------------------------------------------
// DELAY FUNCTIONS
// -----------------------------------------------------------------------------
static void delay(unsigned short ms)
{
    unsigned int start = millis;
    while (millis - start < ms) {}
}

static void delay_us(unsigned short us)
{
    for (volatile unsigned int i = 0; i < us * 5; i++) // Approx 1us per 5 cycles
    {
        __asm("NOP");
    }
}

// -----------------------------------------------------------------------------
// MOTOR CONTROL FUNCTIONS
// -----------------------------------------------------------------------------
static void setMotorADir(unsigned int dir)
{
    if (dir == 1) // FORWARD
    {
        PTB->PSOR = (1 << AIN1_PIN);
        PTB->PCOR = (1 << AIN2_PIN);
    }
    else if (dir == 2) // BACKWARD
    {
        PTB->PCOR = (1 << AIN1_PIN);
        PTB->PSOR = (1 << AIN2_PIN);
    }
    else // STOP
    {
        PTB->PCOR = (1 << AIN1_PIN);
        PTB->PCOR = (1 << AIN2_PIN);
    }
}

static void setMotorBDir(unsigned int dir)
{
    if (dir == 1) // FORWARD
    {
        PTC->PSOR = (1 << BIN1_PIN);
        PTC->PCOR = (1 << BIN2_PIN);
    }
    else if (dir == 2) // BACKWARD
    {
        PTC->PCOR = (1 << BIN1_PIN);
        PTC->PSOR = (1 << BIN2_PIN);
    }
    else // STOP
    {
        PTC->PCOR = (1 << BIN1_PIN);
        PTC->PCOR = (1 << BIN2_PIN);
    }
}

static void stopMotors(void)
{
    setMotorADir(0);
    setMotorBDir(0);
    TPM2->CONTROLS[0].CnV = 0;
    TPM2->CONTROLS[1].CnV = 0;
}

// -----------------------------------------------------------------------------
// PID-CONTROLLED MOVEMENTS
// -----------------------------------------------------------------------------
static void moveStraightPID(unsigned short seconds, int speed)
{
    setMotorADir(1);
    setMotorBDir(1);
    setpoint_A = speed;
    setpoint_B = speed;
    int initial_duty = TPM2->MOD / 4;
    TPM2->CONTROLS[0].CnV = initial_duty;
    TPM2->CONTROLS[1].CnV = initial_duty;
    integral_A = 0; prev_error_A = 0;
    integral_B = 0; prev_error_B = 0;
    prev_encoder_count_A = encoder_count_A;
    prev_encoder_count_B = encoder_count_B;
    move_counter = 0;
    pid_enabled = 1;
    while (pid_enabled) { delay(100); }
}

static void driveForwardPID(unsigned short ms, int speed)
{
    setMotorADir(1);
    setMotorBDir(1);
    setpoint_A = speed;
    setpoint_B = speed;
    int initial_duty = TPM2->MOD / 4;
    TPM2->CONTROLS[0].CnV = initial_duty;
    TPM2->CONTROLS[1].CnV = initial_duty;
    pid_enabled = 1;
    delay(ms);
    stopMotors();
    pid_enabled = 0;
}

// -----------------------------------------------------------------------------
// TURNING FUNCTIONS (Time-based)
// -----------------------------------------------------------------------------
static void turnRight90(void)
{
    setMotorADir(1);
    setMotorBDir(2);
    TPM2->CONTROLS[0].CnV = TPM2->MOD / 2;
    TPM2->CONTROLS[1].CnV = TPM2->MOD / 2;
    delay(500); // Adjust for 90° turn
    stopMotors();
}

static void turnLeft90(void)
{
    setMotorADir(2);
    setMotorBDir(1);
    TPM2->CONTROLS[0].CnV = TPM2->MOD / 2;
    TPM2->CONTROLS[1].CnV = TPM2->MOD / 2;
    delay(500); // Adjust for 90° turn
    stopMotors();
}

static void turnRight180(void)
{
    setMotorADir(1);
    setMotorBDir(2);
    TPM2->CONTROLS[0].CnV = TPM2->MOD / 2;
    TPM2->CONTROLS[1].CnV = TPM2->MOD / 2;
    delay(1000); // Adjust for 180° turn
    stopMotors();
}

// -----------------------------------------------------------------------------
// SERVO CONTROL FUNCTIONS
// -----------------------------------------------------------------------------
static void setServoStraight(void)
{
    TPM1->CONTROLS[0].CnV = 246; // 1.5ms pulse width => 90° (center)
    delay(200); // Wait for servo to move
}

static void setServoLeft(void)
{
    TPM1->CONTROLS[0].CnV = 164; // ~1ms pulse width => 0° (left)
    delay(200);
}

static void setServoRight(void)
{
    TPM1->CONTROLS[0].CnV = 328; // ~2ms pulse width => 180° (right)
    delay(200);
}

// -----------------------------------------------------------------------------
// DISTANCE MEASUREMENT (Ultrasonic Sensor)
// -----------------------------------------------------------------------------
static int measureDistance(void)
{
    PTD->PSOR = (1 << TRIGGER_PIN);
    delay_us(10);
    PTD->PCOR = (1 << TRIGGER_PIN);

    echo_done = 0;
    unsigned int start = millis;
    while (!echo_done && (millis - start < 50)) {}  // Wait up to 50ms
    if (!echo_done) return -1;

    unsigned int pulse_width = echo_end - echo_start;
    if (echo_end < echo_start)
        pulse_width += 65536; // Handle timer overflow (TPM1 MOD=65535)

    // Calculate time in microseconds: conversion depends on TPM1 clock (here, 163840 Hz)
    unsigned long long time_us = ((unsigned long long)pulse_width * 1000000) / 163840;
    int distance = (int)(time_us / 58); // in centimeters (per HC-SR04 datasheet)
    return distance;
}

// -----------------------------------------------------------------------------
// OBSTACLE AVOIDANCE
// -----------------------------------------------------------------------------
static void avoidObstacle(void)
{
    setServoRight();
    int distance_right = measureDistance();
    setServoLeft();
    int distance_left = measureDistance();
    setServoStraight();

    if (distance_right > 20 || distance_right == -1)
    {
        turnRight90();
        driveForwardPID(1000, BASE_SPEED);
        turnLeft90();
    }
    else if (distance_left > 20 || distance_left == -1)
    {
        turnLeft90();
        driveForwardPID(1000, BASE_SPEED);
        turnRight90();
    }
    else
    {
        turnRight180();
    }

    setMotorADir(1);
    setMotorBDir(1);
    pid_enabled = 1;
}

// -----------------------------------------------------------------------------
// OPTIONAL: UART Debugging (Uncomment if needed)
// -----------------------------------------------------------------------------
// void init_uart(void) {
//     SIM->SCGC4 |= (1 << 10); // Enable UART0 clock
//     SIM->SCGC5 |= (1 << 10); // Enable PORTB clock
//     PORTB->PCR[1] = (2 << 8); // PTB1 as UART0_TX
//     UART0->BDH = 0;
//     UART0->BDL = 137; // Baud rate ~9600 at 20.97152 MHz
//     UART0->C2 = (1 << 3) | (1 << 2); // Enable TX and RX
// }
//
// void uart_put_char(char c) {
//     while (!(UART0->S1 & (1 << 7))); // Wait for transmit buffer empty
//     UART0->D = c;
// }
