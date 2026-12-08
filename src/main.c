#include "stm32f4xx.h"
#include "SysClock180MHz.h"
#include "IRSensors.h"
#include "servo.h"
#include "ssd.h"
#include "RadarServo.h"
#include "HCSR04.h"

#define IR1_THRESHOLD 1923U
#define IR2_THRESHOLD 1883U
#define IR3_THRESHOLD 1868U
#define IR4_THRESHOLD 1850U
#define IR5_THRESHOLD 1991U

//speed control settings in tenths of rpm
#define TARGET_RPM_X10 350 //35 rpm, adjust after hardware testing
#define TURN_RPM_X10 250 //25 rpm for gentle steering
#define SHARP_TURN_RPM_X10 200
#define MAX_TARGET_RPM_X10 1400
#define CORRECTION_MAX_US 220U
#define CONTROL_DEADBAND_X10 15 //no correction within +/- 1.5 rpm
#define CONTROL_STEP_DIVISOR 16
#define CONTROL_MAX_STEP_US 10
#define CONTROL_SETTLE_WINDOWS 1U
#define CONTROL_LOSS_WINDOWS 5U
#define CONTROL_TRIM_MAX_US 30
#define LEFT_FORWARD_SIGN 1
#define RIGHT_FORWARD_SIGN -1

#define FEEDBACK_CYCLE_MIN_US 1000U
#define FEEDBACK_CYCLE_MAX_US 1200U
#define FEEDBACK_TIMEOUT_MS 25U
#define RPM_WINDOW_MS 100U
#define DUTY_MIN_X10 29
#define DUTY_MAX_X10 971

#define CROSS_MS 300U
#define GAP_FORWARD_MS 1500U
#define FINISH_ENABLE_MS 90000U
#define RECOVERY_HOLD_MS 150U
#define RECOVERY_REVERSE_MS 1000U
#define RECOVERY_REVERSE_RPM_X10 300
#define RECOVERY_FIRST_MS 600U
#define RECOVERY_SECOND_MS 1250U
#define LINE_LOSS_MS 4000U
#define RECOVERY_RPM_X10 300 //30 rpm for recovery pivots
#define FINISH_MARKER_MS 15U

#define RADAR_SETTLE_MS 500U
#define RADAR_SAMPLE_MS 70U

#define ROBOT_WAITING 0U
#define ROBOT_RUNNING 1U
#define ROBOT_STOPPED 2U
#define ROBOT_LINE_COMPLETE 3U
#define ROBOT_NAVIGATING 4U
#define ROBOT_BARRIER_COMPLETE 5U
#define ROBOT_PARKING 6U
#define ROBOT_PARK_TEST_DONE 7U

//initial navigation test settings; calibrate on the actual course
#define NAV_ENABLE_MOTION 1U
#define NAV_RPM_X10 350
#define NAV_TURN_MS 600U
#define NAV_STEP_MS 1000U
#define NAV_MAX_STEPS 24U
#define NAV_FRONT_MIN_X10 300U
#define NAV_SIDE_MIN_X10 120U
#define NAV_CHOICE_MARGIN_X10 100U
#define NAV_SIDE_NEAR_X10 450U
#define NAV_EDGE_RISE_X10 200U
#define NAV_REAR_CLEAR_STEPS 3U
#define NAV_TURN 0U
#define NAV_SCAN 1U
#define NAV_STEP 2U

//parking calibration settings; enable automatic parking only after floor tests
#define PARK_ENABLE_AUTO 1U
#define PARK_TEST_ONLY 0U
#define PARK_TEST_DIRECTION 1
#define PARK_ALIGN_SIGN 1
#define PARK_RPM_X10 350
#define PARK_ALIGN_MS 1200U
#define PARK_SETTLE_MS 300U
#define PARK_REVERSE_MS 1500U
#define PARK_ALIGN 0U
#define PARK_SETTLE 1U
#define PARK_REVERSE 2U

typedef struct {
    uint16_t last_rise;
    uint16_t cycle_us;
    uint16_t high_us;
    uint8_t have_rise;
    uint8_t have_cycle;
    int32_t angle_x10;
    uint32_t good_cycles;
    uint32_t last_good_ms;
} FeedbackState;

typedef struct {
    uint32_t previous_cycles;
    int32_t previous_angle_x10;
    uint8_t started;
} SpeedWindow;

typedef struct {
    uint8_t running;
    uint8_t settle;
    uint8_t loss;
    int16_t trim[2]; 
} SideControl;

volatile uint32_t robotState = ROBOT_WAITING;
volatile uint32_t msTicks = 0U;
volatile uint32_t linesCrossed = 0U;
volatile FeedbackState leftFeedback = {0};
volatile FeedbackState rightFeedback = {0};
volatile int32_t left_rpm_x10 = 0;
volatile int32_t right_rpm_x10 = 0;
volatile uint8_t left_feedback_valid = 0;
volatile uint8_t right_feedback_valid = 0;
volatile int8_t left_dir = 0; //+1 forward, 0 stop
volatile int8_t right_dir = 0; //+1 forward, 0 stop
volatile uint16_t left_correction_us = 0;
volatile uint16_t right_correction_us = 0;
volatile int32_t target_rpm_x10 = TARGET_RPM_X10;
volatile int32_t left_target_rpm_x10 = 0;
volatile int32_t right_target_rpm_x10 = 0;
static SideControl leftControl = {0};
static SideControl rightControl = {0};

void SysTick_Handler(void)
{
    msTicks++;
    SSD_ScanNext();
}

static void Feedback_Rising(volatile FeedbackState *feedback, uint16_t time)
{
    if (feedback->have_rise) {
        feedback->cycle_us = (uint16_t)(time - feedback->last_rise);
        feedback->have_cycle = 1;
    }
    feedback->last_rise = time;
    feedback->have_rise = 1;
}

static void Feedback_Falling(volatile FeedbackState *feedback, uint16_t time)
{
    if (!feedback->have_rise || !feedback->have_cycle) {
        return;
    }

    uint16_t high = (uint16_t)(time - feedback->last_rise);
    uint16_t cycle = feedback->cycle_us;
    if (cycle < FEEDBACK_CYCLE_MIN_US || cycle > FEEDBACK_CYCLE_MAX_US ||
        high == 0U || high >= cycle) {
        return;
    }

    int32_t duty = ((int32_t)high * 1000) / cycle;
    if (duty < DUTY_MIN_X10) {
        duty = DUTY_MIN_X10;
    } else if (duty > DUTY_MAX_X10) {
        duty = DUTY_MAX_X10;
    }

    int32_t angle = ((duty - DUTY_MIN_X10) * 3600) / (DUTY_MAX_X10 - DUTY_MIN_X10);
    if (angle >= 3600) {
        angle = 3599;
    }

    feedback->high_us = high;
    feedback->angle_x10 = angle;
    feedback->good_cycles++;
    feedback->last_good_ms = msTicks;
}

void TIM1_CC_IRQHandler(void)
{
    uint32_t status = TIM1->SR;
    uint32_t right_error = status & (TIM_SR_CC1OF | TIM_SR_CC2OF);
    uint32_t left_error = status & (TIM_SR_CC3OF | TIM_SR_CC4OF);

    if (right_error) {
        rightFeedback.have_rise = 0;
        rightFeedback.have_cycle = 0;
    }
    if (left_error) {
        leftFeedback.have_rise = 0;
        leftFeedback.have_cycle = 0;
    }

    if (status & TIM_SR_CC1IF) {
        uint16_t time = (uint16_t)TIM1->CCR1; //right rising edge
        if (!right_error) {
            Feedback_Rising(&rightFeedback, time);
        }
    }
    if (status & TIM_SR_CC2IF) {
        uint16_t time = (uint16_t)TIM1->CCR2; //right falling edge
        if (!right_error) {
            Feedback_Falling(&rightFeedback, time);
        }
    }
    if (status & TIM_SR_CC3IF) {
        uint16_t time = (uint16_t)TIM1->CCR3; //left rising edge
        if (!left_error) {
            Feedback_Rising(&leftFeedback, time);
        }
    }
    if (status & TIM_SR_CC4IF) {
        uint16_t time = (uint16_t)TIM1->CCR4; //left falling edge
        if (!left_error) {
            Feedback_Falling(&leftFeedback, time);
        }
    }

    if (right_error || left_error) {
        TIM1->SR = ~(right_error | left_error); //clear overcapture flags
    }
}

static void Feedback_Init(void)
{
    //PE9 TIM1_CH1 and PE13 TIM1_CH3, AF1
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    RCC->APB2ENR |= RCC_APB2ENR_TIM1EN;
    (void)RCC->AHB1ENR;
    (void)RCC->APB2ENR;

    GPIOE->AFR[1] &= ~((0xFU << ((9 - 8) * 4)) | (0xFU << ((13 - 8) * 4)));
    GPIOE->AFR[1] |=  ((0x1U << ((9 - 8) * 4)) | (0x1U << ((13 - 8) * 4)));
    GPIOE->MODER &= ~((0x3U << (9 * 2)) | (0x3U << (13 * 2)));
    GPIOE->MODER |=  ((0x2U << (9 * 2)) | (0x2U << (13 * 2)));

    //TIM1 1 MHz 
    TIM1->CR1 = 0;
    TIM1->CCER = 0;
    TIM1->DIER = 0;
    TIM1->PSC = 179;
    TIM1->ARR = 0xFFFF;

    //CH1/CH2 capture PE9 and CH3/CH4 capture PE13
    //CH1/CH3 rising, CH2/CH4 falling
    TIM1->CCMR1 = TIM_CCMR1_CC1S_0 | TIM_CCMR1_CC2S_1;
    TIM1->CCMR2 = TIM_CCMR2_CC3S_0 | TIM_CCMR2_CC4S_1;
    TIM1->CCER = TIM_CCER_CC1E | TIM_CCER_CC2E |
                 TIM_CCER_CC3E | TIM_CCER_CC4E |
                 TIM_CCER_CC2P | TIM_CCER_CC4P;
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR = 0;
    TIM1->DIER = TIM_DIER_CC1IE | TIM_DIER_CC2IE |
                 TIM_DIER_CC3IE | TIM_DIER_CC4IE;
    NVIC_SetPriority(TIM1_CC_IRQn, 1);
    NVIC_EnableIRQ(TIM1_CC_IRQn);
    TIM1->CR1 |= TIM_CR1_CEN;
}

static int32_t Feedback_GetRpm(volatile FeedbackState *feedback,
                               SpeedWindow *window, uint32_t now, uint32_t elapsed_ms,
                               volatile uint8_t *valid)
{
    __disable_irq();
    uint32_t cycles = feedback->good_cycles;
    uint32_t last_good_ms = feedback->last_good_ms;
    int32_t angle = feedback->angle_x10;
    __enable_irq();

    int32_t age_ms = (int32_t)(now - last_good_ms);

    if (cycles == 0U || cycles == window->previous_cycles ||
        age_ms > (int32_t)FEEDBACK_TIMEOUT_MS) {
        window->started = 0;
        *valid = 0;
        return 0;
    }

    int32_t rpm = 0;
    *valid = window->started;
    if (window->started) {
        int32_t delta = angle - window->previous_angle_x10;
        if (delta > 1800) {
            delta -= 3600;
        } else if (delta < -1800) {
            delta += 3600;
        }
        rpm = (delta * 500) / (3 * (int32_t)elapsed_ms); //tenths of RPM
    }

    window->previous_cycles = cycles;
    window->previous_angle_x10 = angle;
    window->started = 1;
    return rpm;
}

//turn direction and correction for each side into a pulse width and send it to the servos
static void Drive_Apply(void)
{
    uint16_t left_corr = left_correction_us;
    uint16_t right_corr = right_correction_us;
    if (left_corr > CORRECTION_MAX_US) {
        left_corr = CORRECTION_MAX_US;
    }
    if (right_corr > CORRECTION_MAX_US) {
        right_corr = CORRECTION_MAX_US;
    }

    int32_t left_pulse = (int32_t)SERVO_STOP_US +
                         (int32_t)LEFT_FORWARD_SIGN * left_dir * (int32_t)left_corr;
    int32_t right_pulse = (int32_t)SERVO_STOP_US +
                          (int32_t)RIGHT_FORWARD_SIGN * right_dir * (int32_t)right_corr;

    Servo_SetLeftPulse((uint16_t)left_pulse);
    Servo_SetRightPulse((uint16_t)right_pulse);
}

//open loop estimate of the correction for a target: 140 RPM is about 220 us
static uint16_t Controller_Feedforward(int32_t target_x10)
{
    int32_t correction = (target_x10 * (int32_t)CORRECTION_MAX_US) / MAX_TARGET_RPM_X10;
    if (correction < 0) {
        correction = 0;
    }
    if (correction > (int32_t)CORRECTION_MAX_US) {
        correction = (int32_t)CORRECTION_MAX_US;
    }
    return (uint16_t)correction;
}

//open loop estimate plus the offset this servo needed last time in this direction
static uint16_t Controller_StartCorrection(const SideControl *control, int8_t dir, int32_t target_x10)
{
    int32_t correction = (int32_t)Controller_Feedforward(target_x10) +
                         (int32_t)control->trim[(dir > 0) ? 0 : 1];
    if (correction < 0) {
        correction = 0;
    }
    if (correction > (int32_t)CORRECTION_MAX_US) {
        correction = (int32_t)CORRECTION_MAX_US;
    }
    return (uint16_t)correction;
}

//remember how far the settled correction is from the open loop estimate
static void Controller_LearnTrim(SideControl *control, int8_t dir, int32_t target_x10,
                                 uint16_t correction)
{
    int32_t trim = (int32_t)correction - (int32_t)Controller_Feedforward(target_x10);
    if (trim > CONTROL_TRIM_MAX_US) {
        trim = CONTROL_TRIM_MAX_US;
    } else if (trim < -CONTROL_TRIM_MAX_US) {
        trim = -CONTROL_TRIM_MAX_US;
    }
    control->trim[(dir > 0) ? 0 : 1] = (int16_t)trim;
}

//a side got a new direction
//stopped: correction 0, started from stop or reversed while moving: open loop estimate
//plus the offset learned for that direction (the neutral error changes sign when reversing)
static void Controller_StartSide(SideControl *control, int8_t new_dir,
                                 volatile uint16_t *correction, int32_t target_x10)
{
    control->running = 0;
    control->settle = 0;
    control->loss = 0;
    if (new_dir == 0) {
        *correction = 0;
    } else {
        *correction = Controller_StartCorrection(control, new_dir, target_x10);
    }
}

//called once per 100 ms window for one servo, each side has its own correction
static void Controller_UpdateSide(SideControl *control, int8_t dir, volatile uint16_t *correction,
                                  int32_t rpm_x10, uint8_t valid, int32_t target_x10)
{
    //stopped side or zero target: no correction, stay at 1500 us
    if (dir == 0 || target_x10 == 0) {
        control->running = 0;
        control->loss = 0;
        *correction = 0;
        return;
    }

    //just started: this window mixes old and new motion, so do not adjust yet
    if (!control->running) {
        control->running = 1;
        control->settle = CONTROL_SETTLE_WINDOWS;
        control->loss = 0;
        *correction = Controller_StartCorrection(control, dir, target_x10);
        return;
    }

    //no valid feedback: never speed up on missing data
    if (!valid) {
        if (control->loss < 255U) {
            control->loss++;
        }
        if (control->loss >= CONTROL_LOSS_WINDOWS) {
            *correction = Controller_StartCorrection(control, dir, target_x10); //bounded open loop fallback
        }
        return;
    }
    control->loss = 0;

    //let servo spin up or reverse before trusting measurement
    if (control->settle > 0U) {
        control->settle--;
        return;
    }

    //compare speed magnitudes, sign of feedback depends on how servo is mounted
    int32_t measured = (rpm_x10 < 0) ? -rpm_x10 : rpm_x10;
    int32_t error = target_x10 - measured; //positive = too slow

    if (error > -CONTROL_DEADBAND_X10 && error < CONTROL_DEADBAND_X10) {
        Controller_LearnTrim(control, dir, target_x10, *correction); //on target, remember it
        return;
    }

    int32_t step = error / CONTROL_STEP_DIVISOR;
    if (step == 0) {
        step = (error > 0) ? 1 : -1;
    }
    if (step > CONTROL_MAX_STEP_US) {
        step = CONTROL_MAX_STEP_US;
    } else if (step < -CONTROL_MAX_STEP_US) {
        step = -CONTROL_MAX_STEP_US;
    }

    //too slow moves the pulse farther from 1500, too fast moves it closer
    int32_t updated = (int32_t)*correction + step;
    if (updated < 0) {
        updated = 0;
    } else if (updated > (int32_t)CORRECTION_MAX_US) {
        updated = (int32_t)CORRECTION_MAX_US;
    }
    *correction = (uint16_t)updated;
}

static void Controller_SetTarget(SideControl *control, int8_t dir, int8_t new_dir,
                                 volatile uint16_t *correction, int32_t old_target,
                                 int32_t new_target)
{
    if (dir != new_dir) {
        Controller_StartSide(control, new_dir, correction, new_target);
    }
    else if (old_target != new_target) {
        int32_t updated = (int32_t)*correction +
                          (int32_t)Controller_Feedforward(new_target) -
                          (int32_t)Controller_Feedforward(old_target);
        if (updated < 0) {
            updated = 0;
        } else if (updated > (int32_t)CORRECTION_MAX_US) {
            updated = CORRECTION_MAX_US;
        }
        *correction = (uint16_t)updated;
        control->settle = CONTROL_SETTLE_WINDOWS;
    }
}

//apply a new line following wheel command only when it changes
static void Drive_SetWheelTargets(int8_t new_left, int8_t new_right,
                                  int32_t new_left_target, int32_t new_right_target)
{
    if (new_left_target == 0) new_left = 0;
    if (new_right_target == 0) new_right = 0;
    if (new_left == 0) new_left_target = 0;
    if (new_right == 0) new_right_target = 0;

    if (new_left == left_dir && new_right == right_dir &&
        new_left_target == left_target_rpm_x10 && new_right_target == right_target_rpm_x10) {
        return;
    }

    Controller_SetTarget(&leftControl, left_dir, new_left, &left_correction_us,
                         left_target_rpm_x10, new_left_target);
    Controller_SetTarget(&rightControl, right_dir, new_right, &right_correction_us,
                         right_target_rpm_x10, new_right_target);
    left_target_rpm_x10 = new_left_target;
    right_target_rpm_x10 = new_right_target;
    left_dir = new_left;
    right_dir = new_right;
    Drive_Apply();
}

static void Drive_SetWheels(int8_t new_left, int8_t new_right)
{
    Drive_SetWheelTargets(new_left, new_right, target_rpm_x10, target_rpm_x10);
}

//distance readings in tenths of a centimeter, indexed far left, inner left, center, inner right, far right
volatile uint16_t radarDistance[5] = {0};
volatile uint8_t radarValid[5] = {0};
static const uint16_t radarPulses[5] = {RADAR_LEFT_US, RADAR_LEFT_INNER_US, RADAR_CENTER_US, RADAR_RIGHT_INNER_US, RADAR_RIGHT_US};

static uint16_t Radar_Median(uint16_t a, uint16_t b, uint16_t c)
{
    uint16_t t;
    if (a > b) { t = a; a = b; b = t; }
    if (b > c) { t = b; b = c; c = t; }
    if (a > b) { t = a; a = b; b = t; }
    return b;
}

int main(void)
{
    SystemClock_Config();
    SSD_Init();
    SSD_SetTenths(0U);
    SysTick_Config(180000U); //180 MHz system clock, 1 ms per interrupt
    ADC3_Init_Specific_Pins();
    Servo_Init();
    Servo_Stop();
    RadarServo_Init();
    HCSR04_Init();
    Feedback_Init();

    //enable GPIOD clock for the front shield LEDs
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIODEN;
    (void)RCC->AHB1ENR;

    //PD0-PD7 outputs for D1-D8
    GPIOD->MODER &= ~0xFFFFU;
    GPIOD->MODER |= 0x5555U;
    GPIOD->BSRR = (0xFFU << 16); //start with all eight LEDs off

    //PF7 UP and PF8 CENTER inputs with pull-ups
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOFEN;
    (void)RCC->AHB1ENR;
    GPIOF->MODER &= ~((3U << (7 * 2)) | (3U << (8 * 2)));
    GPIOF->PUPDR &= ~((3U << (7 * 2)) | (3U << (8 * 2)));
    GPIOF->PUPDR |= (1U << (7 * 2)) | (1U << (8 * 2));

    //PF9 LEFT and PE6 RIGHT, PE5 DOWN inputs with pull-ups
    RCC->AHB1ENR |= RCC_AHB1ENR_GPIOEEN;
    (void)RCC->AHB1ENR;
    GPIOF->MODER &= ~(3U << (9 * 2));
    GPIOF->PUPDR &= ~(3U << (9 * 2));
    GPIOF->PUPDR |= (1U << (9 * 2));
    GPIOE->MODER &= ~((3U << (5 * 2)) | (3U << (6 * 2)));
    GPIOE->PUPDR &= ~((3U << (5 * 2)) | (3U << (6 * 2)));
    GPIOE->PUPDR |= (1U << (5 * 2)) | (1U << (6 * 2));

    uint8_t onLine = 0U;
    uint32_t crossingStartMs = 0U;
    SpeedWindow leftWindow = {0};
    SpeedWindow rightWindow = {0};
    uint32_t last_window_ms = 0U;
    uint32_t stopwatchStartMs = 0U;
    uint32_t stopwatchElapsedMs = 0U;
    uint32_t displayedTenths = 0U;
    uint8_t lineLost = 0U;
    uint32_t lineLostMs = 0U;
    int8_t lastTurn = 0;
    int8_t searchTurn = 1;
    uint32_t recoveryForwardMs = 0U;
    uint8_t gapCandidate = 0U;
    uint8_t finishArmed = 0U;
    uint8_t finishMarkerPending = 0U;
    uint32_t finishMarkerStartMs = 0U;

    uint8_t radarPosition = 2U;
    uint8_t radarTesting = 0U;
    uint8_t radarAuto = 0U;
    uint8_t radarAutoStarted = 0U;
    uint8_t radarPending = 0U;
    uint8_t radarAttempts = 0U;
    uint8_t radarCount = 0U;
    uint16_t radarSamples[3] = {0};
    uint32_t radarNextMs = 0U;
    uint8_t navState = NAV_TURN;
    int8_t navDirection = 0;
    uint32_t navStartMs = 0U;
    uint8_t navSteps = 0U;
    uint8_t navSeenBarrier = 0U;
    uint16_t navNearSide = 0U;
    uint8_t navEdgeCount = 0U;
    uint8_t navClearSteps = 0U;
    uint8_t navEdgeConfirmed = 0U;
    uint8_t navDecisionDone = 0U;
    uint8_t navFailed = 0U;
    uint8_t parkState = PARK_ALIGN;
    uint32_t parkStartMs = 0U;
    int8_t parkDirection = 0;

    while (1) {
        //CENTER takes priority and permanently stops the robot state
        if ((GPIOF->IDR & (1U << 8)) == 0U) {
            if (robotState == ROBOT_RUNNING) {
                stopwatchElapsedMs = msTicks - stopwatchStartMs;
            }
            robotState = ROBOT_STOPPED;
            Drive_SetWheels(0, 0);
            HCSR04_Cancel();
            radarTesting = 0U;
            radarPending = 0U;
            if (!radarAutoStarted) {
                SSD_SetTenths((uint16_t)(stopwatchElapsedMs / 100U > 9999U ? 9999U : stopwatchElapsedMs / 100U));
            }
        }
        else if (robotState == ROBOT_WAITING && (GPIOF->IDR & (1U << 7)) == 0U) {
            HCSR04_Cancel();
            radarTesting = 0U;
            radarPending = 0U;
            SSD_SetTenths(0U);
            RadarServo_SetPulse(RADAR_CENTER_US);
            stopwatchStartMs = msTicks;
            robotState = ROBOT_RUNNING;
            Drive_SetWheels(1, 1);
        }
        else if (robotState == ROBOT_WAITING && (GPIOE->IDR & (1U << 5)) == 0U) {
            HCSR04_Cancel();
            radarTesting = 0U;
            radarPending = 0U;
            stopwatchElapsedMs = 0U;
            displayedTenths = 0U;
            SSD_SetTenths(0U);
            Drive_SetWheels(0, 0);
            if (PARK_TEST_ONLY) {
                radarAutoStarted = 1U;
                RadarServo_SetPulse(RADAR_CENTER_US);
                parkDirection = PARK_TEST_DIRECTION;
                parkState = PARK_ALIGN;
                parkStartMs = msTicks;
                robotState = ROBOT_PARKING;
            }
            else {
                robotState = ROBOT_LINE_COMPLETE;
            }
        }
        else if (robotState == ROBOT_WAITING) {
            uint8_t requested = radarPosition;
            uint8_t pressed = 1U;
            if ((GPIOF->IDR & (1U << 9)) == 0U) {
                requested = 0U;
            }
            else if ((GPIOE->IDR & (1U << 6)) == 0U) {
                requested = 4U;
            }
            else {
                pressed = 0U;
            }
            if (pressed && (!radarTesting || requested != radarPosition)) {
                HCSR04_Cancel();
                radarPosition = requested;
                RadarServo_SetPulse(radarPulses[radarPosition]);
                radarTesting = 1U;
                radarPending = 0U;
                radarCount = 0U;
                radarAttempts = 0U;
                radarValid[radarPosition] = 0U;
                radarNextMs = msTicks + RADAR_SETTLE_MS;
                SSD_ShowDashes();
            }
        }

        if (robotState == ROBOT_LINE_COMPLETE && !radarAutoStarted) {
            radarAutoStarted = 1U;
            radarAuto = 1U;
            radarTesting = 1U;
            radarPosition = 0U;
            radarPending = 0U;
            radarAttempts = 0U;
            radarCount = 0U;
            for (uint8_t i = 0U; i < 5U; i++) radarValid[i] = 0U;
            RadarServo_SetPulse(radarPulses[radarPosition]);
            radarNextMs = msTicks + RADAR_SETTLE_MS;
        }

        if (radarTesting && (robotState == ROBOT_WAITING || robotState == ROBOT_LINE_COMPLETE || robotState == ROBOT_NAVIGATING)) {
            if (!radarPending && (int32_t)(msTicks - radarNextMs) >= 0) {
                HCSR04_Start();
                radarPending = 1U;
                radarNextMs = msTicks + RADAR_SAMPLE_MS;
            }
            if (radarPending) {
                uint16_t distance = 0U;
                uint8_t status = HCSR04_Poll(&distance);
                if (status != HCSR04_BUSY) {
                    radarPending = 0U;
                    radarAttempts++;
                    if (status == HCSR04_VALID) {
                        radarSamples[radarCount++] = distance;
                    }
                    if (radarAttempts == 3U) {
                        radarValid[radarPosition] = (radarCount == 3U);
                        radarDistance[radarPosition] = radarCount == 3U ?
                            Radar_Median(radarSamples[0], radarSamples[1], radarSamples[2]) : 0U;
                        radarCount = 0U;
                        radarAttempts = 0U;
                        if (radarAuto) {
                            if (radarPosition == 4U) {
                                radarTesting = 0U;
                                RadarServo_SetPulse(RADAR_CENTER_US);
                            }
                            else {
                                radarPosition++;
                                RadarServo_SetPulse(radarPulses[radarPosition]);
                                radarNextMs = msTicks + RADAR_SETTLE_MS;
                            }
                        }
                        else if (radarValid[radarPosition]) {
                            SSD_SetTenths(radarDistance[radarPosition]);
                        }
                        else {
                            SSD_ShowDashes();
                        }
                    }
                }
            }
        }

        //choose a direction only after the complete stationary scan
        if (robotState == ROBOT_LINE_COMPLETE && radarAutoStarted && !radarTesting && !navDecisionDone) {
            navDecisionDone = 1U;
            if (radarValid[0] && radarValid[1] && radarValid[3] && radarValid[4]) {
                uint16_t left = radarDistance[0] < radarDistance[1] ? radarDistance[0] : radarDistance[1];
                uint16_t right = radarDistance[3] < radarDistance[4] ? radarDistance[3] : radarDistance[4];
                if (left >= NAV_FRONT_MIN_X10 && left >= right + NAV_CHOICE_MARGIN_X10) navDirection = -1;
                else if (right >= NAV_FRONT_MIN_X10 && right >= left + NAV_CHOICE_MARGIN_X10) navDirection = 1;
            }
            if (navDirection == 0) navFailed = 1U;
            else if (NAV_ENABLE_MOTION) {
                robotState = ROBOT_NAVIGATING;
                navState = NAV_TURN;
                navStartMs = msTicks;
                Drive_SetWheelTargets(navDirection, -navDirection, NAV_RPM_X10, NAV_RPM_X10);
            }
        }

        //stop, scan and advance in short increments; never drive on an invalid clearance reading
        if (robotState == ROBOT_NAVIGATING) {
            uint32_t now = msTicks;
            if ((navState == NAV_TURN && (uint32_t)(now - navStartMs) >= NAV_TURN_MS) ||
                (navState == NAV_STEP && (uint32_t)(now - navStartMs) >= NAV_STEP_MS)) {
                Drive_SetWheels(0, 0);
                if (navState == NAV_STEP) {
                    navSteps++;
                    if (navEdgeConfirmed) navClearSteps++;
                }
                navState = NAV_SCAN;
                radarTesting = 1U;
                radarPosition = 0U;
                radarPending = 0U;
                radarAttempts = 0U;
                radarCount = 0U;
                for (uint8_t i = 0U; i < 5U; i++) radarValid[i] = 0U;
                RadarServo_SetPulse(radarPulses[0]);
                radarNextMs = now + RADAR_SETTLE_MS;
            }
            else if (navState == NAV_SCAN && !radarTesting) {
                uint8_t side = navDirection < 0 ? 0U : 4U;
                if (!radarValid[1] || !radarValid[2] || !radarValid[3] || !radarValid[side] ||
                    radarDistance[1] < NAV_FRONT_MIN_X10 || radarDistance[2] < NAV_FRONT_MIN_X10 ||
                    radarDistance[3] < NAV_FRONT_MIN_X10 || radarDistance[side] < NAV_SIDE_MIN_X10 ||
                    navSteps >= NAV_MAX_STEPS) {
                    navFailed = 1U;
                    robotState = ROBOT_STOPPED;
                    Drive_SetWheels(0, 0);
                }
                else {
                    uint16_t distance = radarDistance[side];
                    if (!navEdgeConfirmed) {
                        if (navSeenBarrier && distance >= navNearSide + NAV_EDGE_RISE_X10) {
                            if (++navEdgeCount >= 2U) navEdgeConfirmed = 1U;
                        }
                        else {
                            navEdgeCount = 0U;
                            if (distance <= NAV_SIDE_NEAR_X10) {
                                if (!navSeenBarrier || distance < navNearSide) navNearSide = distance;
                                navSeenBarrier = 1U;
                            }
                        }
                    }
                    if (navEdgeConfirmed && navClearSteps >= NAV_REAR_CLEAR_STEPS) {
                        robotState = ROBOT_BARRIER_COMPLETE;
                        Drive_SetWheels(0, 0);
                    }
                    else {
                        navState = NAV_STEP;
                        navStartMs = now;
                        Drive_SetWheelTargets(1, 1, NAV_RPM_X10, NAV_RPM_X10);
                    }
                }
            }
        }

        if (robotState == ROBOT_BARRIER_COMPLETE && PARK_ENABLE_AUTO) {
            RadarServo_SetPulse(RADAR_CENTER_US);
            parkDirection = navDirection * PARK_ALIGN_SIGN;
            parkState = PARK_ALIGN;
            parkStartMs = msTicks;
            robotState = ROBOT_PARKING;
        }

        //calibrate alignment and reverse movement separately before a full parking attempt
        if (robotState == ROBOT_PARKING) {
            uint32_t now = msTicks;
            if (parkState == PARK_ALIGN) {
                if ((uint32_t)(now - parkStartMs) >= PARK_ALIGN_MS) {
                    Drive_SetWheels(0, 0);
                    parkState = PARK_SETTLE;
                    parkStartMs = now;
                }
                else {
                    Drive_SetWheelTargets(parkDirection, -parkDirection, PARK_RPM_X10, PARK_RPM_X10);
                }
            }
            else if (parkState == PARK_SETTLE) {
                if ((uint32_t)(now - parkStartMs) >= PARK_SETTLE_MS) {
                    parkState = PARK_REVERSE;
                    parkStartMs = now;
                    if (PARK_REVERSE_MS > 0U) {
                        Drive_SetWheelTargets(-1, -1, PARK_RPM_X10, PARK_RPM_X10);
                    }
                }
            }
            else if (parkState == PARK_REVERSE && (uint32_t)(now - parkStartMs) >= PARK_REVERSE_MS) {
                Drive_SetWheels(0, 0);
                robotState = ROBOT_PARK_TEST_DONE;
            }
        }

        if (!radarPending) {
            Read_ADC3_Channels();
        }

        uint32_t leds = 0;

        if (IRSensor1 > IR1_THRESHOLD) leds |= (1U << 0); //IR1 -> D1 (PD0)
        if (IRSensor2 > IR2_THRESHOLD) leds |= (1U << 2); //IR2 -> D3 (PD2)
        if (IRSensor3 > IR3_THRESHOLD) leds |= (1U << 3) | (1U << 4); //IR3 -> D4 and D5 (PD3, PD4)
        if (IRSensor4 > IR4_THRESHOLD) leds |= (1U << 5); //IR4 -> D6 (PD5)
        if (IRSensor5 > IR5_THRESHOLD) leds |= (1U << 7); //IR5 -> D8 (PD7)

        //set detected sensor LEDs and clear the other front shield LEDs
        if (radarAutoStarted) {
            if (robotState == ROBOT_STOPPED) leds = navFailed ? 0x81U : 0U;
            else if (robotState == ROBOT_PARK_TEST_DONE) leds = 0xFFU;
            else if (robotState == ROBOT_PARKING) leds = 0U;
            else if (navFailed) leds = 0x81U;
            else if (robotState == ROBOT_BARRIER_COMPLETE) leds = 0x18U;
            else if (navDirection < 0) leds = 0xF0U;
            else if (navDirection > 0) leds = 0x0FU;
            else leds = 0U;
        }
        GPIOD->BSRR = leds | ((0xFFU & ~leds) << 16);

        if (robotState == ROBOT_RUNNING && !finishArmed &&
            (uint32_t)(msTicks - stopwatchStartMs) >= FINISH_ENABLE_MS) {
            finishArmed = 1U;
            lineLost = 0U;
        }

        //count each perpendicular line once and continue straight through each crossing before finish is armed
        if (robotState == ROBOT_RUNNING) {
            uint8_t allBlack = (IRSensor1 > IR1_THRESHOLD &&
                                IRSensor2 > IR2_THRESHOLD &&
                                IRSensor3 > IR3_THRESHOLD &&
                                IRSensor4 > IR4_THRESHOLD &&
                                IRSensor5 > IR5_THRESHOLD);
            uint32_t now = msTicks;

            if (finishArmed && allBlack && !onLine) {
                lineLost = 0U;
                if (!finishMarkerPending) {
                    finishMarkerPending = 1U;
                    finishMarkerStartMs = now;
                }
                Drive_SetWheels(1, 1);
                if ((uint32_t)(now - finishMarkerStartMs) >= FINISH_MARKER_MS) {
                    linesCrossed++;
                    stopwatchElapsedMs = now - stopwatchStartMs;
                    robotState = ROBOT_LINE_COMPLETE;
                    Drive_SetWheels(0, 0);
                }
            }
            else {
                finishMarkerPending = 0U;
                if (allBlack && !onLine && !lineLost) {
                    onLine = 1U;
                    linesCrossed++;
                    crossingStartMs = now;
                }
            }

            if (robotState == ROBOT_RUNNING && onLine) {
                if (!allBlack && ((uint32_t)(now - crossingStartMs) >= CROSS_MS ||
                    (IRSensor1 > IR1_THRESHOLD && IRSensor5 <= IR5_THRESHOLD &&
                     IRSensor4 <= IR4_THRESHOLD) ||
                    (IRSensor5 > IR5_THRESHOLD && IRSensor1 <= IR1_THRESHOLD &&
                     IRSensor2 <= IR2_THRESHOLD))) {
                    onLine = 0U;
                }
                else {
                    lineLost = 0U;
                    Drive_SetWheels(1, 1);
                }
            }
        }

        //steer toward the black line while the robot is running
        if (robotState == ROBOT_RUNNING && !onLine && !finishMarkerPending) {
            uint8_t ir1 = IRSensor1 > IR1_THRESHOLD;
            uint8_t ir2 = IRSensor2 > IR2_THRESHOLD;
            uint8_t ir3 = IRSensor3 > IR3_THRESHOLD;
            uint8_t ir4 = IRSensor4 > IR4_THRESHOLD;
            uint8_t ir5 = IRSensor5 > IR5_THRESHOLD;
            uint32_t now = msTicks;

            if (ir1 || ir2 || ir3 || ir4 || ir5) {
                lineLost = 0U;
                gapCandidate = 0U;
                if (ir1 && !ir5 && !ir4) {
                    lastTurn = 1;
                    Drive_SetWheelTargets(1, -1, target_rpm_x10, SHARP_TURN_RPM_X10);
                }
                else if (ir5 && !ir1 && !ir2) {
                    lastTurn = -1;
                    Drive_SetWheelTargets(-1, 1, SHARP_TURN_RPM_X10, target_rpm_x10);
                }
                else if (ir2 && ir4) {
                    Drive_SetWheels(1, 1);
                }
                else if (ir2 && !ir4) {
                    lastTurn = 1;
                    Drive_SetWheelTargets(1, 1, target_rpm_x10, TURN_RPM_X10);
                }
                else if (ir4 && !ir2) {
                    lastTurn = -1;
                    Drive_SetWheelTargets(1, 1, TURN_RPM_X10, target_rpm_x10);
                }
                else if (ir3 || (ir1 && ir5)) {
                    Drive_SetWheels(1, 1);
                }
            }
            else {
                if (!lineLost) {
                    lineLost = 1U;
                    lineLostMs = now;
                    gapCandidate = finishArmed;
                    searchTurn = (lastTurn < 0) ? -1 : 1;
                    recoveryForwardMs = gapCandidate ? GAP_FORWARD_MS : RECOVERY_HOLD_MS;
                }

                if ((uint32_t)(now - lineLostMs) >= LINE_LOSS_MS) {
                    stopwatchElapsedMs = now - stopwatchStartMs;
                    robotState = ROBOT_STOPPED;
                    Drive_SetWheels(0, 0);
                }
                else if ((uint32_t)(now - lineLostMs) < recoveryForwardMs) {
                    if (gapCandidate) {
                        Drive_SetWheels(1, 1);
                    }
                }
                else if (!finishArmed && (uint32_t)(now - lineLostMs) < recoveryForwardMs + RECOVERY_REVERSE_MS) {
                    gapCandidate = 0U;
                    Drive_SetWheelTargets(-1, -1, RECOVERY_REVERSE_RPM_X10, RECOVERY_REVERSE_RPM_X10);
                }
                else {
                    //search toward the last known side, then sweep back across the line
                    gapCandidate = 0U;
                    uint32_t searchElapsed = (uint32_t)(now - lineLostMs) -
                                             recoveryForwardMs - (finishArmed ? 0U : RECOVERY_REVERSE_MS);
                    int8_t turn = searchTurn;
                    if (searchElapsed >= RECOVERY_FIRST_MS &&
                        searchElapsed < RECOVERY_FIRST_MS + RECOVERY_SECOND_MS) {
                        turn = -searchTurn;
                    }
                    Drive_SetWheelTargets(turn, -turn, RECOVERY_RPM_X10, RECOVERY_RPM_X10);
                }

            }
        }

        //measure wheel speeds and correct servo pulses every 100 ms
        uint32_t feedbackNow = msTicks;
        uint32_t elapsed_ms = (uint32_t)(feedbackNow - last_window_ms);
        if (elapsed_ms >= RPM_WINDOW_MS) {
            last_window_ms = feedbackNow;
            left_rpm_x10 = Feedback_GetRpm(&leftFeedback, &leftWindow, feedbackNow, elapsed_ms,
                                            &left_feedback_valid);
            right_rpm_x10 = Feedback_GetRpm(&rightFeedback, &rightWindow, feedbackNow, elapsed_ms,
                                             &right_feedback_valid);

            if (robotState == ROBOT_RUNNING || robotState == ROBOT_NAVIGATING || robotState == ROBOT_PARKING) {
                Controller_UpdateSide(&leftControl, left_dir, &left_correction_us,
                                      left_rpm_x10, left_feedback_valid, left_target_rpm_x10);
                Controller_UpdateSide(&rightControl, right_dir, &right_correction_us,
                                      right_rpm_x10, right_feedback_valid, right_target_rpm_x10);
                Drive_Apply();
            }
        }

        if (robotState == ROBOT_RUNNING) {
            stopwatchElapsedMs = msTicks - stopwatchStartMs;
        }

        uint32_t tenths = stopwatchElapsedMs / 100U;
        if (tenths > 9999U) {
            tenths = 9999U;
        }
        if (tenths != displayedTenths) {
            displayedTenths = tenths;
            SSD_SetTenths((uint16_t)tenths);
        }
    }
}
