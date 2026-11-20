#include "car.h"
#include "main.h"
#include "tim.h"
#include "usart.h"
#include <stdio.h>

/* Physical order from the left wheel side: TRACE_4 through TRACE_1. */
#define BLACK_LEVEL       0U
#define LEFT_FORWARD_IN1  GPIO_PIN_SET
#define RIGHT_FORWARD_IN1 GPIO_PIN_SET
#define BASE_PERMILLE     175
#define CORRECTION_STEP   50 /* per mille */

#define TEST_PERMILLE     350 /* Fixed bench-test duty cycle. */
#define DEFAULT_GOAL       4U /* Unlimited corners. */
#define CORNER_CONFIRM_MS  5U
#define APPROACH_MS       635U
#define TURN_PERMILLE     225
#define LINE_CONFIRM_MS    6U
#define REARM_MS          30U
#define TURN_TIMEOUT_MS 1500U

typedef enum { TRACK, APPROACH, TURN, DONE, MOTOR_TEST } CarState;
static CarState state;
static const char *const state_names[] = {"TRACK","APPROACH","TURN","DONE","MOTOR_TEST"};
static unsigned goal = DEFAULT_GOAL;
static unsigned corners;
static uint8_t armed, left_old_line, confirming;
static uint32_t phase_since, confirm_since;

static uint32_t last_control_ms;
static uint32_t last_report_ms;

static uint8_t raw[4];
static int left_permille;
static int right_permille;
static char report[96]; /* HAL keeps this buffer until interrupt TX completes. */

static void drive(int left, int right)
{
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim4) + 1U;
    left_permille = left;
    right_permille = right;
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_1, period * (uint32_t)left / 1000U);
    __HAL_TIM_SET_COMPARE(&htim4, TIM_CHANNEL_2, period * (uint32_t)right / 1000U);
    HAL_GPIO_WritePin(STBY_GPIO_Port, STBY_Pin,
                      (left || right) ? GPIO_PIN_SET : GPIO_PIN_RESET);
}

static void follow_line(int left, int right)
{
    int correction = (right - left) * CORRECTION_STEP;
    drive(BASE_PERMILLE + correction, BASE_PERMILLE - correction);
}

static int running(void)
{
    return state == TRACK || state == APPROACH || state == TURN || state == MOTOR_TEST;
}

/* Require consecutive matching samples for the specified interval. */
static int stable(int match, uint32_t now, uint32_t duration)
{
    if (!match) {
        confirming = 0;
        return 0;
    }
    if (!confirming) {
        confirming = 1;
        confirm_since = now;
    }
    return now - confirm_since >= duration;
}

static void control(uint32_t now)
{
    static const uint16_t pins[] = {TRACE_4_Pin, TRACE_3_Pin, TRACE_2_Pin, TRACE_1_Pin};
    uint32_t inputs = GPIOB->IDR;
    for (unsigned i = 0; i < 4; ++i)
        raw[i] = (inputs & pins[i]) != 0U;

    int left = raw[1] == BLACK_LEVEL, right = raw[2] == BLACK_LEVEL;
    int outer_l = raw[0] == BLACK_LEVEL, outer_r = raw[3] == BLACK_LEVEL;
    int center_black = left || right;
    int outer_black = outer_l || outer_r;

    switch (state) {
    case TRACK:
        if (!armed) {
            if (stable(!outer_black && center_black, now, REARM_MS)) {
                armed = 1;
                confirming = 0;
            }
        } else if (stable(outer_black, now, CORNER_CONFIRM_MS)) {
            state = APPROACH;
            phase_since = now;
            left_old_line = !center_black;
            confirming = 0;
            drive(BASE_PERMILLE, BASE_PERMILLE);
            break;
        }
        if (center_black) {
            follow_line(left, right);
        }
        /* In the sensor gap, TIM4 keeps the last tracking duty cycles. */
        break;

    case APPROACH:
        if (!center_black) left_old_line = 1;
        if (now - phase_since >= APPROACH_MS) {
            state = TURN;
            phase_since = now;
            drive(TURN_PERMILLE, 0); /* Pivot right about the stopped wheel. */
        }
        break;

    case TURN:
        if (!center_black) left_old_line = 1;
        if (stable(left_old_line && center_black, now, LINE_CONFIRM_MS)) {
            ++corners;
            armed = confirming = 0;
            if (goal > 0U && corners >= goal) {
                state = DONE;
                drive(0, 0);
            } else {
                state = TRACK;
                follow_line(left, right);
            }
        } else if (now - phase_since >= TURN_TIMEOUT_MS) {
            /* Missed line transition: resume tracking without counting a corner. */
            state = TRACK;
            armed = confirming = 0;
            follow_line(left, right);
        }
        break;

    default: /* Keep the commanded output in manual test and stopped states. */
        break;
    }
}

static void start_run(void)
{
    corners = 0;
    armed = 1;
    confirming = 0;
    state = TRACK;
    drive(BASE_PERMILLE, BASE_PERMILLE);
}

void Car_Init(void)
{
    drive(0, 0);
    HAL_GPIO_WritePin(AIN1_GPIO_Port, AIN1_Pin, LEFT_FORWARD_IN1);
    HAL_GPIO_WritePin(AIN2_GPIO_Port, AIN2_Pin, LEFT_FORWARD_IN1 == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET);
    HAL_GPIO_WritePin(BIN1_GPIO_Port, BIN1_Pin, RIGHT_FORWARD_IN1);
    HAL_GPIO_WritePin(BIN2_GPIO_Port, BIN2_Pin, RIGHT_FORWARD_IN1 == GPIO_PIN_SET ? GPIO_PIN_RESET : GPIO_PIN_SET);
    if (HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_1) != HAL_OK ||
        HAL_TIM_PWM_Start(&htim4, TIM_CHANNEL_2) != HAL_OK) {
        Error_Handler();
    }
    last_control_ms = HAL_GetTick();
    last_report_ms = last_control_ms;
    start_run();
}

void Car_Poll(void)
{
    uint8_t command;
    uint32_t now = HAL_GetTick();
    if (HAL_UART_Receive(&huart1, &command, 1, 0) == HAL_OK) {
        if (command == 'L' || command == 'R' || command == 'B') {
            state = MOTOR_TEST;
            drive(command == 'R' ? 0 : TEST_PERMILLE,
                  command == 'L' ? 0 : TEST_PERMILLE);
        } else if (command == '1' && (state == DONE || state == MOTOR_TEST)) {
            start_run();
        } else if (command == '+' && goal < 255U) {
            ++goal;
        } else if (command == '-' && goal > 0U) {
            --goal;
        }
    }
    if (now != last_control_ms) {
        last_control_ms = now;
        control(now);
    }
    if (now - last_report_ms >= 50U && huart1.gState == HAL_UART_STATE_READY) {
        last_report_ms = now;
        int length = snprintf(report, sizeof(report), "raw=%u%u%u%u run=%u L=%d.%d R=%d.%d corners=%u goal=%u state=%s\r\n",
                              (unsigned)raw[0], (unsigned)raw[1], (unsigned)raw[2],
                              (unsigned)raw[3], (unsigned)running(), left_permille / 10, left_permille % 10, right_permille / 10, right_permille % 10, corners, goal, state_names[state]);
        if (length > 0 && (unsigned)length < sizeof(report)) {
            HAL_UART_Transmit_IT(&huart1, (uint8_t *)report, (uint16_t)length);
        }
    }
}
