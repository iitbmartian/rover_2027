/**
  * @file    gripper_peripherals.h
  * @brief   Gripper node application layer: defines, shared state and helpers
  *          (N20 motor, servo, 2 quadrature encoders, 2 current sensors, MCP2515 CAN frames).
  */
#ifndef __GRIPPER_PERIPHERALS_H
#define __GRIPPER_PERIPHERALS_H

#include "main.h"
#include "CANSPI.h"
#include "board_config.h"
#include <stdbool.h>
#include <stdint.h>

/* CAN: node id, message types and lengths are in board_config.h ---------------*/
#define MAKE_ARBITRATION_ID(node, msg) (((node) << ID_SHIFT) | (msg))

/* Motor and servo -----------------------------------------------------------*/
#define MOTOR_PWM_CH TIM_CHANNEL_3 // N20: TIM5 CH3 (PA2), direction DIR1 (PA4), duty 0-255 = compare value
#define SERVO_PWM_CH TIM_CHANNEL_2 // servo: TIM9 CH2 (PA3), 50 Hz, 1 us per tick
#define SERVO_PERIOD_US 20000
#define SERVO_MIN_US 1000          // pulse of servo byte 0
#define SERVO_MAX_US 2000          // pulse of servo byte 255

/* Sensors -------------------------------------------------------------------*/
#define QUAD_TIM_1 htim2
#define QUAD_TIM_2 htim3

/* Timing --------------------------------------------------------------------*/
#define CAN_TX_PERIOD_MS BOARD_PERIOD_MS // 100 Hz sensor frames, same as the wheel nodes
#define CMD_TTL_MS COMMAND_TIMEOUT_MS    // motor stops if no command arrives within this time (the servo holds)
#define CAN_RX_MAX_PER_PASS 8      // CAN_ProcessRx drains at most this many frames per main-loop pass
// MCP2515 health: one 7-register SPI read every CAN_HEALTH_PERIOD_MS (catches a chip reset, a
// wrong mode, bus-off, dead SPI or an un-ACKed TXB0 / TXB1) -> CANSPI_Recover(). Same as the wheel nodes.
// After a failed recovery (chip not answering) the next attempt waits CAN_RECOVER_RETRY_MS.
#define CAN_HEALTH_PERIOD_MS 10
#define CAN_RECOVER_RETRY_MS 100
#define CAN_LED_RECOVER_OFF_MS 200 // SPI_debug LED goes dark this long after each recovery (visible blink)

/* CubeMX handles (defined in main.c) ----------------------------------------*/
extern ADC_HandleTypeDef hadc1;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim2;
extern TIM_HandleTypeDef htim3;
extern TIM_HandleTypeDef htim5;

/* Shared state (defined in gripper_peripherals.c) ---------------------------*/
extern volatile uint16_t adc_buf[2];
extern volatile bool CAN_checker;
extern volatile uint32_t can_init_attempts;
extern volatile uint32_t last_cmd_tick;
extern volatile bool motors_timed_out;

/* Functions -----------------------------------------------------------------*/
// CAN
void CAN_Send_Msgs(void);
void CAN_Heartbeat(uint16_t sum);
void CAN_ProcessRx(void);
void CAN_FlushRx(void);
void CAN_ConfigFilters(void);

// motor and servo
void motor_stop(void);
void motor_set(uint8_t dir, uint8_t pwm);
void servo_init(void);
void servo_set(uint8_t position);

// misc
void delay_us(uint16_t us);

#endif /* __GRIPPER_PERIPHERALS_H */
