/**
  * @file    lb_peripherals.h
  * @brief   Link base (LB) node application layer: defines, shared state and helpers
  *          (1 motor with an end-stop switch in each direction, 1 quadrature encoder,
  *          1 current sensor, MCP2515 CAN frames).
  */
#ifndef __LB_PERIPHERALS_H
#define __LB_PERIPHERALS_H

#include "main.h"
#include "CANSPI.h"
#include "board_config.h"
#include <stdbool.h>
#include <stdint.h>

/* CAN: node id, message types and lengths are in board_config.h ---------------*/
#define MAKE_ARBITRATION_ID(node, msg) (((node) << ID_SHIFT) | (msg))

/* Motor and limit switches --------------------------------------------------*/
// One motor: TIM5 CH3 (PA2) + DIR1 (PA4). TIM5 CH4 / DIR2 (PA5) are not used.
// The TIM2 encoder and PB1 current inputs are spare: they are only reported, in sensor frame type 13.
#define MOTOR_PWM_CH TIM_CHANNEL_3
// Both switches limit the one motor, each in one direction: PB2 blocks direction 0, PB10 blocks
// direction 1 (rising edge, pull-down, high = pressed). The other direction stays free, so the
// motor can always back off a pressed switch.
#define DEBOUNCE_TIME 20           // ms, PLACEHOLDER: set to the switch's bounce time

/* Timing --------------------------------------------------------------------*/
#define CAN_TX_PERIOD_MS BOARD_PERIOD_MS // 100 Hz sensor frames, same as the wheel nodes
#define CMD_TTL_MS COMMAND_TIMEOUT_MS    // the motor stops if no motor command arrives within this time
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

/* Shared state (defined in lb_peripherals.c) --------------------------------*/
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

// motor and limit switches
void motor_stop(void);
void motor_set(uint8_t dir, uint16_t pwm);
uint8_t dir_blocked(uint8_t dir);

// misc
void delay_us(uint16_t us);

#endif /* __LB_PERIPHERALS_H */
