/**
  * @file    lb_peripherals.c
  * @brief   Link base (LB) node application layer: CAN frames (motor sensor frame,
  *          heartbeat), PWM command handling, motor control and the
  *          limit-switch interrupt.
  */
#include "lb_peripherals.h"

/* State ---------------------------------------------------------------------*/
volatile uint16_t adc_buf[2]; // written by ADC DMA (circular): [0] = current (PB0), [1] = spare input (PB1)

static uCAN_MSG tx_sensors;
uCAN_MSG rx;

static uint32_t first_reply_tick = 0;  // time of the first heartbeat reply
static uint8_t last_seq = 0;           // sequence of the last motor command
volatile bool motors_timed_out = true; // no motor command for too long
volatile uint32_t last_cmd_tick = 0; // time of the last motor command
static volatile uint32_t tx_drop_count = 0;
volatile bool CAN_checker = false;
volatile uint32_t can_init_attempts = 0;

static volatile uint8_t dir_cmd = 0; // last commanded direction (read by the EXTI callback)

/* Limit switches: PB2 stops direction 0, PB10 stops direction 1 */
static volatile uint32_t last_edge_dir0 = 0, last_edge_dir1 = 0;
static volatile uint32_t limit_edges_dir0 = 0, limit_edges_dir1 = 0;
static volatile uint32_t limit_stops = 0;

static const uint16_t motors_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTORS_TYPE);
static const uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_TYPE);
static const uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_REPLY_TYPE);
static const uint16_t sensor_check_msg = MAKE_ARBITRATION_ID(NODE_ID, SENSOR_CHECK_TYPE);
static const uint16_t motor1_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTOR1_SENSORS_TYPE);
static const uint16_t motor2_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTOR2_SENSORS_TYPE);

/* CAN frames ----------------------------------------------------------------*/
// One sensor frame, raw values only, same layout as the wheel nodes:
// data0 = board time (6 bits) + switches (bit 6 = PB2, bit 7 = PB10), data1 = current,
// data2-3 = encoder count, data4-5 = magnet, data6-7 = rate (this board has no magnet or gyro)
static void send_sensors(uint8_t mailbox, uint16_t id, uint8_t time_limits, uint16_t adc, uint16_t enc){
	tx_sensors.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_sensors.frame.id = id;
	tx_sensors.frame.dlc = MOTOR1_SENSORS_LENGTH;
	tx_sensors.frame.data0 = time_limits;
	tx_sensors.frame.data1 = adc >> 4;   // raw current, top 8 of the 12 ADC bits
	tx_sensors.frame.data2 = enc & 0xFF;
	tx_sensors.frame.data3 = enc >> 8;
	tx_sensors.frame.data4 = MAGNET_INVALID & 0xFF;
	tx_sensors.frame.data5 = MAGNET_INVALID >> 8;
	tx_sensors.frame.data6 = (uint16_t)RATE_INVALID & 0xFF;
	tx_sensors.frame.data7 = (uint16_t)RATE_INVALID >> 8;
	if (!CANSPI_TransmitMailbox(mailbox, &tx_sensors)) tx_drop_count++;
}

// type 12 = the motor, in TXB0. Type 13 in TXB1: there is no motor 2, it carries the spare inputs
// (TIM2, PB1), because ROS expects both frames from every STM32 board.
void CAN_Send_Msgs(void){
	uint8_t time = HAL_GetTick() & 0x3F;
	uint8_t limits = (dir_blocked(0) << 6) | (dir_blocked(1) << 7);
	uint16_t enc_1 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
	uint16_t enc_2 = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);

	send_sensors(CANSPI_TXB0, motor1_msg, time | limits, adc_buf[0], enc_1);
	send_sensors(CANSPI_TXB1, motor2_msg, time, adc_buf[1], enc_2);
}

// heartbeat reply, same 8 bytes as the wheel nodes: sum of the request, state bits,
// protocol version, config hash, sequence of the last motor command
void CAN_Heartbeat(uint16_t sum){
	uint32_t now = HAL_GetTick();
	if (first_reply_tick == 0) first_reply_tick = now ? now : 1;

	uint8_t state = 0;
	if (now - first_reply_tick < RESTARTED_HOLD_MS) state |= 1u << STATE_BIT_RESTARTED;
	if (dir_blocked(0)) state |= 1u << STATE_BIT_LIMIT1;
	if (dir_blocked(1)) state |= 1u << STATE_BIT_LIMIT2;
	if (motors_timed_out) state |= 1u << STATE_BIT_MOTORS_TIMED_OUT;

	uCAN_MSG tx = {0};
	tx.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx.frame.id = heartbeated_msg;
	tx.frame.dlc = HEARTBEAT_REPLY_LENGTH;
	tx.frame.data0 = sum & 0xFF;
	tx.frame.data1 = sum >> 8;
	tx.frame.data2 = state;
	tx.frame.data3 = PROTOCOL_VERSION;
	tx.frame.data4 = CONFIG_HASH & 0xFF;
	tx.frame.data5 = CONFIG_HASH >> 8;
	tx.frame.data6 = last_seq;
	if (!CANSPI_Transmit(&tx)) tx_drop_count++;
}

// sensor check reply, same 4 bytes as the wheel nodes: this board has no magnet or IMU, so all 0
static void CAN_Send_SensorCheck(void){
	uCAN_MSG tx = {0};
	tx.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx.frame.id = sensor_check_msg;
	tx.frame.dlc = SENSOR_CHECK_LENGTH;
	if (!CANSPI_Transmit(&tx)) tx_drop_count++;
}

// MCP2515 hardware acceptance filters: only the frames CAN_ProcessRx() handles reach
// the RX buffers. Motor commands first (they get RXB0). Call before CANSPI_Initialize().
void CAN_ConfigFilters(void){
	const uint16_t ids[] = { motors_msg, heartbeat_msg, sensor_check_msg };
	CANSPI_SetRxFilters(ids, sizeof(ids) / sizeof(ids[0]));
}

// discard whatever the MCP2515 already holds (frames received during the boot delays)
void CAN_FlushRx(void){
	for (int i = 0; i < CAN_RX_MAX_PER_PASS && CANSPI_messagesInBuffer(); i++){
		(void)CANSPI_Receive(&rx);
	}
}

// duty -1000..1000 to PWM 0..255
static uint8_t duty_to_pwm(int16_t v){
	uint32_t a = (v < 0) ? -v : v;
	return (a * 255u + MOTORS_RAW_MAX / 2) / MOTORS_RAW_MAX;
}

static bool duty_ok(int16_t v){
	return v >= -MOTORS_RAW_MAX && v <= MOTORS_RAW_MAX;
}

// run the motor (motor 1), sequence 0 = stop. motor_set() keeps it out of a pressed switch.
static void motors_apply(int16_t duty1, int16_t duty2, uint8_t seq){
	(void)duty2; // no second motor on this board
	if (seq == 0) duty1 = 0;
	else last_seq = seq;
	last_cmd_tick = HAL_GetTick();
	motors_timed_out = false;
	motor_set(duty1 > 0, duty_to_pwm(duty1));
}

// drain the MCP2515 (up to CAN_RX_MAX_PER_PASS frames): heartbeats are answered in arrival
// order, only the newest valid motor command is applied, once, at the end
void CAN_ProcessRx(void){
	bool have_cmd = false;
	int16_t duty1 = 0, duty2 = 0;
	uint8_t seq = 0;

	for (int i = 0; i < CAN_RX_MAX_PER_PASS; i++){
		if (!CANSPI_Receive(&rx)){
			if (!CANSPI_messagesInBuffer()) break; // empty (a corrupt read just moves on to the next)
			continue;
		}
		// frames with the wrong length are dropped: missing bytes would be stale
		// register contents from an earlier frame in that MCP2515 RX buffer
		// motor command: data0-1 = motor 2 duty, data2-3 = motor 1 duty (the order of the wheel nodes),
		// data4 = sequence
		if (rx.frame.id == motors_msg && rx.frame.dlc == MOTORS_LENGTH){
			int16_t d2 = (int16_t)(rx.frame.data0 | (rx.frame.data1 << 8));
			int16_t d1 = (int16_t)(rx.frame.data2 | (rx.frame.data3 << 8));
			if (!duty_ok(d1) || !duty_ok(d2)) continue; // out of range
			have_cmd = true;
			duty1 = d1;
			duty2 = d2;
			seq = rx.frame.data4;
		}
		else if (rx.frame.id == heartbeat_msg && rx.frame.dlc >= HEARTBEAT_LENGTH){
			CAN_Heartbeat((uint16_t)rx.frame.data0 + rx.frame.data1);
		}
		else if (rx.frame.id == sensor_check_msg){
			CAN_Send_SensorCheck();
		}
	}

	if (have_cmd) motors_apply(duty1, duty2, seq);
}

/* Motor and limit switches --------------------------------------------------*/
void delay_us (uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1,0);  // set the counter value a 0
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);  // wait for the counter to reach the us input in the parameter
}

// Both switches limit the one motor, each in one direction:
// PB2 blocks direction 0, PB10 blocks direction 1. The other direction stays free,
// so the motor can always back off a pressed switch.
uint8_t dir_blocked(uint8_t dir){
	if (dir == 0)
		return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_2) == GPIO_PIN_SET;
	else
		return HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_10) == GPIO_PIN_SET;
}

// TTL expiry: zero the PWM, leave the DIR pin as commanded
void motor_stop(void){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, 0);
	__set_PRIMASK(primask);
}

// set dir + PWM of the motor (TIM5 CH3 / DIR1 PA4); PWM forced to 0 while driving into a pressed switch
void motor_set(uint8_t dir, uint16_t pwm){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	dir_cmd = dir;
	HAL_GPIO_WritePin(DIR1_GPIO_Port, DIR1_Pin, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, dir_blocked(dir) ? 0 : pwm);
	__set_PRIMASK(primask);
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	// Both switches limit the one motor: PB2 the end of direction 0, PB10 the end of direction 1.
	// On a pressed edge, zero the PWM when the motor is driving into that switch.
	// Debounce: act on the first edge that reads pressed, ignore that switch's further edges for
	// DEBOUNCE_TIME ms. An edge that reads low (contact bounce) must not start the window.
	uint32_t now = HAL_GetTick();
	uint8_t dir;
	if (GPIO_Pin == GPIO_PIN_2) dir = 0;
	else if (GPIO_Pin == GPIO_PIN_10) dir = 1;
	else return;
	if (htim5.Instance == NULL || !dir_blocked(dir)) return; // TIM5 not set up yet / bounce, not pressed
	volatile uint32_t *last_edge = (dir == 0) ? &last_edge_dir0 : &last_edge_dir1;
	if (now - *last_edge < DEBOUNCE_TIME) return;
	*last_edge = now;
	if (dir == 0) limit_edges_dir0++; else limit_edges_dir1++;
	if (dir_cmd == dir && __HAL_TIM_GET_COMPARE(&htim5, MOTOR_PWM_CH)){
		__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, 0);
		limit_stops++;
	}
}
