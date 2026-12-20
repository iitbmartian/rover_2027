/**
  * @file    gripper_peripherals.c
  * @brief   Gripper node application layer: CAN frames (command, sensor frames, heartbeat),
  *          motor and servo control.
  */
#include "gripper_peripherals.h"

/* State ---------------------------------------------------------------------*/
volatile uint16_t adc_buf[2]; // written by ADC DMA (circular): [0] = current 1 (PB0), [1] = current 2 (PB1)

static TIM_HandleTypeDef htim9; // servo, not in the .ioc: set up in servo_init()

static uCAN_MSG tx_sensors;
static uCAN_MSG rx;

static uint32_t first_reply_tick = 0;  // time of the first heartbeat reply
static uint8_t last_seq = 0;           // sequence of the last motor command
volatile bool motors_timed_out = true; // no motor command for too long
volatile uint32_t last_cmd_tick = 0; // time of the last motor command
static volatile uint32_t tx_drop_count = 0;
volatile bool CAN_checker = false;
volatile uint32_t can_init_attempts = 0;

static const uint16_t motors_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTORS_TYPE);
static const uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_TYPE);
static const uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_REPLY_TYPE);
static const uint16_t sensor_check_msg = MAKE_ARBITRATION_ID(NODE_ID, SENSOR_CHECK_TYPE);
static const uint16_t motor1_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTOR1_SENSORS_TYPE);
static const uint16_t motor2_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTOR2_SENSORS_TYPE);

/* CAN TX --------------------------------------------------------------------*/
// One sensor frame, raw values only, same layout as the wheel nodes:
// data0 = board time (6 bits), no switches on this board, data1 = current, data2-3 = encoder count,
// data4-5 = magnet, data6-7 = rate (this board has no magnet or gyro)
static void send_sensors(uint8_t mailbox, uint16_t id, uint8_t time, uint16_t adc, uint16_t enc){
	tx_sensors.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_sensors.frame.id = id;
	tx_sensors.frame.dlc = 8;
	tx_sensors.frame.data0 = time;
	tx_sensors.frame.data1 = adc >> 4;   // raw current, top 8 of the 12 ADC bits
	tx_sensors.frame.data2 = enc & 0xFF;
	tx_sensors.frame.data3 = enc >> 8;
	tx_sensors.frame.data4 = MAGNET_INVALID & 0xFF;
	tx_sensors.frame.data5 = MAGNET_INVALID >> 8;
	tx_sensors.frame.data6 = (uint16_t)RATE_INVALID & 0xFF;
	tx_sensors.frame.data7 = (uint16_t)RATE_INVALID >> 8;
	if (!CANSPI_TransmitMailbox(mailbox, &tx_sensors)) tx_drop_count++;
}

// type 12 in TXB0, type 13 in TXB1
void CAN_Send_Msgs(void){
	uint8_t time = HAL_GetTick() & 0x3F;
	uint16_t enc_1 = (uint16_t)__HAL_TIM_GET_COUNTER(&QUAD_TIM_1);
	uint16_t enc_2 = (uint16_t)__HAL_TIM_GET_COUNTER(&QUAD_TIM_2);

	send_sensors(CANSPI_TXB0, motor1_msg, time, adc_buf[0], enc_1);
	send_sensors(CANSPI_TXB1, motor2_msg, time, adc_buf[1], enc_2);
}

// heartbeat reply, same 8 bytes as the wheel nodes: sum of the request, state bits,
// protocol version, config hash, sequence of the last motor command
void CAN_Heartbeat(uint16_t sum){
	uint32_t now = HAL_GetTick();
	if (first_reply_tick == 0) first_reply_tick = now ? now : 1;

	uint8_t state = 0;
	if (now - first_reply_tick < RESTARTED_HOLD_MS) state |= 1u << STATE_BIT_RESTARTED;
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

/* CAN RX --------------------------------------------------------------------*/
// MCP2515 hardware acceptance filters: only the frames CAN_ProcessRx() handles reach
// the RX buffers. The command first (it gets RXB0). Call before CANSPI_Initialize().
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

// run the motor (motor 1) and the servo. Sequence 0 = stop: the motor stops, the servo byte is
// ignored and the servo holds, so a stop can't drop what the gripper holds.
static void motors_apply(int16_t duty1, int16_t duty2, uint8_t seq, uint8_t servo){
	(void)duty2; // no second motor on this board
	if (seq == 0) duty1 = 0;
	else last_seq = seq;
	last_cmd_tick = HAL_GetTick();
	motors_timed_out = false;
	motor_set(duty1 > 0, duty_to_pwm(duty1));
	if (seq != 0) servo_set(servo);
}

// drain the MCP2515 (up to CAN_RX_MAX_PER_PASS frames): heartbeats are answered in arrival
// order, only the newest valid motor command is applied, once, at the end
void CAN_ProcessRx(void){
	bool have_cmd = false;
	int16_t duty1 = 0, duty2 = 0;
	uint8_t seq = 0, servo = 0;

	for (int i = 0; i < CAN_RX_MAX_PER_PASS; i++){
		if (!CANSPI_Receive(&rx)){
			if (!CANSPI_messagesInBuffer()) break; // empty (a corrupt read just moves on to the next)
			continue;
		}
		// frames with the wrong length are dropped: missing bytes would be stale
		// register contents from an earlier frame in that MCP2515 RX buffer
		// motor command: data0-1 = motor 2 duty, data2-3 = motor 1 duty (the order of the wheel nodes),
		// data4 = sequence, data5 = servo position
		if (rx.frame.id == motors_msg && rx.frame.dlc == MOTORS_LENGTH){
			int16_t d2 = (int16_t)(rx.frame.data0 | (rx.frame.data1 << 8));
			int16_t d1 = (int16_t)(rx.frame.data2 | (rx.frame.data3 << 8));
			if (!duty_ok(d1) || !duty_ok(d2)) continue; // out of range
			have_cmd = true;
			duty1 = d1;
			duty2 = d2;
			seq = rx.frame.data4;
			servo = rx.frame.data5;
		}
		else if (rx.frame.id == heartbeat_msg && rx.frame.dlc >= HEARTBEAT_LENGTH){
			CAN_Heartbeat((uint16_t)rx.frame.data0 + rx.frame.data1);
		}
		else if (rx.frame.id == sensor_check_msg){
			CAN_Send_SensorCheck();
		}
	}

	if (have_cmd) motors_apply(duty1, duty2, seq, servo);
}

/* Motor ---------------------------------------------------------------------*/
// TTL expiry: zero the PWM, leave the DIR pin as commanded
void motor_stop(void){
	__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, 0);
}

// set dir + PWM of the motor. TIM5 counts to 255, so the CAN byte is the compare value.
void motor_set(uint8_t dir, uint8_t pwm){
	HAL_GPIO_WritePin(DIR1_GPIO_Port, DIR1_Pin, dir ? GPIO_PIN_SET : GPIO_PIN_RESET);
	__HAL_TIM_SET_COMPARE(&htim5, MOTOR_PWM_CH, pwm);
}

/* Servo ---------------------------------------------------------------------*/
// TIM9 CH2 on PA3 (AF3): 72 MHz / 72 = 1 us per tick, 50 Hz. Call after MX_TIM5_Init(), so it
// takes PA3 over from TIM5 CH4. No pulse until the first command.
void servo_init(void){
	TIM_OC_InitTypeDef sConfigOC = {0};
	GPIO_InitTypeDef GPIO_InitStruct = {0};

	__HAL_RCC_TIM9_CLK_ENABLE();

	htim9.Instance = TIM9;
	htim9.Init.Prescaler = 71;
	htim9.Init.CounterMode = TIM_COUNTERMODE_UP;
	htim9.Init.Period = SERVO_PERIOD_US - 1;
	htim9.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
	htim9.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
	if (HAL_TIM_PWM_Init(&htim9) != HAL_OK) Error_Handler();

	sConfigOC.OCMode = TIM_OCMODE_PWM1;
	sConfigOC.Pulse = 0;
	sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
	sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
	if (HAL_TIM_PWM_ConfigChannel(&htim9, &sConfigOC, SERVO_PWM_CH) != HAL_OK) Error_Handler();

	GPIO_InitStruct.Pin = GPIO_PIN_3;
	GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
	GPIO_InitStruct.Pull = GPIO_NOPULL;
	GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
	GPIO_InitStruct.Alternate = GPIO_AF3_TIM9;
	HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

	if (HAL_TIM_PWM_Start(&htim9, SERVO_PWM_CH) != HAL_OK) Error_Handler();
}

// position 0-255 -> pulse SERVO_MIN_US..SERVO_MAX_US
void servo_set(uint8_t position){
	uint32_t pulse_us = SERVO_MIN_US + (uint32_t)position * (SERVO_MAX_US - SERVO_MIN_US) / 255;
	__HAL_TIM_SET_COMPARE(&htim9, SERVO_PWM_CH, pulse_us);
}

/* Misc ----------------------------------------------------------------------*/
void delay_us(uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1, 0);
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);
}
