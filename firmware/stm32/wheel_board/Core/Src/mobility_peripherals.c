/**
  * @file    mobility_peripherals.c
  * @brief   Wheel node application layer: I2C sensor sequencer (AS5600 + BNO055), CAN frames,
  *          motor control with limit switches, UART debug output.
  */
#include "mobility_peripherals.h"
#include <stdio.h>
#include "MCP2515.h" // CAN_FaultInjectPoll (test option)

/* State ---------------------------------------------------------------------*/
// the sequence is stepped from the main loop (i2c_poll); the DMA callbacks only raise these flags
static I2C_SeqState i2c_state = I2C_IDLE;
static bool i2c_in_flight = false; // a DMA read for i2c_state has been started and not yet finished
static volatile bool i2c_step_done = false, i2c_step_err = false;
static uint32_t i2c_step_tick = 0, i2c_seq_tick = 0, bno_retry_tick = 0;
uint8_t status_as, status_bn;
uint8_t angle[2], angvel[2];

uint8_t status_as_buf, status_bn_buf;
uint8_t angle_buf[2], angvel_buf[2];
// I2C diagnostics (Live Expressions; bno_ok and the error count also go out in the SENSORS_CHECK reply)
volatile bool bno_ok = false;  // BNO055 answered with CHIP_ID 0xA0 and is in NDOF, drives PC15
volatile bool as_ok = false;   // AS5600 answered in the last round (a missing one is skipped)
volatile uint32_t i2c_err_count = 0; // bus faults that needed a recovery (not plain NACKs)
// Per-sensor / per-cause I2C failure diagnostics (Live Expressions). Captured in i2c_step_failed()
// BEFORE i2c_bus_recover(), whose HAL_I2C_Init() clears hi2c1.ErrorCode.
volatile uint32_t i2c_fail_as = 0, i2c_fail_bno = 0;   // failed read steps per device
volatile uint32_t i2c_nack_as = 0, i2c_nack_bno = 0;   // of those: plain NACK only (HAL_I2C_ERROR_AF)
volatile uint32_t i2c_timeout_count = 0; // step not finished after I2C_STEP_TIMEOUT_MS (data phase hung;
                                         // also how BERR/ARLO in the DMA phase show up: the I2C1 ER IRQ is off)
volatile uint32_t i2c_start_fail = 0;    // HAL_I2C_Mem_Read_DMA returned HAL_ERROR (address/register phase)
volatile uint32_t i2c_start_busy = 0;    // HAL_I2C_Mem_Read_DMA returned HAL_BUSY (bus BUSY flag stuck)
volatile uint32_t i2c_last_err_code = 0; // hi2c1.ErrorCode of the latest failure (bits: 1 BERR, 2 ARLO, 4 AF, 8 OVR, 0x10 DMA, 0x20 TIMEOUT)
volatile uint8_t  i2c_last_fail_state = 0; // i2c_state of the latest failure (1 AS_STATUS, 2 AS_ANGLE, 3 BNO_STATUS, 4 BNO_ANGVEL)
volatile uint8_t  i2c_last_fail_dev = 0;   // 7-bit address of the latest failure: 0x36 AS5600, 0x28 BNO055
volatile uint32_t i2c_recover_count = 0; // i2c_bus_recover() calls (9 clocks + STOP + re-init)
volatile uint32_t bno_reinit_tries = 0, bno_reinit_ok = 0; // background BNO055 re-inits while it is down

// UART debug: one text line is formatted every UART_DBG_PERIOD_MS and pushed out a byte at a time
// from the main loop (no USART1 IRQ/DMA configured), so it never blocks motor/CAN handling
static char uart_dbg_buf[192]; // longest line ~150 characters
static uint16_t uart_dbg_len = 0, uart_dbg_pos = 0;
static uint32_t last_uart_dbg_tick = 0;

volatile uint16_t adc_buf[2]; // written by ADC DMA (circular)

// the sampled sensors of the I2C sequence that has just ended, sent as two frames (motor1_sensors in
// TXB0, motor2_sensors in TXB1, each replacing its own frame that was never sent)
static bool seq_open = false;       // a sequence has started and its frames are not sent yet
static bool seq_magnet_ok = false;  // this sequence read the AS5600
static bool seq_rate_ok = false;    // this sequence read the BNO055 gyro with its fusion running
static uint16_t magnet_raw = 0;     // AS5600 angle, 0..4095
static int16_t gyro_raw = 0;        // BNO055 gyro X, 1/16 deg/s
static uint32_t magnet_tick = 0;    // when the AS5600 was last read, 0: never
uCAN_MSG tx_motor1, tx_motor2;
uCAN_MSG tx_sensor_check;

static void sensors_send(uint32_t now);
static bool magnet_fresh(uint32_t now);
static uint8_t limit_left(void);
static uint8_t limit_right(void);

uCAN_MSG tx_heartbeat;
uCAN_MSG rx;

static volatile uint16_t heartbeater = 0;
CommandRules command_rules;               // F2 to F4: last applied MOTORS sequence, timeout, none yet after boot
static uint32_t first_reply_tick = 0;     // first heartbeat reply after boot (0 = none yet)
static volatile uint32_t tx_drop_count = 0;
volatile bool CAN_checker = false;
volatile uint32_t can_init_attempts = 0;

uint16_t motors_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTORS_TYPE);
uint16_t motor1_sensors_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTOR1_SENSORS_TYPE);
uint16_t motor2_sensors_msg = MAKE_ARBITRATION_ID(NODE_ID, MOTOR2_SENSORS_TYPE);
uint16_t sensor_check_msg = MAKE_ARBITRATION_ID(NODE_ID, SENSORS_CHECK);
uint16_t heartbeat_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_TYPE);
uint16_t heartbeated_msg = MAKE_ARBITRATION_ID(NODE_ID, HEARTBEAT_REPLY_TYPE);

// per-switch tick of the last accepted EXTI edge (uint32_t to match HAL_GetTick)
static volatile uint32_t last_edge_left = 0, last_edge_right = 0;

// Limit switches: PB2 = left (blocks dir 0), PB10 = right (blocks dir 1), HIGH = pressed (switch to 3V3, pull-down).
// They are the steering end stops: they block the steering motor (TIM5 CH3) only, never the drive.
// Press: the EXTI callback zeroes the steering PWM if it is moving into the switch, immediately.
// A steering command toward a pressed switch is read but applied as 0; away from it runs normally.
// Release is not tracked: the pin is read at each command, so a released switch unblocks itself.
// commanded steering direction (TIM5 CH3 / PA5)
static volatile uint8_t cmd_dir_exp = 0;
// diagnostics for the debugger's Live Expressions: confirmed presses (debounced) and actual blocks applied
volatile uint32_t limit_edges_left = 0, limit_edges_right = 0;
volatile uint32_t limit_stops = 0;

/* Functions -----------------------------------------------------------------*/
// The address phase of HAL_I2C_Mem_Read_DMA is blocking with HAL_GetTick() timeouts, so it must not
// be started from the DMA ISR (prio 0, SysTick can't advance there). Callbacks only set flags.
void HAL_I2C_MemRxCpltCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance != I2C1) return;
    i2c_step_done = true;
}

void HAL_I2C_ErrorCallback(I2C_HandleTypeDef *hi2c) {
    if (hi2c->Instance != I2C1) return;
    i2c_step_err = true;
}

static void i2c_gpio_delay(void){
	for (volatile uint32_t d = 0; d < 200; d++); // ~5 us at 72 MHz, no timer needed (TIM1 may not be running yet)
}

// Free a slave that holds SDA low (e.g. reset mid-transfer): clock SCL up to 9 times, send a STOP,
// then re-init I2C1 (its MspInit puts PB6/PB7 back to AF and re-links the DMA streams).
void i2c_bus_recover(void){
	GPIO_InitTypeDef g = {0};
	HAL_I2C_DeInit(&hi2c1);
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6 | GPIO_PIN_7, GPIO_PIN_SET);
	g.Pin = GPIO_PIN_6 | GPIO_PIN_7;
	g.Mode = GPIO_MODE_OUTPUT_OD;
	g.Pull = GPIO_NOPULL;
	g.Speed = GPIO_SPEED_FREQ_HIGH;
	HAL_GPIO_Init(GPIOB, &g);
	for (int i = 0; i < 9 && HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_7) == GPIO_PIN_RESET; i++){
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); i2c_gpio_delay();
		HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); i2c_gpio_delay();
	}
	// STOP: SDA low -> high while SCL is high
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_RESET); i2c_gpio_delay();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET); i2c_gpio_delay();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_6, GPIO_PIN_SET); i2c_gpio_delay();
	HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_SET); i2c_gpio_delay();
	i2c_recover_count++;
	if (HAL_I2C_Init(&hi2c1) != HAL_OK) i2c_err_count++; // no Error_Handler at run time; retried on the next fault
	else i2c_apply_filters(); // HAL_I2C_Init's software reset clears the filter register too
}

// I2C1 noise filters: analog filter on (default, made explicit) + digital filter of
// I2C_DIGITAL_FILTER x tPCLK1 (8 x 27.8 ns = ~220 ns at 36 MHz): spikes shorter than that on
// SCL/SDA are ignored instead of being taken as clock edges or START/STOP (BERR / ARLO).
// Every edge is seen ~220 ns later, negligible against the 10 us half-period at 50 kHz.
void i2c_apply_filters(void){
	if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK) i2c_err_count++;
	if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, I2C_DIGITAL_FILTER) != HAL_OK) i2c_err_count++;
}

// Blocking BNO055 bring-up: wait for CHIP_ID (the chip needs ~650 ms after power-up), then NDOF.
// Only call while no DMA read is in flight (i2c_state == I2C_IDLE).
static bool bno_init(uint32_t timeout_ms){
	uint8_t v;
	uint32_t start = HAL_GetTick();
	while (HAL_I2C_Mem_Read(&hi2c1, BNO_AD, BNO_CHIP_ID_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK
			|| v != BNO_CHIP_ID){
		if (HAL_GetTick() - start >= timeout_ms) return false;
		HAL_Delay(10);
	}
	v = 0;
	if (HAL_I2C_Mem_Write(&hi2c1, BNO_AD, BNO_PAGE_ID_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
	if (HAL_I2C_Mem_Read(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
	if ((v & 0x0F) == BNO_MODE_NDOF) return true; // already running (e.g. after a bus glitch)
	if (v & 0x0F){ // another fusion mode: go through CONFIG first (19 ms switch time)
		v = BNO_MODE_CONFIG;
		if (HAL_I2C_Mem_Write(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
		HAL_Delay(25);
	}
	v = BNO_MODE_NDOF;
	if (HAL_I2C_Mem_Write(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
	HAL_Delay(20); // CONFIG -> NDOF takes 7 ms
	if (HAL_I2C_Mem_Read(&hi2c1, BNO_AD, BNO_OPR_MODE_REG, I2C_MEMADD_SIZE_8BIT, &v, 1, 10) != HAL_OK) return false;
	return (v & 0x0F) == BNO_MODE_NDOF;
}

static HAL_StatusTypeDef i2c_start_step(I2C_SeqState st){
	i2c_step_done = false;
	i2c_step_err = false;
	i2c_step_tick = HAL_GetTick();
	switch (st){
		case I2C_AS_STATUS:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, AS5600_AD, AS_STATUS_REG, I2C_MEMADD_SIZE_8BIT, &status_as_buf, 1);
		case I2C_AS_ANGLE:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, AS5600_AD, ANGLE_REG, I2C_MEMADD_SIZE_8BIT, angle_buf, 2);
		case I2C_BNO_STATUS:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, BNO_AD, BN_STATUS_REG, I2C_MEMADD_SIZE_8BIT, &status_bn_buf, 1);
		case I2C_BNO_ANGVEL:
			return HAL_I2C_Mem_Read_DMA(&hi2c1, BNO_AD, ANG_VEL, I2C_MEMADD_SIZE_8BIT, angvel_buf, 2);
		default:
			return HAL_ERROR;
	}
}

// The step in i2c_state failed; returns the step to run next. A plain NACK (device absent) leaves
// the bus idle, so only a stuck bus (BUSY / timeout) or a real bus error gets a recovery.
// A missing AS5600 just skips to the BNO055; a failing BNO055 ends the round and is re-inited later.
static I2C_SeqState i2c_step_failed(bool stuck){
	// diagnostics first: i2c_bus_recover() below wipes hi2c1.ErrorCode
	bool is_as = (i2c_state == I2C_AS_STATUS || i2c_state == I2C_AS_ANGLE);
	bool nack_only = !stuck && hi2c1.ErrorCode == HAL_I2C_ERROR_AF;
	i2c_last_err_code = hi2c1.ErrorCode;
	i2c_last_fail_state = (uint8_t)i2c_state;
	i2c_last_fail_dev = is_as ? 0x36 : 0x28;
	if (is_as){ i2c_fail_as++; if (nack_only) i2c_nack_as++; }
	else { i2c_fail_bno++; if (nack_only) i2c_nack_bno++; }

	if (stuck || (hi2c1.ErrorCode & ~HAL_I2C_ERROR_AF)){
		i2c_err_count++;
		i2c_bus_recover();
	}
	if (i2c_state == I2C_AS_STATUS || i2c_state == I2C_AS_ANGLE){
		as_ok = false;
		status_as = 0;
		angle[0] = angle[1] = 0;
		return bno_ok ? I2C_BNO_STATUS : I2C_IDLE;
	}
	bno_ok = false;
	bno_retry_tick = HAL_GetTick();
	return I2C_IDLE;
}

// main-loop I2C sequencer, one step per call: AS5600 status + angle, then (if bno_ok) BNO055
// status + gyro. Each device's values are published as soon as its own reads succeed.
void i2c_poll(void){
	uint32_t now = HAL_GetTick();

	if (i2c_state == I2C_IDLE){
		if (seq_open){ // the sequence has ended: one sample of every sensor goes out as two frames
			seq_open = false;
			sensors_send(now);
		}
		if (!bno_ok && now - bno_retry_tick >= BNO_RETRY_MS){
			bno_retry_tick = now;
			bno_reinit_tries++;
			bno_ok = bno_init(0); // single attempt, ~50 ms worst case
			if (bno_ok) bno_reinit_ok++;
		}
		if (now - i2c_seq_tick < I2C_SEQ_PERIOD_MS) return;
		i2c_seq_tick = now;
			i2c_state = I2C_AS_STATUS;
			seq_open = true;
			seq_magnet_ok = false;
			seq_rate_ok = false;
	}

	if (!i2c_in_flight){
		// after a NACK the HAL aborts the RX DMA; wait for that abort to finish before the next start
		if (hi2c1.hdmarx->State != HAL_DMA_STATE_READY){
			if (now - i2c_step_tick >= I2C_STEP_TIMEOUT_MS){
				i2c_timeout_count++; // the RX DMA abort after a NACK never finished
				i2c_state = i2c_step_failed(true);
			}
			return;
		}
		HAL_StatusTypeDef st = i2c_start_step(i2c_state);
		if (st == HAL_OK) i2c_in_flight = true;
		else {
			if (st == HAL_BUSY) i2c_start_busy++;
			else i2c_start_fail++;
			i2c_state = i2c_step_failed(st == HAL_BUSY);
		}
		return;
	}

	if (i2c_step_err || (!i2c_step_done && now - i2c_step_tick >= I2C_STEP_TIMEOUT_MS)){
		if (!i2c_step_err) i2c_timeout_count++;
		i2c_in_flight = false;
		i2c_state = i2c_step_failed(!i2c_step_err);
		return;
	}
	if (!i2c_step_done) return;
	i2c_in_flight = false;

	switch (i2c_state){
		case I2C_AS_STATUS:
			i2c_state = I2C_AS_ANGLE;
			break;
		case I2C_AS_ANGLE:
			as_ok = true;
			status_as = status_as_buf;
			angle[0] = angle_buf[0]; // 0x0E: ANGLE bits 11:8
			angle[1] = angle_buf[1]; // 0x0F: ANGLE bits 7:0
			// every successful read is used, whatever STATUS bit5 (MD, magnet detected) says: the MD
			// check is off for now (to be improved later)
			magnet_raw = ((uint16_t)(angle[0] & 0x0F) << 8) | angle[1];
				magnet_tick = now ? now : 1u;
				seq_magnet_ok = true;
			i2c_state = bno_ok ? I2C_BNO_STATUS : I2C_IDLE;
			break;
		case I2C_BNO_STATUS:
			i2c_state = I2C_BNO_ANGVEL;
			break;
		case I2C_BNO_ANGVEL:
			status_bn = status_bn_buf;
			angvel[0] = angvel_buf[0];
			angvel[1] = angvel_buf[1];
			// gyro X (the axis the KF test rig used) in 1/16 deg/s, as the sensor gives it; only while
				// the BNO055 runs its fusion (SYS_STATUS 5)
				if (status_bn == 5){
					gyro_raw = (int16_t)(angvel[0] | (angvel[1] << 8));
					seq_rate_ok = true;
				}
			i2c_state = I2C_IDLE;
			break;
		default:
			i2c_state = I2C_IDLE;
			break;
	}
}

// IMU and AS5600 values as text on USART1. Example:
// IMU ok=1 sys=5 gx_raw=-12 gx_mdps=-750 | AS ok=1 st=0x20 ang=1234 | MAG ok=1 cnt=1234 | i2c_err=0
// (cnt: the raw AS5600 angle before STEER_ZERO_COUNTS; ok=0 after MAGNET_LOST_MS without a reading)
void uart_dbg_poll(void){
	if (uart_dbg_pos < uart_dbg_len){
		if (__HAL_UART_GET_FLAG(&huart1, UART_FLAG_TXE)) huart1.Instance->DR = uart_dbg_buf[uart_dbg_pos++];
		return;
	}
	if (HAL_GetTick() - last_uart_dbg_tick < UART_DBG_PERIOD_MS) return;
	last_uart_dbg_tick = HAL_GetTick();

	int16_t gx = (int16_t)(angvel[0] | (angvel[1] << 8)); // GYR_DATA_X, 16 LSB = 1 dps
	uint16_t ang = ((angle[0] & 0x0F) << 8) | angle[1];   // AS5600 ANGLE, 12 bit
	bool mag_ok = magnet_fresh(last_uart_dbg_tick);
	int n = snprintf(uart_dbg_buf, sizeof(uart_dbg_buf),
			"IMU ok=%u sys=%u gx_raw=%d gx_mdps=%ld | AS ok=%u st=0x%02X ang=%u"
			" | MAG ok=%u cnt=%u | i2c_err=%lu nack=%lu to=%lu | canrec=%lu why=%u\r\n",
			bno_ok ? 1u : 0u, (unsigned)status_bn, gx, (long)gx * 125 / 2,
			as_ok ? 1u : 0u, (unsigned)status_as, (unsigned)ang,
			mag_ok ? 1u : 0u, (unsigned)magnet_raw,
			(unsigned long)i2c_err_count, (unsigned long)(i2c_nack_as + i2c_nack_bno),
			(unsigned long)i2c_timeout_count,
			(unsigned long)canspi_recover_count, (unsigned)canspi_health_last_reason);
	if (n < 0) return;
	uart_dbg_len = (n < (int)sizeof(uart_dbg_buf)) ? n : sizeof(uart_dbg_buf) - 1;
	uart_dbg_pos = 0;
}

// True while the AS5600 was read within MAGNET_LOST_MS
static bool magnet_fresh(uint32_t now){
	return magnet_tick != 0 && now - magnet_tick <= MAGNET_LOST_MS;
}

// the steering angle in AS5600 counts from the calibrated front, -2048..2047, + = left
static bool steer_angle_counts(int16_t *out){
	if (!magnet_fresh(HAL_GetTick())) return false;
	uint16_t counts = magnet_counts(magnet_raw, STEER_ZERO_COUNTS, INVERT_STEER_SENSOR);
	*out = (int16_t)(counts >= MAGNET_COUNTS_PER_REV / 2u ? (int32_t)counts - (int32_t)MAGNET_COUNTS_PER_REV
	                                                       : (int32_t)counts);
	return true;
}

// Software steering limit: +-STEER_SOFT_LIMIT_DEG from the calibrated front (STEER_ZERO_COUNTS), on
// the magnet angle. A steering command (contract sign, + = left) that would take the wheel further
// past the limit is applied as 0; turning back toward the front is always allowed. While the angle
// is unknown (no recent AS5600 reading) the soft limit can't act; the limit switches still do.
static int8_t steer_cmd_sign = 0;          // sign of the last applied steering command (0 = stopped)
volatile bool steer_soft_cut = false;      // the soft limit is holding the steering at 0
volatile uint32_t steer_soft_stops = 0;    // times the soft limit cut the steering (Live Expressions)

static bool steer_soft_limit_hit(int16_t steer){
	int16_t a;
	if (steer == 0 || !steer_angle_counts(&a)) return false;
	const int16_t lim = (int16_t)(STEER_SOFT_LIMIT_DEG * ((float)MAGNET_COUNTS_PER_REV / 360.0f));
	return (steer > 0 && a >= lim) || (steer < 0 && a <= -lim);
}

// every main-loop pass: stop the steering the moment it reaches the limit while still driving into it
void steer_soft_limit_poll(void){
	if (steer_cmd_sign == 0 || !steer_soft_limit_hit(steer_cmd_sign)) return;
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__set_PRIMASK(primask);
	steer_cmd_sign = 0;
	steer_soft_cut = true;
	steer_soft_stops++;
}

// copy 8 packed bytes into the data of a CAN frame
static void frame_set_data(uCAN_MSG *msg, const uint8_t bytes[MOTOR_FRAME_LENGTH]){
	msg->frame.data0 = bytes[0]; msg->frame.data1 = bytes[1];
	msg->frame.data2 = bytes[2]; msg->frame.data3 = bytes[3];
	msg->frame.data4 = bytes[4]; msg->frame.data5 = bytes[5];
	msg->frame.data6 = bytes[6]; msg->frame.data7 = bytes[7];
}

// The sample of one I2C sequence as two frames, 10 ms apart: counts as the sensors give them, the
// calibration (zero, inverts, current scale) applied in integer counts. TXB0 and TXB1 each hold the
// newest frame of their motor: one that was never sent is replaced.
static void sensors_send(uint32_t now){
	uint16_t enc_steer = (uint16_t)__HAL_TIM_GET_COUNTER(&htim3);
	uint16_t enc_drive = (uint16_t)__HAL_TIM_GET_COUNTER(&htim2);
	// raw ADC: adc_buf[0] = steering, adc_buf[1] = drive motor current
	MotorSample steer = {
		.board_time = (uint8_t)now, .limit1 = limit_left(), .limit2 = limit_right(),
		.current = current_counts(adc_buf[0], (float)STEER_CURRENT_OFFSET, (float)STEER_CURRENT_SCALE,
		                          (float)MOTOR1_SENSORS_CURRENT_SCALE),
		.encoder = encoder_counts(enc_steer, INVERT_STEER_SENSOR),
		.magnet = seq_magnet_ok ? magnet_counts(magnet_raw, STEER_ZERO_COUNTS, INVERT_STEER_SENSOR)
		                        : MOTOR_MAGNET_UNKNOWN,
		.rate = seq_rate_ok ? rate_counts(gyro_raw, INVERT_STEER_SENSOR) : MOTOR_RATE_UNKNOWN,
	};
	MotorSample drive = {
		.board_time = (uint8_t)now, .limit1 = false, .limit2 = false,
		.current = current_counts(adc_buf[1], (float)DRIVE_CURRENT_OFFSET, (float)DRIVE_CURRENT_SCALE,
		                          (float)MOTOR2_SENSORS_CURRENT_SCALE),
		.encoder = encoder_counts(enc_drive, INVERT_DRIVE_ENCODER),
		.magnet = MOTOR_MAGNET_UNKNOWN, .rate = MOTOR_RATE_UNKNOWN,
	};
	uint8_t bytes[MOTOR_FRAME_LENGTH];
	tx_motor1.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_motor1.frame.id = motor1_sensors_msg;
	tx_motor1.frame.dlc = MOTOR1_SENSORS_LENGTH;
	motor_frame_pack(&steer, bytes);
	frame_set_data(&tx_motor1, bytes);
	tx_motor2.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_motor2.frame.id = motor2_sensors_msg;
	tx_motor2.frame.dlc = MOTOR2_SENSORS_LENGTH;
	motor_frame_pack(&drive, bytes);
	frame_set_data(&tx_motor2, bytes);
	if (!CANSPI_TransmitMailbox(CANSPI_TXB0, &tx_motor1)) tx_drop_count++;
	if (!CANSPI_TransmitMailbox(CANSPI_TXB1, &tx_motor2)) tx_drop_count++;
}

// I2C_debug LED condition: IMU running and AS5600 answering (as_ok is cleared on a failed read).
// The AS5600 magnet-detected bit (STATUS bit5 MD) is not checked for now (to be improved later).
bool i2c_sensors_ok(void){
	return bno_ok && as_ok;
}

void CAN_Send_SensorCheck(void){
	tx_sensor_check.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_sensor_check.frame.id = sensor_check_msg;
	tx_sensor_check.frame.dlc = 4;
	tx_sensor_check.frame.data0 = status_as; // AS5600 STATUS: bit5 MD = magnet detected
	tx_sensor_check.frame.data1 = status_bn; // BNO055 SYS_STATUS: 5 = fusion running
	tx_sensor_check.frame.data2 = bno_ok ? 1 : 0;
	tx_sensor_check.frame.data3 = i2c_err_count & 0xFF;
	if (!CANSPI_Transmit(&tx_sensor_check)) tx_drop_count++;
}

void delay_us (uint16_t us){
	__HAL_TIM_SET_COUNTER(&htim1,0);  // set the counter value a 0
	while (__HAL_TIM_GET_COUNTER(&htim1) < us);  // wait for the counter to reach the us input in the parameter
}

// 1 if the switch on that side is pressed (pulled high): dir 0 -> left (PB2), dir 1 -> right (PB10)
static uint8_t dir_blocked(uint8_t dir){
	return HAL_GPIO_ReadPin(GPIOB, (dir == 0) ? GPIO_PIN_2 : GPIO_PIN_10) == GPIO_PIN_SET;
}

// reported (ROS) left / right switch: LIMIT_SWAP exchanges the two inputs. Reporting only; the
// blocking in motor_set / EXTI still uses the pins directly.
static uint8_t limit_left(void){ return dir_blocked(LIMIT_SWAP ? 1 : 0); }
static uint8_t limit_right(void){ return dir_blocked(LIMIT_SWAP ? 0 : 1); }

static void heartbeat_led_pulse(uint32_t now); // heartbeat LED, below CAN_Heartbeat

// heartbeat_reply, DLC 8 (heartbeat_reply.h): sum of the request, state bits (restarted, limit_left,
// limit_right, steer_cut, magnet_lost, motors_timed_out), PROTOCOL_VERSION, CONFIG_HASH, the last
// applied MOTORS sequence (0 = none since boot), overflows (not counted, 0)
void CAN_Heartbeat(void){
	uint32_t now = HAL_GetTick();
	if (first_reply_tick == 0) first_reply_tick = now ? now : 1;
	uint8_t state = 0;
	if (now - first_reply_tick < RESTARTED_HOLD_MS) state |= 1u << STATE_BIT_RESTARTED;
	if (limit_left()) state |= 1u << STATE_BIT_LIMIT_LEFT;
	if (limit_right()) state |= 1u << STATE_BIT_LIMIT_RIGHT;
	if (!magnet_fresh(now)) state |= 1u << STATE_BIT_MAGNET_LOST;
	if (steer_soft_cut) state |= 1u << STATE_BIT_STEER_CUT;
	if (command_rules.timed_out) state |= 1u << STATE_BIT_MOTORS_TIMED_OUT;

	uint8_t bytes[HEARTBEAT_REPLY_LENGTH_BYTES];
	heartbeat_reply_pack(bytes, heartbeater, state, PROTOCOL_VERSION, (uint16_t)CONFIG_HASH,
	                     command_rules.last_sequence);
	tx_heartbeat.frame.idType = dSTANDARD_CAN_MSG_ID_2_0B;
	tx_heartbeat.frame.id = heartbeated_msg;
	tx_heartbeat.frame.dlc = HEARTBEAT_REPLY_LENGTH;
	frame_set_data(&tx_heartbeat, bytes);
	if (!CANSPI_Transmit(&tx_heartbeat)) tx_drop_count++;
	else heartbeat_led_pulse(now);
}

// Heartbeat LED (PC13, the CAN_DEBUG LED): each heartbeat reply queued lights it for
// HEARTBEAT_LED_ON_MS, then it stays dark at least HEARTBEAT_LED_OFF_MS before the next pulse.
// ROS sends a heartbeat every 100 ms, so while they flow the LED blinks steadily; with no
// heartbeats it stays dark. PC13 drives the Blackpill's on-board LED, which lights when the
// pin is LOW: flip HEARTBEAT_LED_ON if your LED lights on HIGH instead.
#define HEARTBEAT_LED_ON GPIO_PIN_RESET
#define HEARTBEAT_LED_OFF (HEARTBEAT_LED_ON == GPIO_PIN_RESET ? GPIO_PIN_SET : GPIO_PIN_RESET)
#define HEARTBEAT_LED_ON_MS 200u
#define HEARTBEAT_LED_OFF_MS 200u
static bool hb_led_lit = false;
static uint32_t hb_led_tick = 0; // when the LED last changed

static void heartbeat_led_pulse(uint32_t now){
	if (hb_led_lit || now - hb_led_tick < HEARTBEAT_LED_OFF_MS) return;
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, HEARTBEAT_LED_ON);
	hb_led_lit = true;
	hb_led_tick = now;
}

void heartbeat_led_poll(void){
	uint32_t now = HAL_GetTick();
	if (!hb_led_lit || now - hb_led_tick < HEARTBEAT_LED_ON_MS) return;
	HAL_GPIO_WritePin(GPIOC, GPIO_PIN_13, HEARTBEAT_LED_OFF);
	hb_led_lit = false;
	hb_led_tick = now;
}

// TTL expiry / CAN re-init: zero both PWMs, leave DIR pins and cmd_dir_exp as commanded
void motors_stop(void){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
	__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, 0);
	__set_PRIMASK(primask);
}

// set dir + PWM of one motor (TIM_CHANNEL_3 = explicit/steering, TIM_CHANNEL_4 = drive). Steering
// is forced to 0 if its direction runs into a pressed limit switch; drive is never blocked.
// Interrupts are off so a switch press can't land between the check and the compare write.
// DIR pairing (CH3 -> PA5, CH4 -> PA4) is as on the working boards; confirm on the bench.
void motor_set(uint32_t channel, uint8_t dir, uint16_t pwm){
	uint32_t primask = __get_PRIMASK();
	__disable_irq();
	if (channel == TIM_CHANNEL_3){
		cmd_dir_exp = dir;
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_5, dir);
		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, dir_blocked(dir) ? 0 : pwm);
	} else {
		HAL_GPIO_WritePin(GPIOA, GPIO_PIN_4, dir);
		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_4, pwm);
	}
	__set_PRIMASK(primask);
}

// boot-time BNO055 bring-up; afterwards i2c_poll retries every BNO_RETRY_MS while it is down
void imu_boot_init(uint32_t timeout_ms){
	bno_ok = bno_init(timeout_ms);
	bno_retry_tick = HAL_GetTick();
}

// start the I2C read period from now (called at the end of boot)
void i2c_seq_sync(void){
	i2c_seq_tick = HAL_GetTick();
}

void uart_dbg_boot(bool can_ok){
	int n = snprintf(uart_dbg_buf, sizeof(uart_dbg_buf), "BOOT bno_ok=%u can_ok=%u\r\n",
			bno_ok ? 1u : 0u, can_ok ? 1u : 0u);
	if (n > 0) HAL_UART_Transmit(&huart1, (uint8_t *)uart_dbg_buf, n, 50); // blocking is fine at boot
}

// MCP2515 hardware acceptance filters: only the frames CAN_ProcessRx() handles reach
// the RX buffers. Motor commands first (they get RXB0). Call before CANSPI_Initialize().
void CAN_ConfigFilters(void){
	// RXF0/1 (RXB0) = MOTORS + HEARTBEAT, RXF2 (RXB1) = sensor check (unused slots repeat the last id)
	const uint16_t ids[] = { motors_msg, heartbeat_msg, sensor_check_msg };
	CANSPI_SetRxFilters(ids, sizeof(ids) / sizeof(ids[0]));
}

// discard whatever the MCP2515 already holds (frames received during the boot delays or before a re-init)
void CAN_FlushRx(void){
	for (int i = 0; i < CAN_RX_MAX_PER_PASS && CANSPI_messagesInBuffer(); i++){
		(void)CANSPI_Receive(&rx);
	}
}

// Test only (CAN_FAULT_INJECT 1): break the MCP2515 every CAN_FAULT_INJECT_PERIOD_MS, alternating
// a RESET instruction (same end state as a brown-out: config mode, registers at default) and
// a CANCTRL write to listen-only (same as a garbled SPI write). The health check must catch
// both within CAN_HEALTH_PERIOD_MS and CANSPI_Recover() must bring the node back.
void CAN_FaultInjectPoll(void){
#if CAN_FAULT_INJECT
	static uint32_t last = 0;
	static bool reset_next = true;
	uint32_t now = HAL_GetTick();
	if (now - last < CAN_FAULT_INJECT_PERIOD_MS) return;
	last = now;
	if (reset_next) MCP2515_Reset();
	else MCP2515_WriteByte(MCP2515_CANCTRL, 0x60); // REQOP 011 = listen-only
	reset_next = !reset_next;
#endif
}

// contract duty (+-MOTORS_RAW_MAX) -> TIM5 compare 0..255 (ARR 255): full command = full duty
static uint16_t duty_to_compare(int16_t v){
	uint32_t a = (uint32_t)(v < 0 ? -(int32_t)v : v);
	return (uint16_t)((a * 255u + MOTORS_RAW_MAX / 2) / MOTORS_RAW_MAX);
}

// contract sign (drive + = forward, steer + = left) -> DIR pin level; invert from board_config.h
// (INVERT_DRIVE_MOTOR / INVERT_STEER_MOTOR: true = a positive duty sets the DIR pin low)
static uint8_t duty_to_dir(int16_t v, int invert){
	uint8_t dir = (v > 0) ? 1 : 0;
	return invert ? (uint8_t)(dir ^ 1) : dir;
}

// apply one accepted MOTORS frame (seq 0 = safe frame: both motors 0)
static void motors_apply(int16_t drive, int16_t steer, uint8_t seq){
	if (seq == 0){
		drive = 0;
		steer = 0;
	}
	// command_rules_accept already took the frame: the safe frame refreshes the timer too, it is a
	// live "stop" from the Pi
	steer_soft_cut = steer_soft_limit_hit(steer);
	if (steer_soft_cut) steer = 0;   // past the software limit and turning further: hold
	steer_cmd_sign = (int8_t)((steer > 0) - (steer < 0));
	motor_set(TIM_CHANNEL_4, duty_to_dir(drive, INVERT_DRIVE_MOTOR), duty_to_compare(drive));
	motor_set(TIM_CHANNEL_3, duty_to_dir(steer, INVERT_STEER_MOTOR), duty_to_compare(steer)); // limit switches still block
}

// drain the MCP2515 (up to CAN_RX_MAX_PER_PASS frames): heartbeat / sensor check frames are
// handled in arrival order, only the newest valid MOTORS frame is applied, once, at the end
void CAN_ProcessRx(void){
	bool have_motors = false;
	int16_t m_drive = 0, m_steer = 0;
	uint8_t m_seq = 0;

	for (int i = 0; i < CAN_RX_MAX_PER_PASS; i++){
		if (!CANSPI_Receive(&rx)){
			if (!CANSPI_messagesInBuffer()) break; // empty (a corrupt read just moves on to the next)
			continue;
		}
		// frames shorter than the bytes they use are dropped: the missing bytes would be stale
		// register contents from an earlier frame in that MCP2515 RX buffer
		if (rx.frame.id == motors_msg){
			if (rx.frame.dlc != 5) continue;
			int16_t d = (int16_t)(rx.frame.data0 | (rx.frame.data1 << 8));
			int16_t s = (int16_t)(rx.frame.data2 | (rx.frame.data3 << 8));
			if (d > MOTORS_RAW_MAX || d < -MOTORS_RAW_MAX ||
			    s > MOTORS_RAW_MAX || s < -MOTORS_RAW_MAX) continue; // out of range: ignore
			have_motors = true;
			m_drive = d;
			m_steer = s;
			m_seq = rx.frame.data4;
		}
		else if (rx.frame.id == heartbeat_msg){
			if (rx.frame.dlc < 2) continue;
			heartbeater = (uint16_t)rx.frame.data0 + rx.frame.data1;
			CAN_Heartbeat();
		}
		else if (rx.frame.id == sensor_check_msg){
			CAN_Send_SensorCheck();
		}
	}

	// F1 and F2: only the newest frame of the pass, and only if its sequence is ahead of the last one
	if (have_motors && command_rules_accept(&command_rules, m_seq, HAL_GetTick())){
		motors_apply(m_drive, m_steer, m_seq);
	}
}

void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin){
	// switch pressed (rising edge): zero the steering PWM if it is driving into it, at once. Steering
	// moving away is left alone, so release bounce can't stop it backing off the switch. The drive
	// motor is not affected by the steering end stops.
	// Debounce: act on the first edge that reads pressed, ignore that switch's further edges for
	// DEBOUNCE_TIME ms. An edge that reads low (contact bounce) must not start the window, or the
	// real press arriving a moment later would be ignored and the motor would not stop.
	uint32_t now = HAL_GetTick();
	uint8_t dir;
	if (GPIO_Pin == GPIO_PIN_2) dir = 0;
	else if (GPIO_Pin == GPIO_PIN_10) dir = 1;
	else return;
	if (htim5.Instance == NULL || !dir_blocked(dir)) return; // TIM5 not set up yet / bounce, not pressed
	volatile uint32_t *last_edge = (dir == 0) ? &last_edge_left : &last_edge_right;
	if (now - *last_edge < DEBOUNCE_TIME) return;
	*last_edge = now;
	if (dir == 0) limit_edges_left++; else limit_edges_right++;
	if (cmd_dir_exp == dir && __HAL_TIM_GET_COMPARE(&htim5, TIM_CHANNEL_3)){
		__HAL_TIM_SET_COMPARE(&htim5, TIM_CHANNEL_3, 0);
		limit_stops++;
	}
}
