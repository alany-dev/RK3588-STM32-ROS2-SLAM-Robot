/*
 * can_protocol.c — CAN frame encoder/decoder and ring-buffer RX dispatch
 *
 * Architecture:
 *   TX path:   tasks.c (periodic) → can_send_xxx() → HAL_CAN_AddTxMessage()
 *   RX path:   CAN1_RX0_IRQ → HAL_CAN_IRQHandler()
 *              → HAL_CAN_RxFifo0MsgPendingCallback() → ringbuf push (ISR)
 *              → can_command_process() → ringbuf pop → dispatch (main loop)
 *
 * The ring buffer decouples the ISR from the main loop: the ISR only does
 * the minimum (copy frame from hardware FIFO to software ringbuf, <5µs),
 * while decoding and action happen in a cooperative scheduling slot.
 */

#include "can_protocol.h"
#include "motor.h"
#include "motor_protocol.h"
#include "imu.h"
#include "pid.h"
#include "ackermann.h"
#include "gimbal.h"
#include "calib.h"
#include <string.h>
#include <math.h>
#include "rtt_debug.h"
#include "FreeRTOS.h"
#include "task.h"

// ---------------------------------------------------------------------------
// Static state
// ---------------------------------------------------------------------------
static CanRingBuf rbuf;
static volatile uint8_t g_estop_active;
static volatile uint8_t g_sys_fault_code;
static volatile uint8_t g_cmd_timeout;
static volatile uint8_t g_cmd_seen;
static volatile uint32_t g_last_cmd_ms;
static uint8_t g_seq_seen[4];
static uint8_t g_last_seq[4];
static uint32_t g_sequence_ms[4];
static uint8_t g_status_seq;
// Task-owned stop state. `g_estop_sequence` is the recovery tag of the current
// E-stop transaction: while engaged it is the accepted engage tag + 1, while
// released it is the token of the honoured release. A release must name exactly
// `g_estop_sequence + 1`, and every new engage transaction moves the tag
// forward, so a release minted for an older transaction can never clear a newer
// stop. `g_session_armed` is cleared at reset and on bus-loss faults so no
// release can be honoured before this boot has seen an engage from the live
// host; that is what stops a release replayed from a previous session (or a
// host retry still in flight) from clearing the post-reset latch.
static uint8_t g_estop_sequence;
static uint8_t g_estop_state;
static uint8_t g_session_armed;
static volatile uint8_t g_rx_overflow;
/* ISR -> task engage handoff. The tag only ever moves forward, so a late
 * duplicate of an older engage cannot overwrite a newer stop that the task
 * has not applied yet. `g_engage_pending` stays set until the task drains it
 * and `g_engage_epoch` changes on every accepted tag transition. */
static volatile uint8_t g_engage_pending;
static volatile uint8_t g_engage_request_valid;
static volatile uint8_t g_engage_token;
static volatile uint8_t g_engage_epoch;
static uint8_t g_engage_epoch_applied;
static uint8_t g_engage_token_applied;
static uint8_t g_last_cmd_zero = 1;
/* 0x206 replies that could not get a TX mailbox yet. Calibration replies are
 * rare but must not be lost to telemetry traffic (the host times out). Only
 * the command task produces and drains this queue. */
#define CALIB_REPLY_QUEUE 4u
static struct {
	uint8_t used;
	uint8_t data[8];
} g_calib_reply_q[CALIB_REPLY_QUEUE];
static uint8_t g_calib_reply_head;
static uint8_t g_calib_reply_tail;

// FreeRTOS task handle — set by vCommandDispatchTask, used by ISR to wake it
TaskHandle_t g_cmd_task_handle = NULL;

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------

// put_i16 in can_protocol.h (static inline)

// Decode little-endian [2] bytes into int16
static inline int16_t get_i16(const uint8_t *buf)
{
	return (int16_t)((uint16_t)buf[0] | ((uint16_t)buf[1] << 8));
}

/* Modulo-256 ordering applies within a live stream. A quiet velocity stream
 * may restart only with a zero command (checked by the dispatcher). */
static int sequence_is_new(uint8_t stream, uint8_t seq, uint32_t received_ms)
{
	if (stream >= sizeof(g_seq_seen)) return 0;
	if (g_seq_seen[stream]) {
		uint8_t delta = (uint8_t)(seq - g_last_seq[stream]);
		uint32_t timeout = stream == 2u ? CAN_GIMBAL_RESYNC_MS : CAN_COMMAND_TIMEOUT_MS;
		if (delta == 0u || ((uint32_t)(received_ms - g_sequence_ms[stream]) < timeout &&
		    delta >= 128u))
			return 0;
	}
	g_seq_seen[stream] = 1;
	g_last_seq[stream] = seq;
	g_sequence_ms[stream] = received_ms;
	return 1;
}

// Send one CAN frame. Non-blocking — drops if all 3 mailboxes are busy.
// Never aborts active mailboxes (that corrupts the frame on the bus).
int can_send_frame(uint32_t std_id, const uint8_t *data, uint8_t dlc)
{
	CAN_TxHeaderTypeDef tx = {0};
	if ((data == NULL) || (std_id > 0x7FFu) || (dlc > 8u))
		return -1;
	uint32_t mb;

	tx.StdId = std_id;
	tx.IDE = CAN_ID_STD;
	tx.RTR = CAN_RTR_DATA;
	tx.DLC = dlc;

	/* RQCP bits are at 0/8/16, not consecutive bits. W1C only completed
	 * requests; never write ABRQ or read-modify-write this status register. */
	uint32_t tsr = READ_REG(hcan1.Instance->TSR);
	static const uint32_t rqcp_masks[3] = {
		CAN_TSR_RQCP0, CAN_TSR_RQCP1, CAN_TSR_RQCP2
	};
	static const uint32_t rqcp_flags[3] = {
		CAN_FLAG_RQCP0, CAN_FLAG_RQCP1, CAN_FLAG_RQCP2
	};
	for (unsigned m = 0; m < 3u; m++) {
		if (tsr & rqcp_masks[m])
			__HAL_CAN_CLEAR_FLAG(&hcan1, rqcp_flags[m]);
	}

	/* HAL reads all eight bytes even for a short DLC. */
	uint8_t payload[8] = {0};
	memcpy(payload, data, dlc);
	HAL_StatusTypeDef rc = HAL_CAN_AddTxMessage(&hcan1, &tx, payload, &mb);
	if (rc != HAL_OK) {
		// No free mailbox — frame dropped. Normal when bus is saturated
		// or RK3588 is offline (all mailboxes stuck waiting for ACK).
		static uint32_t drop_cnt;
		drop_cnt++;
		if (drop_cnt == 1 || drop_cnt % 5000 == 0) {
			RTT_INF("CAN drop: %lu frames (TSR=0x%08lX ESR=0x%08lX)\n",
				(unsigned long)drop_cnt,
				(unsigned long)READ_REG(hcan1.Instance->TSR),
				(unsigned long)READ_REG(hcan1.Instance->ESR));
		}
		return -1;
	}
	return 0;
}

// ---------------------------------------------------------------------------
// Ring buffer (producer: ISR, consumer: main loop)
// ---------------------------------------------------------------------------

/* Engage requests only move forward: a late duplicate of an older request can
 * therefore never replace a newer stop that the task has not applied yet.
 * The host increments its request counter for every new stop transaction. */
static inline int estop_request_is_newer(uint8_t candidate, uint8_t current)
{
	return (int8_t)(candidate - current) > 0;
}

/* ISR records safety events independently of ring capacity. Only the command
 * task owns the stop state, recovery token and actuator changes. */
static inline void ringbuf_push(const CanRxFrame *f)
{
	if (f->header.IDE == CAN_ID_STD && f->header.RTR == CAN_RTR_DATA &&
	    f->header.StdId == CAN_ID_ESTOP && f->header.DLC == CAN_ESTOP_DLC &&
	    f->data[0] == CAN_ESTOP_ENGAGE) {
		const uint8_t request = f->data[1];
		if (!g_engage_request_valid) {
			g_engage_token = request;
			g_engage_request_valid = 1;
			++g_engage_epoch;
		} else if (request != g_engage_token &&
			   estop_request_is_newer(request, g_engage_token)) {
			g_engage_token = request;
			++g_engage_epoch;
		}
		/* An older request still latches the stop; it just does not become
		 * the current transaction tag or overwrite a newer one. */
		g_engage_pending = 1;
		return;
	}
	uint32_t head = rbuf.head;
	uint32_t next = (head + 1u) % CAN_RX_RINGBUF_SIZE;
	if (next == rbuf.tail) {
		g_rx_overflow = 1;
		return;
	}
	rbuf.buf[head] = *f;
	__DMB();
	rbuf.head = next;
}

/* Apply a newly observed stop before dispatching any queued release/motion.
 * The short critical section only transfers ISR state and discards backlog;
 * motor operations may acquire a mutex and must stay outside it. */
static int process_pending_stop(void)
{
	taskENTER_CRITICAL();
	const uint8_t overflow = g_rx_overflow;
	const uint8_t engage = g_engage_pending;
	if (!overflow && !engage) {
		taskEXIT_CRITICAL();
		return 0;
	}
	const uint8_t epoch = g_engage_epoch;
	const uint8_t request = g_engage_token;
	/* Engage frames repeat at 100 Hz. A repeat of the transaction the task
	 * already applied is idempotent while that stop is still engaged; once the
	 * stop has been released the same tag means the host re-armed, so it must
	 * open a new transaction instead of silently re-latching a released tag. */
	const int retry = !overflow && engage && g_session_armed && g_estop_active &&
		g_estop_state == CAN_ESTOP_STATE_ENGAGED &&
		epoch == g_engage_epoch_applied && request == g_engage_token_applied;
	g_rx_overflow = 0;
	g_engage_pending = 0;
	/* A 100 Hz idempotent engage retry must not discard queued calibration
	 * frames; only a new stop/overflow invalidates the backlog. */
	if (!retry) {
		rbuf.tail = rbuf.head;
		__DMB();
	}
	if (engage) {
		g_engage_epoch_applied = epoch;
		g_engage_token_applied = request;
	}
	if (overflow) {
		/* A overflow may have swallowed a newer engage: require a fresh one. */
		g_session_armed = 0;
		g_sys_fault_code = CAN_FAULT_RX_OVERFLOW;
	} else if (engage) {
		g_session_armed = 1;
	}
	if (!retry) {
		/* The host mints the transaction tag, so it can send the matching RELEASE
		 * without first waiting for a 1 Hz status frame. Only a strictly newer tag
		 * is adopted; a stale engage still latches the stop but advances the tag
		 * instead, so a release minted for an older stop can never match it. */
		if (engage && estop_request_is_newer(request, g_estop_sequence))
			g_estop_sequence = request;
		else
			++g_estop_sequence; /* invalidate every release minted before this stop */
		g_estop_state = overflow ? CAN_ESTOP_STATE_BOOT : CAN_ESTOP_STATE_ENGAGED;
	}
	g_estop_active = 1;
	g_cmd_seen = 0;
	taskEXIT_CRITICAL();
	if (retry)
		return 0;	/* keep processing the current frame */
	motor_control_latch_estop();
	/* E-stop stops propulsion only. Steering and the camera gimbal remain
	 * controllable (steering via 0x106), so keep the current steering pulse. */
	ackermann_stop_drive();
	return 1;
}

static inline int ringbuf_pop(CanRxFrame *f)
{
	uint32_t tail = rbuf.tail;
	if (tail == rbuf.head) return 0;
	__DMB();
	*f = rbuf.buf[tail];
	rbuf.tail = (tail + 1u) % CAN_RX_RINGBUF_SIZE;
	__DMB();
	return 1;
}

int can_ringbuf_is_empty(void) { return rbuf.tail == rbuf.head; }
int can_ringbuf_is_full(void)
{
	return ((rbuf.head + 1) % CAN_RX_RINGBUF_SIZE) == rbuf.tail;
}

// ---------------------------------------------------------------------------
// Initialization
// ---------------------------------------------------------------------------


int can_protocol_init(void)
{
	RTT_INF("CAN init: starting...\n");

	/* Initialize ISR/task shared state before enabling the RX notification. */
	memset(&rbuf, 0, sizeof(rbuf));
	memset(g_seq_seen, 0, sizeof(g_seq_seen));
	memset(g_last_seq, 0, sizeof(g_last_seq));
	memset(g_sequence_ms, 0, sizeof(g_sequence_ms));
	g_status_seq = 0;
	g_estop_sequence = 0;
	/* BOOT: nothing in this session has been armed yet, so no release can be
	 * honoured before an engage from the live host arrives. */
	g_estop_state = CAN_ESTOP_STATE_BOOT;
	g_session_armed = 0;
	g_rx_overflow = 0;
	g_engage_pending = 0;
	g_engage_request_valid = 0;
	g_engage_token = 0;
	g_engage_epoch = 0;
	g_engage_epoch_applied = 0;
	g_engage_token_applied = 0;
	g_last_cmd_zero = 1;
	g_cmd_seen = 0;
	g_cmd_timeout = 0;
	/* Fail closed at reset: explicit host release is required before motion. */
	g_estop_active = 1;
	g_sys_fault_code = 0;
	g_last_cmd_ms = HAL_GetTick();

	// --- RCC reset CAN1 to clear stuck mailboxes ---
	__HAL_RCC_CAN1_CLK_ENABLE();
	SET_BIT(RCC->APB1RSTR, RCC_APB1RSTR_CAN1RST);
	__NOP(); __NOP();
	CLEAR_BIT(RCC->APB1RSTR, RCC_APB1RSTR_CAN1RST);

	// Re-init CAN after reset; keep the boot E-stop latched on failure.
	if (HAL_CAN_Init(&hcan1) != HAL_OK) {
		g_sys_fault_code = CAN_FAULT_INIT;
		return -1;
	}

	/* Exact standard-ID list, 16-bit mode: v6 accepts 0x101..0x106. Four IDs
	 * fit per bank; 0x105/0x106 share bank 1. */
	CAN_FilterTypeDef f = {0};
	f.FilterMode = CAN_FILTERMODE_IDLIST;
	f.FilterScale = CAN_FILTERSCALE_16BIT;
	f.FilterFIFOAssignment = CAN_RX_FIFO0;
	f.FilterActivation = ENABLE;
	f.SlaveStartFilterBank = 14;

	f.FilterBank = 0;
	f.FilterIdLow = (CAN_ID_MOTOR_CMD << 5);
	f.FilterMaskIdLow = (CAN_ID_ESTOP << 5);
	f.FilterIdHigh = (CAN_ID_GIMBAL_CMD << 5);
	f.FilterMaskIdHigh = (CAN_ID_CALIB_CMD << 5);
	if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) {
		g_sys_fault_code = CAN_FAULT_INIT;
		RTT_ERR("CAN init: RX filter bank 0 config FAILED\n");
		return -1;
	}
	f.FilterBank = 1;
	f.FilterIdLow = (CAN_ID_STEER_TEST << 5);
	f.FilterMaskIdLow = (CAN_ID_STEER_CMD << 5);
	f.FilterIdHigh = (CAN_ID_STEER_TEST << 5);
	f.FilterMaskIdHigh = (CAN_ID_STEER_TEST << 5);
	if (HAL_CAN_ConfigFilter(&hcan1, &f) != HAL_OK) {
		g_sys_fault_code = CAN_FAULT_INIT;
		RTT_ERR("CAN init: RX filter bank 1 config FAILED\n");
		return -1;
	}

	/* Do not start RX IRQs before the scheduler and command task exist. */
	RTT_INF("CAN init: filter configured, RX deferred until command task starts\n");
	return 0;
}

int can_protocol_start_rx(void)
{
	if (HAL_CAN_Start(&hcan1) != HAL_OK) {
		g_sys_fault_code = CAN_FAULT_INIT;
		return -1;
	}
	if (HAL_CAN_ActivateNotification(&hcan1,
	    CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK) {
		(void)HAL_CAN_Stop(&hcan1);
		g_sys_fault_code = CAN_FAULT_INIT;
		return -1;
	}
	RTT_INF("CAN started after RTOS command task ready\n");
	return 0;
}

// TX layouts are emitted by the existing cantxTask at 125/10/250/1 Hz.


// ---------------------------------------------------------------------------
// RX — Interrupt callback (ISR context, <5µs)
// ---------------------------------------------------------------------------

void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
	CanRxFrame f;
	BaseType_t xHigherPriorityTaskWoken = pdFALSE;

	if (HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO0, &f.header, f.data) != HAL_OK)
		return;
	f.received_ms = HAL_GetTick();
	ringbuf_push(&f);

	// RX IRQs are started only from the live command task after scheduler start.
	if (g_cmd_task_handle != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING) {
		vTaskNotifyGiveFromISR(g_cmd_task_handle, &xHigherPriorityTaskWoken);
		portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
	}
}

// ---------------------------------------------------------------------------
// RX — Command dispatch (main loop, cooperative slot)
// ---------------------------------------------------------------------------

void HAL_CAN_ErrorCallback(CAN_HandleTypeDef *hcan)
{
	/* HAL clears the hardware FOV bit before invoking this callback. */
	if (hcan == &hcan1 && (hcan->ErrorCode & HAL_CAN_ERROR_RX_FOV0)) {
		g_rx_overflow = 1;
		hcan->ErrorCode &= ~HAL_CAN_ERROR_RX_FOV0;
	}
}

static void calib_reply_flush(void)
{
	while (g_calib_reply_tail != g_calib_reply_head) {
		const uint8_t idx = g_calib_reply_tail;
		if (can_send_frame(CAN_ID_CALIB_REPLY, g_calib_reply_q[idx].data,
				   CAN_CALIB_REPLY_DLC) != 0)
			break;
		g_calib_reply_q[idx].used = 0;
		g_calib_reply_tail = (uint8_t)((g_calib_reply_tail + 1u) % CALIB_REPLY_QUEUE);
	}
}

void can_command_process(void)
{
	(void)process_pending_stop();
	calib_reply_flush();
	CanRxFrame f;
	while (ringbuf_pop(&f)) {
		/* A safety event arriving after pop invalidates this local frame too. */
		if (process_pending_stop()) continue;
		if (f.header.IDE != CAN_ID_STD || f.header.RTR != CAN_RTR_DATA ||
		    (uint32_t)(HAL_GetTick() - f.received_ms) >= CAN_COMMAND_TIMEOUT_MS)
			continue;

		switch (f.header.StdId) {
		case CAN_ID_MOTOR_CMD: {
			if (f.header.DLC != CAN_MOTOR_CMD_DLC ||
			    (f.data[5] & (uint8_t)~CAN_CMD_VALID) != 0u ||
			    !(f.data[5] & CAN_CMD_VALID))
				break;
			int16_t v_mms = get_i16(&f.data[0]);
			int16_t omega_mrad_s = get_i16(&f.data[2]);
			if (v_mms < -2000 || v_mms > 2000 ||
			    omega_mrad_s < -3000 || omega_mrad_s > 3000)
				break;
			if (g_seq_seen[0] &&
			    (uint32_t)(f.received_ms - g_sequence_ms[0]) >= CAN_COMMAND_TIMEOUT_MS &&
			    (v_mms != 0 || omega_mrad_s != 0))
				break; /* restart must establish a safe zero before motion */
			if (!sequence_is_new(0, f.data[4], f.received_ms)) break;
			g_last_cmd_ms = f.received_ms;
			g_cmd_seen = 1;
			g_cmd_timeout = 0;
			g_last_cmd_zero = (v_mms == 0 && omega_mrad_s == 0);
			if (!g_estop_active && !calib_session_active())
				ackermann_set_cmd((float)v_mms, (float)omega_mrad_s * 0.001f);
			break;
		}

		case CAN_ID_ESTOP:
			/* Engage is handled out-of-band by the ISR; releases never bypass
			 * ordering and must name the current recovery token + 1. */
			if (f.header.DLC != CAN_ESTOP_DLC || f.data[0] != CAN_ESTOP_RELEASE)
				break;
			/* Post-reset handshake: a release is only meaningful once this
			 * session has armed itself through an engage. Released state is also
			 * a valid base, so a duplicated release stays idempotent. */
			if (!g_session_armed)
				break;
			if (!g_estop_active &&
			    (g_estop_state == CAN_ESTOP_STATE_RELEASED) &&
			    f.data[1] == g_estop_sequence)
				break; /* idempotent retry: do not interrupt later motion */
			if (f.data[1] != (uint8_t)(g_estop_sequence + 1u) ||
			    g_sys_fault_code == CAN_FAULT_INIT)
				break;
			motor_control_latch_estop();
			ackermann_stop_drive();
			/* A calibration session holds the wheels braked independently of
			 * the CAN E-stop state; do not release the motor latch here. */
			if (!calib_session_active())
				motor_control_release_estop();
			taskENTER_CRITICAL();
			if (!g_rx_overflow && !g_engage_pending && g_session_armed) {
				g_estop_active = 0;
				g_estop_sequence = f.data[1];
				g_estop_state = CAN_ESTOP_STATE_RELEASED;
				g_cmd_seen = 0;
				rbuf.tail = rbuf.head;
				__DMB();
				if (g_sys_fault_code == CAN_FAULT_RX_OVERFLOW) g_sys_fault_code = 0;
			}
			taskEXIT_CRITICAL();
			/* A concurrent ISR stop wins over this release, including its ACK. */
			(void)process_pending_stop();
			break;

		case CAN_ID_GIMBAL_CMD: {
			if (f.header.DLC != CAN_GIMBAL_CMD_DLC ||
			    (f.data[4] > 1u) || (f.data[6] & (uint8_t)~CAN_CMD_VALID) != 0u ||
			    !(f.data[6] & CAN_CMD_VALID))
				break;
			if (calib_session_active())
				break; /* calibration owns steering/gimbal; ignore targets */
			int16_t pan_cdeg = get_i16(&f.data[0]);
			int16_t tilt_cdeg = get_i16(&f.data[2]);
			/* Parser accepts the full validated calibration range
			 * (|deg| <= 90); gimbal_set_angle clamps to the table. */
			if (pan_cdeg < -9000 || pan_cdeg > 9000 ||
			    tilt_cdeg < -9000 || tilt_cdeg > 9000 ||
			    !sequence_is_new(2, f.data[5], f.received_ms))
				break;
			gimbal_set_enabled(f.data[4]);
			if (f.data[4])
				gimbal_set_angle((float)pan_cdeg * 0.01f,
						 (float)tilt_cdeg * 0.01f, 0);
			break;
		}

		case CAN_ID_CALIB_CMD: {
			if (f.header.DLC != CAN_CALIB_CMD_DLC ||
			    f.data[7] != CAN_CMD_VALID)
				break;
			const uint8_t opcode = f.data[0];
			const uint8_t param = f.data[1];
			const uint8_t seq = f.data[6];
			const int32_t value = (int32_t)((uint32_t)f.data[2] |
				((uint32_t)f.data[3] << 8) |
				((uint32_t)f.data[4] << 16) |
				((uint32_t)f.data[5] << 24));
			int32_t applied = 0;
			uint8_t result = CALIB_RESULT_BAD_FRAME;
			switch (opcode) {
			case CALIB_OP_SET:
				if (!calib_session_active() && !calib_idle_safe()) {
					result = CALIB_RESULT_REJECTED_MOVING;
				} else {
					result = calib_set_param(param, value, &applied);
				}
				break;
			case CALIB_OP_GET:
				result = calib_get_param(param, &applied);
				break;
			case CALIB_OP_SAVE:
				if (!calib_session_active() && !calib_idle_safe()) {
					result = CALIB_RESULT_REJECTED_MOVING;
				} else {
					result = calib_save();
					if (result != CALIB_RESULT_OK)
						applied = (int32_t)calib_flash_diag();
				}
				break;
			case CALIB_OP_DEFAULTS:
				if (!calib_session_active() && !calib_idle_safe())
					result = CALIB_RESULT_REJECTED_MOVING;
				else
					result = calib_restore_defaults();
				break;
			case CALIB_OP_RAW_SERVO: {
				uint16_t pulse = 0;
				if (value < 0 || value > 65535) {
					result = CALIB_RESULT_INVALID_VALUE;
				} else {
					result = calib_raw_servo(param, (uint16_t)value, &pulse);
					applied = pulse;
				}
				break;
			}
			case CALIB_OP_SESSION:
				calib_session_keepalive();
				applied = 0;
				result = CALIB_RESULT_OK;
				break;
			case CALIB_OP_END:
				calib_session_end();
				applied = 0;
				result = CALIB_RESULT_OK;
				break;
			default:
				result = CALIB_RESULT_BAD_FRAME;
				break;
			}
			RTT_INF("CALIB: cmd op=%u param=%u val=%ld -> res=%u applied=%ld\n",
				(unsigned)opcode, (unsigned)param, (long)value,
				(unsigned)result, (long)applied);
			(void)can_send_calib_reply(result, opcode, param, seq, applied);
			break;
		}

		case CAN_ID_STEER_TEST: {
			if (f.header.DLC != CAN_STEER_TEST_DLC ||
			    f.data[3] != CAN_CMD_VALID)
				break;
			const int16_t deg_x100 = get_i16(&f.data[0]);
			const uint8_t seq = f.data[2];
			uint16_t pulse = 0;
			uint8_t result = calib_steer_test(deg_x100, &pulse);
			int32_t applied = (result == CALIB_RESULT_OK) ? (int32_t)pulse : 0;
			(void)can_send_calib_reply(result, CALIB_OP_STEER_TEST, 0,
						   seq, applied);
			break;
		}

		case CAN_ID_STEER_CMD: {
			if (f.header.DLC != CAN_STEER_CMD_DLC ||
			    (f.data[3] & (uint8_t)~CAN_CMD_VALID) != 0u ||
			    !(f.data[3] & CAN_CMD_VALID))
				break;
			/* Dedicated E-stop steering path. It is deliberately rejected
			 * outside E-stop (0x101 owns steering while driving) and during a
			 * calibration session (0x105 owns steering there). Drive motors
			 * stay latched because ackermann_set_steer only moves the servo
			 * when v is zero. */
			if (!g_estop_active || calib_session_active())
				break;
			const int16_t deg_x100 = get_i16(&f.data[0]);
			if (deg_x100 < -9000 || deg_x100 > 9000 ||
			    !sequence_is_new(3, f.data[2], f.received_ms))
				break;
			ackermann_set_steer((float)deg_x100 * 0.01f * 0.0174532925f);
			break;
		}

		default:
			break;
		}
		(void)process_pending_stop();
	}
	(void)process_pending_stop();
}

void can_command_watchdog_process(void)
{
	calib_session_task();
	uint32_t now = HAL_GetTick();
	if (g_cmd_seen && !g_cmd_timeout &&
	    (uint32_t)(now - g_last_cmd_ms) >= CAN_COMMAND_TIMEOUT_MS) {
		g_cmd_timeout = 1;
		if (g_estop_active)
			ackermann_stop_drive();
		else
			ackermann_stop();
	}
}

uint8_t can_estop_is_active(void) { return g_estop_active; }
uint8_t can_command_timed_out(void) { return g_cmd_timeout; }
uint8_t can_last_motion_was_zero(void) { return g_last_cmd_zero; }

// ---------------------------------------------------------------------------


// ---------------------------------------------------------------------------
// TX — protocol status frame 0x205 @ 1Hz. Battery remains unavailable.
// ---------------------------------------------------------------------------

int can_send_sys_status(void)
{
	uint8_t buf[8] = {0};
	taskENTER_CRITICAL();
	buf[0] = can_get_status_flags();
	buf[1] = can_get_fault_code();
	buf[6] = g_estop_sequence;
	/* A stop still pending in the ISR handoff (or a lost frame) means the
	 * reported tag may already be stale: report BOOT so the host can never
	 * read a releasable state that the newest stop has invalidated. */
	buf[7] = (g_engage_pending || g_rx_overflow) ? CAN_ESTOP_STATE_BOOT : g_estop_state;
	taskEXIT_CRITICAL();
	put_i16(&buf[2], 0); /* no proven battery divider/source */
	buf[4] = g_status_seq++;
	buf[5] = gimbal_is_enabled();
	return can_send_frame(CAN_ID_SYS_STATUS, buf, 8);
}

uint8_t can_get_status_flags(void)
{
	uint8_t f = 0;
	if (g_estop_active || g_engage_pending || g_rx_overflow) f |= SYS_FLAG_ESTOP;
	if (can_get_fault_code()) f |= SYS_FLAG_FAULT;
	if (g_imu_ready) f |= SYS_FLAG_IMU_READY;
	if (g_cmd_timeout) f |= SYS_FLAG_CMD_TIMEOUT;
	return f;
}

uint8_t can_get_fault_code(void)
{
	return g_rx_overflow ? CAN_FAULT_RX_OVERFLOW : g_sys_fault_code;
}

int can_send_calib_reply(uint8_t result, uint8_t opcode, uint8_t param,
			 uint8_t seq, int32_t value)
{
	uint8_t buf[8];
	buf[0] = result;
	buf[1] = opcode;
	buf[2] = param;
	buf[3] = seq;
	buf[4] = (uint8_t)(value & 0xff);
	buf[5] = (uint8_t)((uint32_t)value >> 8);
	buf[6] = (uint8_t)((uint32_t)value >> 16);
	buf[7] = (uint8_t)((uint32_t)value >> 24);
	/* Try directly first; on a busy TX mailbox enqueue for retry so the host
	 * always gets its 0x206 reply instead of timing out. */
	if (can_send_frame(CAN_ID_CALIB_REPLY, buf, CAN_CALIB_REPLY_DLC) == 0)
		return 0;
	const uint8_t next = (uint8_t)((g_calib_reply_head + 1u) % CALIB_REPLY_QUEUE);
	if (next == g_calib_reply_tail)
		return -1;
	memcpy(g_calib_reply_q[g_calib_reply_head].data, buf, sizeof(buf));
	g_calib_reply_q[g_calib_reply_head].used = 1;
	g_calib_reply_head = next;
	calib_reply_flush();
	return 0;
}

/* Called around a flash sector erase (~1-2 s CPU stall) from calib_save():
 * stop RX notifications, then on resume drain frames that accumulated while
 * the CPU could not run so a stale command/engage is not dispatched late.
 * The host repeats its 100 Hz E-stop/commands, so a real stop is not lost. */
void can_rx_pause(void)
{
	(void)HAL_CAN_DeactivateNotification(&hcan1,
		CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN);
}

void can_rx_resume(void)
{
	/* Frames that arrived while the CPU was stalled in flash erase are still
	 * in the hardware FIFO. Replay them through the normal ring buffer (age
	 * filtering in the command loop discards stale motion, while engage
	 * requests latch in ringbuf_push), then re-enable RX notifications. */
	CAN_RxHeaderTypeDef hdr;
	CanRxFrame f;
	for (uint8_t i = 0; i < 3u; i++) {
		if (HAL_CAN_GetRxMessage(&hcan1, CAN_RX_FIFO0, &hdr, &f.data[0]) != HAL_OK)
			break;
		f.header = hdr;
		f.received_ms = HAL_GetTick();
		ringbuf_push(&f);
	}
	__HAL_CAN_CLEAR_FLAG(&hcan1, CAN_FLAG_FOV0);
	__HAL_CAN_CLEAR_FLAG(&hcan1, CAN_FLAG_FF0);
	if (HAL_CAN_ActivateNotification(&hcan1,
	    CAN_IT_RX_FIFO0_MSG_PENDING | CAN_IT_RX_FIFO0_OVERRUN) != HAL_OK) {
		g_sys_fault_code = CAN_FAULT_INIT;
		RTT_ERR("CAN RX resume after flash failed\n");
	}
}
