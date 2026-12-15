#ifndef __MOTOR_PROTOCOL_H__
#define __MOTOR_PROTOCOL_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

/*
 * CAN v4 legacy include point.  The active wire contract is declared in
 * can_protocol.h; do not add four-wheel or PID payloads here.  These compact
 * types are kept for source compatibility with old includes and are not used
 * by the v4 command/telemetry path.
 */
typedef struct {
	int16_t velocity_mm_s;
	int16_t omega_mrad_s;
	uint8_t sequence;
	uint8_t flags;
} MotorCommand;

typedef struct {
	int16_t left_mm_s;
	int16_t right_mm_s;
	uint8_t sequence;
	uint8_t reserved;
} MotorTelemetry;

#ifdef __cplusplus
}
#endif

#endif /* __MOTOR_PROTOCOL_H__ */
