#include "rtt_console.h"
#include "imu.h"
#include "can_protocol.h"
#include "rtt_debug.h"
#include "gimbal.h"
#include "ackermann.h"
#include "calib.h"
#include "math.h"
#include <stdio.h>
#include <string.h>
#include <stdlib.h>

extern uint8_t    g_imu_ready;

// RTT 通道分配（RTT_CH_TERMINAL 在 rtt_debug.h 中）
#define RTT_CH_SCOPE_MTR  1   // motor waveform (8ch int16)
#define RTT_CH_SCOPE_IMU  2   // IMU raw waveform (8ch int16)

// Scope period (ms)
#define SCOPE_PERIOD_MS   10
#define CMD_BUF_SIZE      64

// Motor scope format name
#define JSCOPE_MTR_NAME   "JScope_I2I2I2I2I2I2I2I2"
#define JSCOPE_IMU_NAME   "JScope_I2I2I2I2I2I2I2I2"

// Telemetry view mode
typedef enum { VIEW_OFF = 0, VIEW_MOTOR, VIEW_IMU, VIEW_ALL } TelemView;
static TelemView g_view = VIEW_OFF;

#pragma pack(push, 1)
typedef struct {
	int16_t m1_act, m1_tgt, m2_act, m2_tgt;
	int16_t m3_act, m3_tgt, m4_act, m4_tgt;
} MotorScope;
typedef struct {
	int16_t ax, ay, az;   // accel ×100  (m/s²)
	int16_t gx, gy, gz;   // gyro  ×1000 (rad/s)
	int16_t mx, my;       // mag   ×10   (µT)
} ImuScope;
#pragma pack(pop)

static uint8_t g_scope_mtr_buf[512];
static uint8_t g_scope_imu_buf[512];

void rtt_console_init(void)
{
	SEGGER_RTT_ConfigUpBuffer(RTT_CH_SCOPE_MTR, JSCOPE_MTR_NAME,
				  (char*)g_scope_mtr_buf, sizeof(g_scope_mtr_buf),
				  SEGGER_RTT_MODE_NO_BLOCK_SKIP);
	SEGGER_RTT_ConfigUpBuffer(RTT_CH_SCOPE_IMU, JSCOPE_IMU_NAME,
				  (char*)g_scope_imu_buf, sizeof(g_scope_imu_buf),
				  SEGGER_RTT_MODE_NO_BLOCK_SKIP);

	RTT_CON(
		"\n"
		"========================================\n"
		"  STM32 Debug Console\n"
		"  J-LINK RTT ready.  Type 'help' for commands.\n"
		"========================================\n\n");
}

// --- help ---
static void cmd_help(void)
{
	static const char *lines[] = {
	"--- RTT Commands ---",
	"  help                        show this message",
	"  m<N> <speed>                set motor N target (mm/s, N=1..2)",
	"  all <speed>                 set both motors",
	"  s                           stop all motors",
	"  status                      motor status snapshot",
	"  imu                         IMU raw sensor snapshot",
	"  view motor|imu|all|off      periodic telemetry display",
	"  kp/ki/kd <N|all> <val>      PID params",
	"  kf     <N|all> <val>        feed-forward gain",
	"  can                          CAN bus status",
	"  gimbal <pan> <tilt>          set gimbal angle (deg)",
	"  gimbal center                center gimbal",
	"  steer <deg>                  set front steering angle",
	"",
	"Telemetry is OFF by default.  Use 'view motor' to enable.",
	"J-Scope waveform channels (always active):",
	"  ch1: M1(R)_act M1(R)_tgt M2(L)_act M2(L)_tgt 0 0 0 0 (10ms)",
	"  ch2: Ax Ay Az Gx Gy Gz 0 0 (10ms)",
	NULL};
	for (int i = 0; lines[i]; i++)
		RTT_CON( "%s\n", lines[i]);
}

// --- view command ---
static void cmd_view(const char *arg)
{
	if (arg[0] == '\0') {
		RTT_CON("usage: view motor|imu|all|off\n");
		return;
	}
	if (strcmp(arg, "imu") == 0) {
		g_view = VIEW_IMU;
		RTT_CON( "Telemetry: IMU only\n");
	} else if (strcmp(arg, "all") == 0) {
		g_view = VIEW_ALL;
		RTT_CON( "Telemetry: motor + IMU\n");
	} else if (strcmp(arg, "off") == 0) {
		g_view = VIEW_OFF;
		RTT_CON( "Telemetry: off\n");
	} else {
		g_view = VIEW_MOTOR;
		RTT_CON( "Telemetry: motor only\n");
	}
}

// --- can status ---
static void cmd_can(void)
{
	RTT_CON(
		"CAN status:\n"
		"  Prescaler: %lu  Baud: 500kbps\n"
		"  TSR=0x%08lX  ESR=0x%08lX\n"
		"  RX ringbuf: empty=%d full=%d (depth %d)\n"
		"  E-stop=%u timeout=%u fault=%u\n",
		hcan1.Init.Prescaler,
		(unsigned long)READ_REG(hcan1.Instance->TSR),
		(unsigned long)READ_REG(hcan1.Instance->ESR),
		can_ringbuf_is_empty(), can_ringbuf_is_full(), CAN_RX_RINGBUF_SIZE,
		(unsigned)can_estop_is_active(), (unsigned)can_command_timed_out(),
		(unsigned)can_get_fault_code());
}

// --- status ---
static void cmd_status(void)
{
	RTT_CON(
		"Motor  Target(mm/s)  Actual(mm/s)  PWM   Kp    Ki    Kd     Kf\n");
	for (int i = 0; i < MOTOR_COUNT; i++) {
		Motor m;
		motor_control_copy_state((MotorID)i, &m);
		RTT_CON(
			"  %s    %6d         %6d        %4ld   %d.%02d  %d.%03d  %d.%03d  %d.%02d\n",
			(i == MOTOR_M1_RB) ? "M1(R)" : "M2(L)",
			m.target_speed, m.actual_speed, m.pwm_output,
			(int)m.pid.Kp, (int)(m.pid.Kp*100)%100,
			(int)m.pid.Ki, (int)(m.pid.Ki*1000)%1000,
			(int)m.pid.Kd, (int)(m.pid.Kd*1000)%1000,
			(int)m.ff_gain, (int)(m.ff_gain*100)%100);
	}
}

// --- imu snapshot: raw → SI + CAN encoding on demand ---
static void cmd_imu(void)
{
	if (!g_imu_ready) {
		RTT_CON( "[IMU] NOT READY\n");
		return;
	}
	ImuData snapshot;
	imu_copy_snapshot(&snapshot);
	const ImuData *s = &snapshot;

	// Body-frame raw → SI
	float af[3], gf[3];
	for (int i = 0; i < 3; i++) {
		af[i] = (float)s->accel[i] / 8192.0f * 9.80665f;
		gf[i] = (float)s->gyro[i]  / 65.536f;  // °/s
	}
	float tc   = (float)s->temp / 333.87f + 21.0f;

	int16_t can_ax = s->accel[0];
	int16_t can_ay = s->accel[1];
	int16_t can_az = s->accel[2];
	int16_t can_gx = s->gyro[0];
	int16_t can_gy = s->gyro[1];
	int16_t can_gz = s->gyro[2];
	int16_t can_temp_centi_c = s->temp_centi_c;

	RTT_CON(
		"--- IMU SI -----------------------\n"
		"  Accel: X=%4d.%02d Y=%4d.%02d Z=%4d.%02d (m/s2)\n"
		"  Gyro:  X=%4d.%02d Y=%4d.%02d Z=%4d.%02d (dps)\n"
		"  Mag:   N/A (QMI8658 no magnetometer)  Temp=%d.%d C\n"
		"--- CAN raw ADC (body frame) -----\n"
		"  0x203 accel: %6d %6d %6d  (250Hz)\n"
		"  0x204 gyro: %6d %6d %6d; temp=%d centi-C (250Hz)\n"
		"  0x205 status: battery unavailable unless flagged valid\n",
		(int)(af[0]*100)/100, ((int)(fabsf(af[0])*100))%100,
		(int)(af[1]*100)/100, ((int)(fabsf(af[1])*100))%100,
		(int)(af[2]*100)/100, ((int)(fabsf(af[2])*100))%100,
		(int)(gf[0]*100)/100, ((int)(fabsf(gf[0])*100))%100,
		(int)(gf[1]*100)/100, ((int)(fabsf(gf[1])*100))%100,
		(int)(gf[2]*100)/100, ((int)(fabsf(gf[2])*100))%100,
		(int)(tc*10)/10, ((int)(fabsf(tc)*10))%10,
		can_ax, can_ay, can_az,
		can_gx, can_gy, can_gz, can_temp_centi_c);
}

// --- motor ---
static void cmd_motor(int idx, int16_t v) {
	if (calib_session_active()) {
		RTT_CON("Rejected: calibration session active (wheels locked).\n");
		return;
	}
	motor_control_set_target((MotorID)idx, v);
	RTT_CON( "%s -> %d\n", (idx == MOTOR_M1_RB) ? "M1(R)" : "M2(L)", v);
}
static void cmd_all(int16_t v) {
	if (calib_session_active()) {
		RTT_CON("Rejected: calibration session active (wheels locked).\n");
		return;
	}
	for (int i=0;i<MOTOR_COUNT;i++) motor_control_set_target((MotorID)i,v);
	RTT_CON( "Both -> %d\n", v);
}
static void cmd_stop(void) {
	motor_control_stop_all();
	RTT_CON( "Stopped.\n");
}
static void cmd_pid(int idx, char t, float v) {
	Motor m;
	if (idx < 0 || idx >= MOTOR_COUNT || !isfinite(v)) return;
	motor_control_copy_state((MotorID)idx, &m);
	switch(t){
	case 'p': motor_control_set_pid_params((MotorID)idx, v, m.pid.Ki, m.pid.Kd); break;
	case 'i': motor_control_set_pid_params((MotorID)idx, m.pid.Kp, v, m.pid.Kd); break;
	case 'd': motor_control_set_pid_params((MotorID)idx, m.pid.Kp, m.pid.Ki, v); break;
	case 'f': motor_control_set_ff_gain((MotorID)idx, v); break;
	default: return;
	}
	RTT_CON( "%s K%c=%d.%02d\n", (idx == MOTOR_M1_RB) ? "M1(R)" : "M2(L)",
		 t, (int)v, (int)(v*100)%100);
}
static int parse_idx(const char *s){ int i=atoi(s)-1; return (i>=0&&i<MOTOR_COUNT)?i:-1; }

// --- gimbal / steering ---
static void cmd_gimbal(const char *a1, const char *a2) {
	if (!strcmp(a1, "center")) {
		gimbal_center(GIMBAL_CENTER_MS);
		RTT_CON("Gimbal center.\n");
		return;
	}
	if (a1[0] == '\0' || a2[0] == '\0') {
		RTT_CON("usage: gimbal <pan> <tilt> | gimbal center\n");
		return;
	}
	float pan = (float)atof(a1);
	float tilt = (float)atof(a2);
	gimbal_set_angle(pan, tilt, GIMBAL_CENTER_MS);
	RTT_CON("Gimbal pan=%d.%d tilt=%d.%d\n",
		(int)pan, (int)(fabsf(pan) * 10) % 10,
		(int)tilt, (int)(fabsf(tilt) * 10) % 10);
}
static void cmd_steer(const char *a1) {
	if (a1[0] == '\0') {
		RTT_CON("usage: steer <deg>\n");
		return;
	}
	float deg = (float)atof(a1);
	ackermann_set_steer(deg * 0.0174532925f);
	RTT_CON("Steer %d.%d deg\n",
		(int)deg, (int)(fabsf(deg) * 10) % 10);
}

static void cmd_pid_arg(char t, const char *idx_s, const char *val_s)
{
	if (idx_s[0] == '\0' || val_s[0] == '\0') {
		RTT_CON("usage: kp/ki/kd/kf <N|all> <val>\n");
		return;
	}
	float v = (float)atof(val_s);
	if (strcmp(idx_s, "all") == 0) {
		for (int j = 0; j < MOTOR_COUNT; j++)
			cmd_pid(j, t, v);
		return;
	}
	int i = parse_idx(idx_s);
	if (i < 0) {
		RTT_CON("bad motor index '%s' (use 1..%d or all)\n",
			idx_s, MOTOR_COUNT);
		return;
	}
	cmd_pid(i, t, v);
}

static void process_command(const char *line)
{
	while (*line==' '||*line=='\t') line++;
	if (*line=='\0') return;
	char cmd[16] = {0}, a1[16] = {0}, a2[16] = {0};
	int n = sscanf(line, "%15s%15s%15s", cmd, a1, a2);
	if (n < 1) return;

	if (!strcmp(cmd,"help")) cmd_help();
	else if (!strcmp(cmd,"can")) cmd_can();
	else if (!strcmp(cmd,"status")) cmd_status();
	else if (!strcmp(cmd,"imu")) cmd_imu();
	else if (!strcmp(cmd,"view")) cmd_view(a1);
	else if (!strcmp(cmd,"gimbal")) {
		if (!strcmp(a1,"center")) cmd_gimbal(a1, a2);
		else if (n < 3) RTT_CON("usage: gimbal <pan> <tilt> | gimbal center\n");
		else cmd_gimbal(a1, a2);
	}
	else if (!strcmp(cmd,"steer")) cmd_steer(a1);
	else if (!strcmp(cmd,"s")) cmd_stop();
	else if (!strcmp(cmd,"all")) {
		if (a1[0] == '\0') RTT_CON("usage: all <speed>\n");
		else cmd_all((int16_t)atoi(a1));
	}
	else if (cmd[0]=='m' && cmd[1]>='1' && cmd[2]=='\0' &&
		 cmd[1] < (char)('1' + MOTOR_COUNT)) {
		int i = parse_idx(&cmd[1]);
		if (a1[0] == '\0') RTT_CON("usage: m1/m2 <speed>\n");
		else if (i >= 0) cmd_motor(i, (int16_t)atoi(a1));
	}
	else if (!strcmp(cmd,"kp")) cmd_pid_arg('p', a1, a2);
	else if (!strcmp(cmd,"ki")) cmd_pid_arg('i', a1, a2);
	else if (!strcmp(cmd,"kd")) cmd_pid_arg('d', a1, a2);
	else if (!strcmp(cmd,"kf")) cmd_pid_arg('f', a1, a2);
	else RTT_CON("?: %s (type 'help')\n", cmd);
}

void rtt_console_poll(void)
{
	static char buf[CMD_BUF_SIZE];
	static int pos=0;
	while (SEGGER_RTT_HasKey()) {
		int c=SEGGER_RTT_GetKey();
		if (c<0) break;
		if (c=='\r'||c=='\n') { if(pos>0){buf[pos]='\0';process_command(buf);pos=0;} }
		else if (c=='\b'||c==0x7f) { if(pos>0)pos--; }
		else if (pos<CMD_BUF_SIZE-1) { buf[pos++]=(char)c; SEGGER_RTT_Write(RTT_CH_TERMINAL,&c,1); }
	}
}

// --- scopes (10ms) ---
static void scope_motor(void) {
	MotorScope d;
	Motor r, l;
	motor_control_copy_state(MOTOR_M1_RB, &r);
	motor_control_copy_state(MOTOR_M2_LB, &l);
	d.m1_act=r.actual_speed; d.m1_tgt=r.target_speed;
	d.m2_act=l.actual_speed; d.m2_tgt=l.target_speed;
	d.m3_act=0; d.m3_tgt=0;
	d.m4_act=0; d.m4_tgt=0;
	SEGGER_RTT_Write(RTT_CH_SCOPE_MTR,&d,sizeof(d));
}
static void scope_imu(void) {
	ImuScope d;
	ImuData snapshot;
	imu_copy_snapshot(&snapshot);
	d.ax=(int16_t)((float)snapshot.accel[0] / 8192.0f * 9.80665f * 100);
	d.ay=(int16_t)((float)snapshot.accel[1] / 8192.0f * 9.80665f * 100);
	d.az=(int16_t)((float)snapshot.accel[2] / 8192.0f * 9.80665f * 100);
	d.gx=(int16_t)((float)snapshot.gyro[0]  / 65.536f * 10);
	d.gy=(int16_t)((float)snapshot.gyro[1]  / 65.536f * 10);
	d.gz=(int16_t)((float)snapshot.gyro[2]  / 65.536f * 10);
	d.mx=0;
	d.my=0;
	SEGGER_RTT_Write(RTT_CH_SCOPE_IMU,&d,sizeof(d));
}
void rtt_scope_output(void)
{
	static uint32_t last_ms=0;
	uint32_t now=HAL_GetTick();
	if (now-last_ms<SCOPE_PERIOD_MS) return;
	last_ms=now;
	scope_motor();
	scope_imu();
}

// --- telemetry (500ms) ---
#define TELEM_PERIOD_MS 500

static void telem_motor(void) {
	Motor r, l;
	motor_control_copy_state(MOTOR_M1_RB, &r);
	motor_control_copy_state(MOTOR_M2_LB, &l);
	RTT_CON(
		"M1(R):%4d/%4d pwm=%-4ld | M2(L):%4d/%4d pwm=%-4ld\r\n",
		r.actual_speed,r.target_speed,r.pwm_output,
		l.actual_speed,l.target_speed,l.pwm_output);
}
static void telem_imu(void) {
	ImuData snapshot;
	imu_copy_snapshot(&snapshot);
	int ax=(int)((float)snapshot.accel[0]/8192.0f*9.80665f*100),ay=(int)((float)snapshot.accel[1]/8192.0f*9.80665f*100),az=(int)((float)snapshot.accel[2]/8192.0f*9.80665f*100);
	int gx=(int)((float)snapshot.gyro[0]/65.536f*100),gy=(int)((float)snapshot.gyro[1]/65.536f*100),gz=(int)((float)snapshot.gyro[2]/65.536f*100);
	RTT_CON(
		"IMU A:%4d.%02d %4d.%02d %4d.%02d"
		" G:%4d.%02d %4d.%02d %4d.%02d\r\n",
		ax/100,(ax<0?-ax:ax)%100, ay/100,(ay<0?-ay:ay)%100, az/100,(az<0?-az:az)%100,
		gx/100,(gx<0?-gx:gx)%100, gy/100,(gy<0?-gy:gy)%100, gz/100,(gz<0?-gz:gz)%100);
}

void rtt_telemetry_output(void)
{
	static uint32_t last_ms=0;
	uint32_t now=HAL_GetTick();
	if (now-last_ms<TELEM_PERIOD_MS) return;
	last_ms=now;
	switch(g_view){
	case VIEW_OFF:  break;
	case VIEW_IMU:  telem_imu(); break;
	case VIEW_ALL:  telem_motor(); telem_imu(); break;
	case VIEW_MOTOR:
	default:        telem_motor(); break;
	}
}
