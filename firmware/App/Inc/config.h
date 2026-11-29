#ifndef CONFIG_H
#define CONFIG_H

#define LED_BLINK_MS 500U // LED blink period [ms]

#define UART_RX_BUF_SIZE 128U // uart isr buffer size, must be power of 2

// CAN (classic 1 Mbit/s for now; node ID goes to Flash params later)
#define CAN_NODE_ID        1U     // 1..31, commands to this node use this ID
#define CAN_BROADCAST_ID   0x000U // all nodes listen (e.g. emergency stop)
#define CAN_REPLY_ID_BASE  0x100U // replies: 0x100 + node ID
#define CAN_HEARTBEAT_ID_BASE 0x700U // heartbeat: 0x700 + node ID
#define CAN_HEARTBEAT_MS   100U
#define CAN_RX_BUF_SIZE    8U     // frames, must be power of 2

#define CLI_LINE_MAX 64U // incl. terminating '\0'
#define CLI_MAX_ARGS 8U // max number of words in a command line

#define ADC_VREF      3.3f // reference voltage of the ADC [V] ( to measure )
#define ADC_MAX_COUNT 4095U // 12-bit ADC, 0..4095

#define CSA_GAIN     40.0f  // [V/V] must match CSA_GAIN in DRV_CFG_CSA
#define SHUNT_OHM    0.001f // [Ohm] phase shunt resistor
#define AMPS_PER_LSB (ADC_VREF / (float)ADC_MAX_COUNT / (CSA_GAIN * SHUNT_OHM)) // ~0.0201 A

#define ADC_CUR_OFFSET_NOMINAL 2048.0f // zero current = VREF/2 (VREF_DIV = 1)
#define ADC_CUR_OFFSET_TOL     150.0f  // [LSB] ~3 A; farther from nominal = CSA off or current flowing
#define ADC_CAL_SAMPLES        1024U   // 51 ms at 20 kHz
#define ADC_CAL_TIMEOUT_MS     100U    // must stay below WDG_TIMEOUT_MS (loop is blocked)
#define ADC_STAT_SAMPLES       1024U   // 'cur stat': 51 ms at 20 kHz, same timeout as calibration

#define VBUS_R_TOP 100000.0f // voltage divider top resistor [Ohm]
#define VBUS_R_BOT 4700.0f // voltage divider bottom resistor [Ohm]

#define NTC_R_PULLUP 10000.0f // pullup resistor for NTC voltage divider [Ohm]
#define NTC_R25      10000.0f // NTC resistance at 25C [Ohm]
#define NTC_BETA     3950.0f // NTC beta value [K] (from datasheet, 25C..85C)
#define NTC_T25_K    298.15f // 25C in Kelvin [K]
#define NTC_RAW_MIN  20U   // below: NTC shorted
#define NTC_RAW_MAX  4075U // above: NTC open

#define PROT_VBUS_MIN       15.0f  // [V] below: undervoltage (6S LiPo empty = 18 V, brief 7)
#define PROT_VBUS_MAX       28.0f  // [V] above: overvoltage, e.g. regen braking (6S full = 25.2 V, TVS 28 V)
#define PROT_TEMP_MAX       100.0f // [C] NTC near MOSFETs, above: shutdown (brief 7)
#define PROT_LIMIT_DEBOUNCE_MS 2U  // limit must be violated this long before trip (filters single noisy ADC samples)

#define WDG_LSI_HZ     32000U // IWDG clock, LSI nominal (DS12589: about +-8 %)
#define WDG_TIMEOUT_MS 200U   // brief: 10..50 ms; 200 ms while printf blocks the loop (UART TX without DMA)

#define BENCH_RUNS 100U // cli bench: calls per measured function, angles spread over one turn

#define BENCH_ERR_STEP 16U // cli bench: angle step [counts] when comparing cordic with sinf/cosf

#define CORDIC_PRECISION 6U // CORDIC cycles per sin/cos, 4 iterations each (RM0440 Table 118, p. 471)

#define ENC_POWER_UP_MS     2U  // MT6701 TPwrUp <= 1 ms after power on (datasheet p. 6); HAL tick +-1 ms
#define ENC_CS_SETUP_CYCLES 20U // MT6701 TL >= 100 ns (CS low -> first clock edge) = 17 cycles at 170 MHz
#define ENC_CS_HOLD_CYCLES  20U // MT6701 TH >= 0.5 clock period = 94 ns at 5.3 MHz = 16 cycles

#define ENC_SCOPE_PERIOD_MS 1U // "enc scope": one read per ms, steady picture on an oscilloscope
#define ENC_BAD_TRIP 3U // bad frames in a row -> trip; 1 frame = 50 us = ~13 deg el at 2200 rpm

#define ENC_BITS 14U // MT6701 SSI angle resolution (brief 1), counts per mechanical turn = 2^ENC_BITS

#define PWM_ARR 4250U // TIM1 period, must match CubeMX; f_pwm = 170 MHz / (2 * PWM_ARR) = 20 kHz
#define TIM1_CLK_HZ 170000000.0f
#define CTRL_TS_S   (2.0f * (float)PWM_ARR / TIM1_CLK_HZ) // control period = 1 PWM period = 50 us

// Motor LA8308 90 Kv (36N40P). Offset and direction come from 'calib' (RAM, until stored in Flash)
#define MOTOR_POLE_PAIRS 20U    // 40 poles: datasheet and calib 2026-11-21
#define MOTOR_R_PHASE    0.092f // [Ohm] per phase, two-point vd 400/500 mV 2026-11-21; datasheet 0.186 = phase to phase
#define MOTOR_L_PHASE    37e-6f // [H] per phase (d axis), decay test at 350 mV / 2.8 A, tau 390..410 us 2026-11-21
#define MOTOR_FLUX_WB    2.76e-3f // [Wb] magnet flux linkage, back-EMF |v| at 166 rpm, 1 V limit 2026-11-21; Kv 90 gives 3.07e-3
#define MOTOR_KT         (1.5f * (float)MOTOR_POLE_PAIRS * MOTOR_FLUX_WB) // [Nm/A] motor shaft, before the gearbox: 0.083

// Current loop: PI cancels the motor's L/R pole, what is left reacts like 1st order with 1/(2 pi CUR_BW_HZ)
#define CUR_BW_HZ   1000.0f // ~f_isr / 20: faster fights the 1.5-period delay and rings
#define CUR_KP      (MOTOR_L_PHASE * 6.2831853f * CUR_BW_HZ) // [V/A]       0.23
#define CUR_KI      (MOTOR_R_PHASE * 6.2831853f * CUR_BW_HZ) // [V/(A*s)]   578
#define CUR_V_LIMIT 1.0f  // [V] loop output cap for first tests: a wrong sign stays slow enough for CUR_TRIP_A
#define CUR_FILT_SHIFT 6U // display filter of id/iq/vd/vq: 1/64 per ISR = ~3 ms
#define CUR_MAX_MOD 0.95f // keep low-side FETs on long enough for the current sample
#define CUR_REF_MAX 1.0f  // [A] |id_ref|, |iq_ref| limit for first tests
#define PLL_BW_HZ   200.0f // speed PLL: lag ~4/(2 pi bw) = 3 ms to 90 %, quantization ripple ~0.03 rad/s (PC test)

// MIT position mode (motor shaft, no gearbox); torque limit = CUR_REF_MAX * MOTOR_KT
#define MIT_KP_MAX      1.0f   // [Nm/rad]
#define MIT_KD_MAX      0.02f  // [Nm*s/rad] 0.02 * 17 rad/s = 0.34 Nm: far above the limit already
#define MIT_POS_MAX_RAD 12.57f // [rad] = 2 turns each way from the start position
#define MIT_VEL_MAX_RAD_S 15.0f // [rad/s] below the ~17 rad/s the 1 V loop limit allows

// I2t winding protection. DESK TEST values now (CUR_REF_MAX 1 A); target, to be measured in stage 14:
// i_cont 15 A, limit (40^2 - 15^2) * 2 s = 2750 A^2 s. ASSUMPTIONS, not datasheet: Eaglepower LA8308 lists only 22 A
// continuous, rated with propeller airflow, which a robot joint does not have
#define I2T_CONT_A       0.5f  // [A] |i| the winding can carry forever
#define I2T_LIMIT_A2S    2.25f // [A^2 s] bathtub size: (1^2 - 0.5^2) * 3 s = 1 A for 3 s from cold
#define I2T_DERATE_START 0.9f  // fill where the current limit starts to fall
#define I2T_HOLD_FRAC    0.9f  // at full: limit = 0.9 * I2T_CONT_A, so noise cannot creep the fill up
#define I2T_TRIP_FILL    1.2f  // fill that latches a trip: current did not follow the limit (bug, voltage mode)

// Inertia test: iq = INERTIA_IQ_A from standstill, then iq = 0 (coast); J = tau / (a_up - a_coast), friction cancels
#define INERTIA_IQ_A       1.0f // [A]
#define INERTIA_UP_SAMPLES 1200U // 60 ms of torque: long enough to reach the 1 V limit
#define INERTIA_ALL_SAMPLES 4000U // 200 ms total, the rest is coasting
#define INERTIA_DECIM      20U  // record every 20 ISR = 1 ms
#define INERTIA_LEN        (INERTIA_ALL_SAMPLES / INERTIA_DECIM) // 200 rows
#define INERTIA_TIMEOUT_MS 400U

// Software overcurrent trip (DRV VDS OCP catches fast shorts, this catches a runaway loop)
#define CUR_TRIP_A       5.0f // [A] any phase; above noise spikes (~1.7 A), far below ADC limit (~41 A)
#define CUR_TRIP_SAMPLES 2U   // in a row: one noise spike must not trip

// Voltage mode (calibration): the supply limit does NOT limit phase current
#define CAL_VD_MAX 0.35f // [V] ~3 A at R = 0.092 Ohm (0.5 V gave 4.5 A, too close to CUR_TRIP_A)
#define CAL_VD_DEFAULT_MV 200 // [mV] calib start without an argument
#define SPIN_MAX_DEG_S 3600   // [deg el/s] open loop spin limit: 10 el turns/s = 30 rpm motor, back-EMF ~0.33 V < CAL_VD_MAX
#define CAL_ALIGN_MS 500U // [ms] hold theta = 0 until the rotor stops swinging
#define CAL_TURNS    21U   // electrical turns per direction: 1 lead-in + 20 measured = 1 mech turn at 20 pole pairs, cogging lag cancels
#define CAL_TURN_MS  1000U // [ms] per electrical turn: too fast = rotor slips poles, too slow = heat
#define CAL_POLES_MIN 1U
#define CAL_POLES_MAX 40U
#define CAL_POLES_TOL 0.1f // |measured - nearest integer| allowed
#define CAL_CURVE_BITS 6U // 2^6 = 64 bins per mechanical turn for the encoder error curve
// Inductance: hold vd at 0 deg, then 0 V (50 % duty, NOT MOE = 0: the diodes would dump the current into VBUS)
#define LM_HOLD_SAMPLES 64U  // 3.2 ms of vd before each decay: > 5 tau, current settled
#define LM_PRE_SAMPLES  16U  // recorded before the step: starting current
#define LM_LEN          64U  // recorded samples per decay (pre + 2.4 ms after; dead time ends the decay at ~2 tau)
#define LM_REPS         64U  // decays averaged: noise 85 mA / 8 = ~11 mA, PC test +-5 % on tau
#define LM_FIT_HI       0.9f // fit from 90 % of the start current...
#define LM_FIT_LO       0.15f // ...down to 15 %, split into three equal windows
#define LM_FIT_MIN_W    2U   // [samples] per window, fewer = decay too fast to measure
#define LM_MIN_A        1.0f // [A] starting current needed for a usable decay
#define LM_TIMEOUT_MS   600U // CLI waits at most this (test ~360 ms, watchdog fed while waiting)
#define CAL_OFFSET_TOL_DEG 20U // [deg el] max forward/backward offset difference
// Current loop step test: PI at theta = 0 (no encoder), id_ref low -> high, id and vd recorded and averaged
#define STEP_HOLD_SAMPLES 64U  // 3.2 ms at the low ref before each step: > 10 tau of the loop
#define STEP_PRE_SAMPLES  16U  // recorded before the step
#define STEP_LEN          64U  // recorded samples per step (pre + 2.4 ms after)
#define STEP_REPS         64U  // steps averaged: noise / 8
#define STEP_TAIL         16U  // last samples averaged as the final value
#define STEP_MIN_A        0.1f // [A] smallest measured step that gives a usable t63
#define STEP_TIMEOUT_MS   600U // test ~410 ms

// Calibration in Flash: last 2 KB page; linker script FLASH LENGTH = 126K keeps code out of it
#define PARAMS_FLASH_PAGE 63U
#define PARAMS_FLASH_ADDR (0x08000000UL + PARAMS_FLASH_PAGE * 2048UL) // 0x0801F800

#define DRV_T_READY_MS     2U  // t_READY = 1 ms max (SLVSDJ3 7.6); HAL_Delay(n) waits n..n+1 ms
#define DRV_CS_EDGE_CYCLES 10U // t_SU_nSCS / t_H_nSCS >= 50 ns = 9 cycles at 170 MHz
#define DRV_CS_GAP_CYCLES  70U // t_HI_nSCS >= 400 ns = 68 cycles at 170 MHz
#define SPI_BUS_TIMEOUT    1000U // busy-wait loops for one SPI frame or for the bus to go idle

// DRV8323 configuration written by drv_configure(), fields verified in SLVSDJ3 Tables 8-15..8-19
// reset defaults: 0x02 = 0x000, 0x03 = 0x3FF, 0x04 = 0x7FF, 0x05 = 0x159, 0x06 = 0x283
#define DRV_CFG_DRIVER  0x000U // PWM_MODE = 00: 6x PWM, all protections on
#define DRV_CFG_GATE_HS 0x3BBU // LOCK = 011 unlocked, IDRIVEP_HS = 440 mA, IDRIVEN_HS = 880 mA
#define DRV_CFG_GATE_LS 0x7BBU // CBC = 1, TDRIVE = 4 us, IDRIVEP_LS = 440 mA, IDRIVEN_LS = 880 mA
#define DRV_CFG_OCP     0x115U // TRETRY = 4 ms (unused), DEAD_TIME = 100 ns, OCP_MODE = latched (FAULT bits kept until CLR_FLT or sleep), OCP_DEG = 4 us, VDS_LVL = 0.45 V (~250 A at 1.8 mOhm)
#define DRV_CFG_CSA     0x2C0U // VREF_DIV = 1 (zero current = VREF/2), CSA_GAIN = 40 V/V, SEN_LVL = 0.25 V

#endif // CONFIG_H
