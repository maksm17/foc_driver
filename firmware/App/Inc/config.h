#ifndef CONFIG_H
#define CONFIG_H

#define LED_BLINK_MS 500U // LED blink period [ms]

#define UART_RX_BUF_SIZE 128U // uart isr buffer size, must be power of 2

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

// Motor: placeholders until calibration (stage 8)
#define MOTOR_POLE_PAIRS 20U   // LA8308, to confirm
#define MOTOR_EL_OFFSET  0U    // [counts] encoder angle where d axis = phase A
#define MOTOR_DIR        1     // +1 or -1: encoder counts with or against the motor

// Current loop: 0 = no voltage at all; set from measured R, L (stage 8-9)
#define CUR_KP      0.0f  // [V/A]
#define CUR_KI      0.0f  // [V/(A*s)]
#define CUR_MAX_MOD 0.95f // keep low-side FETs on long enough for the current sample
#define CUR_REF_MAX 1.0f  // [A] |id_ref|, |iq_ref| limit for first tests

// Software overcurrent trip (DRV VDS OCP catches fast shorts, this catches a runaway loop)
#define CUR_TRIP_A       5.0f // [A] any phase; above noise spikes (~1.7 A), far below ADC limit (~41 A)
#define CUR_TRIP_SAMPLES 2U   // in a row: one noise spike must not trip

// Voltage mode (calibration): the supply limit does NOT limit phase current (1 A at 24 V = ~11 A in 0.2 Ohm)
#define CAL_VD_MAX 0.5f // [V] ~2.5 A at R = 0.2 Ohm; start tests at 0.1..0.2 V
#define CAL_VD_DEFAULT_MV 200 // [mV] calib start without an argument
#define SPIN_MAX_DEG_S 3600   // [deg el/s] open loop spin limit: 10 el turns/s = 30 rpm motor, back-EMF ~0.33 V < CAL_VD_MAX
#define CAL_ALIGN_MS 500U // [ms] hold theta = 0 until the rotor stops swinging
#define CAL_TURNS    5U    // electrical turns per direction
#define CAL_TURN_MS  1000U // [ms] per electrical turn: too fast = rotor slips poles, too slow = heat
#define CAL_POLES_MIN 1U
#define CAL_POLES_MAX 40U
#define CAL_POLES_TOL 0.1f // |measured - nearest integer| allowed
#define CAL_OFFSET_TOL_DEG 20U // [deg el] max forward/backward offset difference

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
