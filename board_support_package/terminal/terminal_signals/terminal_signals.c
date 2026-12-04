/**
 ******************************************************************************
 * @file    terminal_signals.c
 * @brief   DSPA (eAssist) Terminal Telemetry Signals Tree for PSPM System.
 *          Read-only telemetry + RDC PLL config subtree with Apply&Save +
 *          DAC debug waveform generator subtree (sDBG) + resolver telemetry
 *          BIST control subtree (sRBIST).
 *          Target MCU: STM32F411 (FreeRTOS CMSIS-OS v2).
 *          All comments in ASCII English.
 ******************************************************************************
 */

#include "dspa.h"
#include "dspa_defs.h"
#include "dspa_sigdefs.h"
#include "terminal_signals.h"
#include "fpga_control.h"
#include "ic.h"
#include "app_tasks.h"
#include <stddef.h>
#include <string.h>
#include <math.h>



/* Telemetry tree hierarchy node pointers */
static char *sDEV   = "";
static char *sFPGA  = "";
static char *sBC    = "";
static char *sBCTX  = "";
static char *sBCRX  = "";
static char *sCFG   = "";
static char *sANALOG = "";
static char *sRDC   = "";
static char *sADC   = "";
static char *sDACOUT = "";
static char *sBMP   = "";
static char *sDEBUG = "";
static char *sDBG   = "";
static char *sRBIST = "";
static char *sTP    = "";

/* FPGA testpoint mux selectors: each TP (5..8) has its own 32-slot table in
   pspm_main.v (tp5_signals..tp8_signals), full map in the FPGA README.
   TP5..TP7 are mirrors of REG_S_DEBUG_TP_MUX, pushed together on any edit;
   TP8 is REG_S_DEBUG_TP_MUX2, pushed alone. Slot 0 = off; on TP8 slot 0
   also restores the 1 kHz reference (FPGA reset value = 0). */
static uint8_t eAssist_tp5_sig = 0U;
static uint8_t eAssist_tp6_sig = 0U;
static uint8_t eAssist_tp7_sig = 0U;
static uint8_t eAssist_tp8_sig = 0U;

/* Command Selector for RDC PLL Config Apply (1=Validate+Save Flash+RDC_Init, self-clearing) */
static uint8_t eAssist_rdc_apply_cmd = 0;

/* FPGA BIST mirror: MISC bit[5] shadow (1 = internal 400 Hz generator drives
   the comparator inputs instead of the physical UON12/UON23 pins).
   Written through to the FPGA in signal_change_handler(). */
static bool eAssist_fpga_bist_en = false;

/* ========================================================================= */
/*  RESOLVER TELEMETRY BIST (FPGA resolver_bist module, MISC bit[6])          */
/*  Model setpoints kept in engineering units; the terminal converts them to */
/*  FPGA raw words (0.1 deg/s int16, BAM16 int16) on every accepted write.   */
/* ========================================================================= */
typedef struct {
    uint8_t mode;       /* FPGA_ResBist_Mode_t: 0 HOLD, 1 CONST, 2 TRI, 3 SLIP */
    float   speed_dps;  /* Sweep speed [deg/s], signed (FPGA: units of 0.1 deg/s) */
    float   amp_deg;    /* HOLD offset / TRIANGLE limit [deg] (FPGA: BAM16)      */
} resbist_cfg_t;

/* Static initializer = known-valid baseline for the rollback shadow below */
static resbist_cfg_t g_resbist_cfg = {
    .mode      = 0U,          /* FPGA_RESBIST_HOLD  */
    .speed_dps = 0.0f,
    .amp_deg   = 0.0f,
};

/* Enable mirror: DMA words 0..8 replaced by the FPGA synthetic frame */
static bool eAssist_resbist_en = false;

/* Readback of the live FPGA model angle (updated in the periodic refresh) */
static uint16_t resbist_fpga_angle_bam = 0U;
static float    resbist_fpga_angle_deg = 0.0f;

/* Engineering unit <-> FPGA raw converters (BAM16: 0x10000 = 360 deg) */
#define RESBIST_DEG_TO_BAM16(deg)  ((int16_t)lroundf((deg) * (65536.0f / 360.0f)))
#define RESBIST_DPS_TO_RAW(dps)    ((int16_t)lroundf((dps) * 10.0f))
#define RESBIST_BAM16_TO_DEG(bam)  ((float)(bam) * (360.0f / 65536.0f))

/* Formatted DMS angle strings (Degrees, Minutes, Seconds) */
static char str_roll_dms[64]  = " 0° 00' 00\"";
static char str_pitch_dms[64] = " 0° 00' 00\"";

/* ------------------------------------------------------------------------- */
/*  BC LINK raw packet display: last transmitted / received 32-byte frames   */
/*  as one continuous 64-digit hex string each (DSPA has no array signals)   */
/* ------------------------------------------------------------------------- */
static char     str_uart_tx[65] = "";    /* UART TX frame, 64 hex digits     */
static char     str_uart_rx[65] = "";    /* UART RX frame, 64 hex digits     */

static void bc_packet_to_hex(const volatile uint8_t *src, char *out) {
    uint8_t local[32];
    memcpy(local, (const void *)src, sizeof(local));
    for (uint8_t i = 0U; i < 32U; i++) {
        snprintf(&out[i * 2U], 3U, "%02X", local[i]);
    }
    out[64] = '\0';
}

/* ========================================================================= */
/*  HELPER: BAM16 TO DMS STRING CONVERSION (Zero-Jump Formatting)            */
/* ========================================================================= */
static void int16_to_dms(int16_t bam_val, char *out_buf, size_t buf_size) {
    float deg = BAM16_TO_DEG(bam_val);
    bool is_neg = (deg < 0.0f);
    if (is_neg) deg = -deg;

    // Round to nearest integer second (+0.5)
    int32_t total_sec = (int32_t)(deg * 3600.0f + 0.5f);

    int32_t d = total_sec / 3600;
    int32_t rem_sec = total_sec % 3600;
    int32_t m = rem_sec / 60;
    int32_t s = rem_sec % 60;

    // Constant 11-char width eliminates visual jitter around 0
    snprintf(out_buf, buf_size, "%s%ld° %02ld' %02ld\"",
             is_neg ? "-" : " ", (long)d, (long)m, (long)s);
}

void terminal_update_dynamic_strings(void) {
    int16_to_dms(g_rdc_telemetry.roll_angle_bf, str_roll_dms, sizeof(str_roll_dms));
    int16_to_dms(g_rdc_telemetry.pitch_angle_bf, str_pitch_dms, sizeof(str_pitch_dms));

    /* Resolver BIST: FPGA model angle poll for on-screen cross-check against
       the PLL result (only while the substitution is enabled; a failed read
       keeps the last value, no terminal spam). */
    if (eAssist_resbist_en) {
        if (FPGA_Debug_ResBist_GetAngle(&hfpga_bridge, &resbist_fpga_angle_bam, 100) == FPGA_OK) {
            resbist_fpga_angle_deg = RESBIST_BAM16_TO_DEG(resbist_fpga_angle_bam);
        }
    }

    /* BC LINK raw frames: refresh the hex strings and the RX verdict flag */
    if (uart_tx_last_valid) {
        bc_packet_to_hex(uart_tx_last, str_uart_tx);
    }
    bc_packet_to_hex(uart_rx_last, str_uart_rx);
}

/* ========================================================================= */
/*  DSPA TELEMETRY TREE DEFINITION (PSPM COMBAT)                             */
/* ========================================================================= */

SIGNALS_BEGIN(DSPA_SIGNALS_NAME)
	_STRING_R_  ("Primary Signal Processing Module(PSPM)-COMBAT-", sDEV, NULL),

/* ===================== ROOT: BOARD HEALTH (as in MSB) =================== */
		_U64_R_  ("Serial number",          dev_cfg.item.serial,  &sDEV),
		_U32_R_  ("Test hardware (0=OK)",   test_hardware_result, &sDEV),
		_FLOAT_R_("CPU temperature [°C]",    cpu_temperature,     &sDEV),
		_FLOAT_R_("ADC VDDA [V]",           real_vref,            &sDEV),
		_FLOAT_R_("Temp sensor [V]",        adc_voltage,          &sDEV),

/* =============================== [ FPGA ] =============================== */
		_STRING_R_ ("FPGA", sFPGA, &sDEV),
			_U16_R_  ("FPGA status word",       g_fpga_status_word,    &sFPGA),
			_U32_R_  ("FPGA Ref periods (400 Hz)", g_fpga_frame_count, &sFPGA),
			_U32_R_  ("FPGA 100 Hz heartbeat",  g_fpga_tick_100hz_count, &sFPGA),
			_U32_R_  ("FPGA ADC watchdog events",  g_fpga_st_evt[IC_ST_EVT_ADC_ERR], &sFPGA),
			_U32_R_  ("FPGA Resolvers watchdog events",    g_fpga_st_evt[IC_ST_EVT_RES_ERR], &sFPGA),
			_U32_R_  ("FPGA Resolvers overrun events",     g_fpga_st_evt[IC_ST_EVT_RES_OVR], &sFPGA),
			_U32_R_  ("FPGA Comparators 1-2 freq err evt", g_fpga_st_evt[IC_ST_EVT_ERR_12],  &sFPGA),
			_U32_R_  ("FPGA Comparators 2-3 freq err evt", g_fpga_st_evt[IC_ST_EVT_ERR_23],  &sFPGA),

/* ========================= [ HOST LINK (BC<->PSPM) ] ===================== */
		_STRING_R_ ("HOST LINK (BC<->PSPM)", sBC, &sDEV),
			_U32_R_  ("Host TX packets",        host_stats.tx_count,   &sBC),
			_U32_R_  ("Host RX packets",        host_stats.rx_count,   &sBC),
			_U32_R_  ("Host RX CRC errors",     host_stats.rx_crc_err, &sBC),
			_U32_R_  ("Host RX XOR errors",     host_stats.rx_xor_err, &sBC),
			_U32_R_  ("Host RX overrun bytes (lost)", host_stats.rx_drop, &sBC),
			_STRING_R_("HOST_UART_TX",          str_uart_tx,           &sBC),
			_STRING_R_("HOST_UART_RX",          str_uart_rx,           &sBC),

			_STRING_R_("TX (PSPM→BC)",         sBCTX,               &sBC),
				_INT16_R_ ("Err elev",            pspm_tx_last.err_el,    &sBCTX),
				_INT16_R_ ("Err elev x10",        pspm_tx_last.err_el_10, &sBCTX),
				_INT16_R_ ("Err azim",            pspm_tx_last.err_az,    &sBCTX),
				_INT16_R_ ("Err azim x10",        pspm_tx_last.err_az_10, &sBCTX),
				_INT16_R_ ("W elev",              pspm_tx_last.w_el,      &sBCTX),
				_INT16_R_ ("W azim",              pspm_tx_last.w_az,      &sBCTX),
				_INT16_R_ ("Gun pos",             pspm_tx_last.gun_pos,   &sBCTX),
				_INT16_R_ ("Roll",                pspm_tx_last.roll,      &sBCTX),
				_INT16_R_ ("Pitch",               pspm_tx_last.pitch,     &sBCTX),
				_INT16_R_ ("Tank speed",          pspm_tx_last.v_tank,    &sBCTX),
				_INT16_R_ ("Wind speed",          pspm_tx_last.v_wind,    &sBCTX),
				_INT16_R_ ("Cos fi",              pspm_tx_last.cos_fi,    &sBCTX),
				_U16_R_  ("Press p_a",           pspm_tx_last.p_a,       &sBCTX),
				_U8_R_   ("Status byte",         pspm_tx_last.status,    &sBCTX),
			_STRING_R_("RX (BC→PSPM)",         sBCRX,               &sBC),
				_INT16_R_ ("DAC1 DUVN AC",        bc_rx_last.asel_a,      &sBCRX),
				_INT16_R_ ("DAC2 DUVN DC",        bc_rx_last.asel_d,      &sBCRX),
				_INT16_R_ ("DAC3 DUGN AC",        bc_rx_last.asaz_a,      &sBCRX),
				_INT16_R_ ("DAC4 DUGN DC",        bc_rx_last.asaz_d,      &sBCRX),
				_INT16_R_ ("DAC5 Scale DUVN",     bc_rx_last.scale_asel,  &sBCRX),
				_INT16_R_ ("DAC6 Scale DPT",      bc_rx_last.scale_gps,   &sBCRX),
				_INT16_R_ ("DAC7 Adj0 alpha",     bc_rx_last.adj_0_alpha, &sBCRX),
				_INT16_R_ ("DAC8 Scale DUGN",     bc_rx_last.scale_asaz,  &sBCRX),
				_INT16_R_ ("DAC9 Scale DPL",      bc_rx_last.scale_hps,   &sBCRX),
				_INT16_R_ ("DAC10 Adj0 beta",     bc_rx_last.adj_0_beta,  &sBCRX),

/* ============================== [ CONFIG ] ============================== */
		_STRING_R_ ("CONFIG", sCFG, &sDEV),
			_BYTE_RW_  ("Apply & Save (1=Go)",      eAssist_rdc_apply_cmd,            &sCFG),
			_BOOL_RW_  ("RS-485 mux (0=DD4 1=DD5)", dev_cfg.item.uart_mux,            &sCFG),
			_FLOAT_RW_ ("RDC Carrier Freq [Hz]",    g_rdc_math_cfg.carrier_freq_hz,   &sCFG),
			_FLOAT_RW_ ("RDC Loop Bandwidth [Hz]",  g_rdc_math_cfg.loop_bandwidth_hz, &sCFG),
			_FLOAT_RW_ ("RDC Damping Ratio",        g_rdc_math_cfg.damping_ratio,     &sCFG),
			_FLOAT_RW_ ("RDC Max Speed [deg/s]",    g_rdc_math_cfg.max_speed_dps,     &sCFG),
			_BOOL_RW_  ("Add 180 deg Offset",       g_rdc_math_cfg.add_PI,            &sCFG),

/* ============================== [ ANALOG ] ============================== */
		_STRING_R_ ("ANALOG", sANALOG, &sDEV),
			/* --- ADC SUBSYSTEM (GUN DATA) --- */
			_STRING_R_ ("ADC", sADC, &sANALOG),
				_FLOAT_R_("Err Elevation [arcmin]",    g_fpga_adc_telemetry.phys.err_el_arcmin,    &sADC),
				_FLOAT_R_("Err Elevation x10 [arcmin]",g_fpga_adc_telemetry.phys.err_el_10_arcmin, &sADC),
				_FLOAT_R_("Err Azimuth [arcmin]",      g_fpga_adc_telemetry.phys.err_az_arcmin,    &sADC),
				_FLOAT_R_("Err Azimuth x10 [arcmin]",  g_fpga_adc_telemetry.phys.err_az_10_arcmin, &sADC),
				_FLOAT_R_("W Elevation [deg/s]",       g_fpga_adc_telemetry.phys.w_el_dps,         &sADC),
				_FLOAT_R_("W Azimuth [deg/s]",         g_fpga_adc_telemetry.phys.w_az_dps,         &sADC),
				_FLOAT_R_("Gun Position [deg]",          g_fpga_adc_telemetry.phys.gun_pos_deg,      &sADC),
				_FLOAT_R_("Tank Speed [m/s]",          g_fpga_adc_telemetry.phys.v_tank_mps,       &sADC),
				_FLOAT_R_("Crosswind Speed [m/s]",     g_fpga_adc_telemetry.phys.v_wind_mps,       &sADC),
				_FLOAT_R_("Turret Cosine (cos_fi)",    g_fpga_adc_telemetry.phys.cos_fi,           &sADC),
				_BOOL_R_ ("ADC Data valid",            g_fpga_adc_telemetry.is_valid,              &sADC),
			/* --- RESOLVER (RDC TYPE-II PLL) --- */
			_STRING_R_ ("RDC", sRDC, &sANALOG),
				_FLOAT_R_ ("Roll angle [deg]",         g_rdc_telemetry.roll_angle_deg,  &sRDC),
				_FLOAT_R_ ("Pitch angle [deg]",        g_rdc_telemetry.pitch_angle_deg, &sRDC),
				_FLOAT_R_ ("Roll speed [deg/s]",       g_rdc_telemetry.roll_speed_dps,  &sRDC),
				_FLOAT_R_ ("Pitch speed [deg/s]",      g_rdc_telemetry.pitch_speed_dps, &sRDC),
				_INT16_R_  ("Roll BAM16",             g_rdc_telemetry.roll_angle_bf,   &sRDC),
				_INT16_R_  ("Pitch BAM16",            g_rdc_telemetry.pitch_angle_bf,  &sRDC),
				_STRING_R_("Roll [DMS]",             str_roll_dms,                    &sRDC),
				_STRING_R_("Pitch [DMS]",            str_pitch_dms,                   &sRDC),
				_FLOAT_R_ ("Roll track error [rad]", g_rdc_telemetry.roll_error,      &sRDC),
				_FLOAT_R_ ("Pitch track error [rad]",g_rdc_telemetry.pitch_error,     &sRDC),
				_U16_R_   ("Sample count (400Hz)",   g_rdc_telemetry.samples_cnt,     &sRDC),
				_BOOL_R_  ("Carrier 400Hz valid",    g_rdc_telemetry.is_valid,        &sRDC),
			/* --- DAC OUTPUTS (last setpoints committed to the FPGA) --- */
			_STRING_R_ ("DAC", sDACOUT, &sANALOG),
				_INT16_R_ ("DAC1 DUVN AC",    g_dac_setpoints[0],  &sDACOUT),
				_INT16_R_ ("DAC2 DUVN DC",    g_dac_setpoints[1],  &sDACOUT),
				_INT16_R_ ("DAC3 DUGN AC",    g_dac_setpoints[2],  &sDACOUT),
				_INT16_R_ ("DAC4 DUGN DC",    g_dac_setpoints[3],  &sDACOUT),
				_INT16_R_ ("DAC5 Scale DUVN", g_dac_setpoints[4],  &sDACOUT),
				_INT16_R_ ("DAC6 Scale DPT",  g_dac_setpoints[5],  &sDACOUT),
				_INT16_R_ ("DAC7 Adj0 alpha", g_dac_setpoints[6],  &sDACOUT),
				_INT16_R_ ("DAC8 Scale DUGN", g_dac_setpoints[7],  &sDACOUT),
				_INT16_R_ ("DAC9 Scale DPL",  g_dac_setpoints[8],  &sDACOUT),
				_INT16_R_ ("DAC10 Adj0 beta", g_dac_setpoints[9],  &sDACOUT),
			/* --- BMP280 BAROMETRIC SENSOR --- */
			_STRING_R_ ("BMP280", sBMP, &sANALOG),
				_FLOAT_R_("Temperature [°C]",   g_bmp280_telemetry.temperature_c, &sBMP),
				_FLOAT_R_("Pressure [Pa]",      g_bmp280_telemetry.pressure_pa,   &sBMP),
				_FLOAT_R_("Pressure [mmHg]",    g_bmp280_telemetry.pressure_mmhg, &sBMP),
				_FLOAT_R_("Altitude [m]",       g_bmp280_telemetry.altitude_m,    &sBMP),
				_BOOL_R_ ("Data valid",         g_bmp280_telemetry.is_valid,      &sBMP),
				_BOOL_R_ ("Sensor present",     g_bmp280_present,                 &sBMP),

/* ======================== [ Debug and Diagnostics ] ====================== */
		_STRING_R_ ("Debug and Diagnostics", sDEBUG, &sDEV),
			/* --- RESOLVER TELEMETRY BIST (synthetic shaft angle source) --- */
			_STRING_R_ ("RESOLVER BIST", sRBIST, &sDEBUG),
				_BOOL_RW_  ("Own gen instead of UON (auto)", eAssist_fpga_bist_en,  &sRBIST),
				_BOOL_RW_  ("Replace resolver data by BIST (on/off)", eAssist_resbist_en, &sRBIST),
				_BYTE_RW_  ("Mode (0=fixed, 1=continuous, 2=triangle, 3=step-slip)", g_resbist_cfg.mode, &sRBIST),
				_FLOAT_RW_ ("Speed [deg/s] (for 1, 3)",   g_resbist_cfg.speed_dps,  &sRBIST),
				_FLOAT_RW_ ("Fixed angle (0) / triangle amplitude +/- (2) [deg]", g_resbist_cfg.amp_deg, &sRBIST),
				_U16_R_    ("FPGA model angle raw (65536 = 360 deg)", resbist_fpga_angle_bam, &sRBIST),
				_FLOAT_R_  ("FPGA model angle [deg]", resbist_fpga_angle_deg,   &sRBIST),
			_U32_R_  ("400Hz FreeRTOS task runs (CPU side)", pspm_task_counter, &sDEBUG),
			/* --- FPGA DIAGNOSTIC TESTPOINTS (physical TP5..TP8 on board) --- */
			_STRING_R_ ("Testpoints TP5..TP8", sTP, &sDEBUG),
_BYTE_RW_  ("TP5 signal index 0..31", eAssist_tp5_sig,       &sTP),
    _BYTE_RW_  ("TP6 signal index 0..31", eAssist_tp6_sig,       &sTP),
    _BYTE_RW_  ("TP7 signal index 0..31", eAssist_tp7_sig,       &sTP),
    _BYTE_RW_  ("TP8 signal index 0..31 (0=1kHz ref)", eAssist_tp8_sig, &sTP),
			/* --- DAC DEBUG WAVEFORM GENERATOR (1 ms task, see app_tasks.c) --- */
			_STRING_R_ ("DAC debug gen", sDBG, &sDEBUG),
				_BOOL_RW_  ("Mode (on/off)",        g_app_dbg_gen.mode,           &sDBG),
				_BYTE_RW_  ("Form (0=off 1=Sq 2=Sin 3=Saw 4=Tri 5=Const 6=Noise)", g_app_dbg_gen.gen.waveform, &sDBG),
				_FLOAT_RW_ ("Freq [Hz 0.01..30]",   g_app_dbg_gen.gen.freq_hz,    &sDBG),
				_FLOAT_RW_ ("Amplitude [0..32768]", g_app_dbg_gen.gen.amplitude,  &sDBG),
				_FLOAT_RW_ ("Bias [-32768..32768]", g_app_dbg_gen.gen.offset,     &sDBG),
				_BYTE_RW_  ("DAC ch [1..10]",       g_app_dbg_gen.dac_ch,         &sDBG),
				_FLOAT_R_  ("Last value [code]",    g_app_dbg_gen.gen.value,      &sDBG),
SIGNALS_END(DSPA_SIGNALS_NAME)

/* ========================================================================= */
/*  PUBLIC API IMPLEMENTATION                                                */
/* ========================================================================= */

int init_terminal_signals(void) {
	return SIG_INIT(DSPA_SIGNALS_NAME);
}

void signal_change_handler(void *s) {
	// RDC config parameter write guard: validate every edit against
	// RDC_ValidateConfig ranges and snap back the value if it is out of bounds.
	char *base  = (char *)&g_rdc_math_cfg;
	char *write = (char *)s;
	if (write >= base && write < base + (ptrdiff_t)sizeof(rdc_math_cfg_t)) {
		static rdc_math_cfg_t last_good = {0};
		static bool           seeded    = false;
		if (!seeded) {
			// Baseline = validated live config loaded at boot (post RDC_Init state)
			last_good = g_rdc_math_cfg;
			seeded    = true;
		}
		if (RDC_ValidateConfig(&g_rdc_math_cfg)) {
			last_good = g_rdc_math_cfg; // Accept: remember as rollback baseline
		} else {
			g_rdc_math_cfg = last_good; // Reject: restore previous valid values
		}
	}

	// RDC PLL Configuration Apply Controller (validate -> flash -> recalc Kp/Ki)
	if (s == &eAssist_rdc_apply_cmd) {
		if (eAssist_rdc_apply_cmd == 1) {
			// save_setting() validates via RDC_ValidateConfig before any flash write
			if (!save_setting()) {
				// Bad parameters: roll back live config to last known good image
				g_rdc_math_cfg = dev_cfg.item.rdc_cfg;
			}
		}
		eAssist_rdc_apply_cmd = 0; // Return command to NoOp
	}

	// FPGA BIST phase generator toggle (MISC bit[5], read-modify-write
	// inside FPGA_Debug_Set_BIST_Enable). Roll the mirror back on SPI
	// failure so the terminal always reflects the real FPGA state.
	if (s == &eAssist_fpga_bist_en) {
		if (FPGA_Debug_Set_BIST_Enable(&hfpga_bridge, eAssist_fpga_bist_en, 100) != FPGA_OK) {
			eAssist_fpga_bist_en = !eAssist_fpga_bist_en;
		}
	}

	// Testpoint mux: all three selectors share one FPGA register, so any
	// edit pushes the whole set. Out-of-range or SPI failure snaps the whole
	// group back to the last accepted values.
	if (s == &eAssist_tp5_sig || s == &eAssist_tp6_sig	|| s == &eAssist_tp7_sig) {
		static uint8_t tp5_ok = 0U, tp6_ok = 0U, tp7_ok = 0U; // FPGA reset value 0
		bool tp_valid = (eAssist_tp5_sig <= 31U && eAssist_tp6_sig <= 31U &&
		                 eAssist_tp7_sig <= 31U);
		if (tp_valid && FPGA_Debug_Set_TP_Mux(&hfpga_bridge, eAssist_tp5_sig, eAssist_tp6_sig, eAssist_tp7_sig, 100) == FPGA_OK) {
			tp5_ok = eAssist_tp5_sig;
			tp6_ok = eAssist_tp6_sig;
			tp7_ok = eAssist_tp7_sig;
		} else {
			eAssist_tp5_sig = tp5_ok;
			eAssist_tp6_sig = tp6_ok;
			eAssist_tp7_sig = tp7_ok;
		}
	}

	// TP8 lives in its own FPGA register (TP_MUX2), so it is pushed alone.
	// Slot 0 means "mux off: 1 kHz reference" and is a legal value.
	if (s == &eAssist_tp8_sig) {
		static uint8_t tp8_ok = 0U; // FPGA reset value 0 (1 kHz reference)
		if (eAssist_tp8_sig <= 31U &&
		    FPGA_Debug_Set_TP8_Mux(&hfpga_bridge, eAssist_tp8_sig, 100) == FPGA_OK) {
			tp8_ok = eAssist_tp8_sig;
		} else {
			eAssist_tp8_sig = tp8_ok;
		}
	}

	// RS-485 transceiver routing: the terminal write is only persisted here
	// (false = DD4, true = DD5). The value is applied to FPGA MISC bit 3 at
	// boot ONLY (init_hardware step 9a) - no dynamic switching at runtime.
	// Flash failure rolls the mirror back so it never claims an unsaved state.
	if (s == (void *)&dev_cfg.item.uart_mux) {
		static uint8_t mux_saved_ok;
		static bool    mux_seeded = false;
		if (!mux_seeded) { mux_saved_ok = dev_cfg.item.uart_mux; mux_seeded = true; }
		if (save_dev_cfg()) {
			mux_saved_ok = dev_cfg.item.uart_mux;
		} else {
			dev_cfg.item.uart_mux = mux_saved_ok;
		}
	}

	// Debug generator write guard: validate every field edit against the
	// safe bench ranges and snap the whole config back on violation.
	char *dbase  = (char *)&g_app_dbg_gen;
	char *dwrite = (char *)s;
	if (dwrite >= dbase && dwrite < dbase + (ptrdiff_t)sizeof(app_dbg_gen_cfg_t)) {
		/* Shadow starts from known-valid defaults, NOT from the first write:
		   an invalid very first value would otherwise become the baseline.
		   Must match g_app_dbg_gen static initializer in app_tasks.c */
		static app_dbg_gen_cfg_t dbg_shadow = {
		    .mode   = false,
		    .dac_ch = 1U,
		    .gen    = { 1000.0f, 0.0f, 10.0f, T_W_NONE, 0.0f, 0U, 0.0f },
		};

		ptrdiff_t off = dwrite - dbase;
		bool ok = true; /* mode is bool: every legal write to it is valid */

		if (off == (ptrdiff_t)offsetof(app_dbg_gen_cfg_t, dac_ch)) {
			ok = (g_app_dbg_gen.dac_ch >= 1U && g_app_dbg_gen.dac_ch <= 10U);
		} else if (off == (ptrdiff_t)offsetof(app_dbg_gen_cfg_t, gen) +
		                   (ptrdiff_t)offsetof(CTestGenerator, waveform)) {
			ok = (g_app_dbg_gen.gen.waveform <= T_W_NOISE);
		} else if (off == (ptrdiff_t)offsetof(app_dbg_gen_cfg_t, gen) +
		                   (ptrdiff_t)offsetof(CTestGenerator, freq_hz)) {
			ok = (g_app_dbg_gen.gen.freq_hz >= 0.01f && g_app_dbg_gen.gen.freq_hz <= 30.0f);
		} else if (off == (ptrdiff_t)offsetof(app_dbg_gen_cfg_t, gen) +
		                   (ptrdiff_t)offsetof(CTestGenerator, amplitude)) {
			ok = (g_app_dbg_gen.gen.amplitude >= 0.0f && g_app_dbg_gen.gen.amplitude <= 32768.0f);
		} else if (off == (ptrdiff_t)offsetof(app_dbg_gen_cfg_t, gen) +
		                   (ptrdiff_t)offsetof(CTestGenerator, offset)) {
			ok = (g_app_dbg_gen.gen.offset >= -32768.0f && g_app_dbg_gen.gen.offset <= 32768.0f);
		}

		if (ok) {
			dbg_shadow = g_app_dbg_gen; // Accept: remember current as baseline
		} else {
			g_app_dbg_gen = dbg_shadow; // Reject: restore last accepted values
		}
	}

	// Resolver telemetry BIST setpoint write guard: validate the engineering
	// unit edit (mode range, +/-360 deg/s, |amp| < 180 deg for BAM16 int16),
	// push the whole raw set to the FPGA model and keep a shadow of the last
	// successfully applied state. Any violation or SPI error snaps the whole
	// subtree back, so the terminal always mirrors the real FPGA settings.
	{
		static resbist_cfg_t resbist_shadow = { 0U, 0.0f, 0.0f }; // mirrors static init baseline
		char *rbase  = (char *)&g_resbist_cfg;
		char *rwrite = (char *)s;

		if (rwrite >= rbase && rwrite < rbase + (ptrdiff_t)sizeof(resbist_cfg_t)) {
			bool r_ok = true;
			if (rwrite == (char *)&g_resbist_cfg.mode) {
				r_ok = (g_resbist_cfg.mode <= (uint8_t)FPGA_RESBIST_STEP_SLIP);
			} else if (rwrite == (char *)&g_resbist_cfg.speed_dps) {
				r_ok = (g_resbist_cfg.speed_dps >= -360.0f && g_resbist_cfg.speed_dps <= 360.0f);
			} else { // amp_deg
				r_ok = (g_resbist_cfg.amp_deg >= -180.0f && g_resbist_cfg.amp_deg < 180.0f);
			}

			if (r_ok) {
				FPGA_Status_t rst_ = FPGA_Debug_ResBist_Setup(&hfpga_bridge,
				                    (FPGA_ResBist_Mode_t)g_resbist_cfg.mode,
				                    RESBIST_DPS_TO_RAW(g_resbist_cfg.speed_dps),
				                    RESBIST_DEG_TO_BAM16(g_resbist_cfg.amp_deg), 100);
				if (rst_ == FPGA_OK) {
					resbist_shadow = g_resbist_cfg;
				} else {
					g_resbist_cfg = resbist_shadow; // FPGA rejected the write
				}
			} else {
				g_resbist_cfg = resbist_shadow; // out of range: snap back
			}
		}
	}

	// Resolver telemetry BIST enable: stage the model setpoints first, then
	// flip MISC bit[6]; any SPI failure rolls the mirror back so the terminal
	// never claims a state the FPGA does not have.
	if (s == &eAssist_resbist_en) {
		if (eAssist_resbist_en) {
			FPGA_Status_t st = FPGA_Debug_ResBist_Setup(&hfpga_bridge,
			                    (FPGA_ResBist_Mode_t)g_resbist_cfg.mode,
			                    RESBIST_DPS_TO_RAW(g_resbist_cfg.speed_dps),
			                    RESBIST_DEG_TO_BAM16(g_resbist_cfg.amp_deg), 100);
			if (st == FPGA_OK) {
				st = FPGA_Debug_Set_ResolverBist(&hfpga_bridge, true, 100);
			}
			if (st != FPGA_OK) {
				(void)FPGA_Debug_Set_ResolverBist(&hfpga_bridge, false, 100);
			}
			eAssist_resbist_en = (st == FPGA_OK);
			// Auto-enable the internal 400 Hz source (MISC bit[5]): the DMA
			// sequencer and IRQ are clocked from the muxed UON23 edge, so
			// without real 400 Hz on the inputs the resolver BIST delivers
			// nothing. Push unconditionally (idempotent RMW): the mirror may
			// be stale true after an FPGA reload. Never auto-disabled.
			if (eAssist_resbist_en) {
				eAssist_fpga_bist_en =
				    (FPGA_Debug_Set_BIST_Enable(&hfpga_bridge, true, 100) == FPGA_OK);
			}
		} else {
			if (FPGA_Debug_Set_ResolverBist(&hfpga_bridge, false, 100) != FPGA_OK) {
				eAssist_resbist_en = true; // FPGA still substitutes: keep truth
			}
		}
	}
}
