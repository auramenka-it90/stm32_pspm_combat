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
#include <math.h>



/* Telemetry tree hierarchy node pointers */
static char *sDEV   = "";
static char *sCFG   = "";
static char *sANALOG = "";
static char *sRDC   = "";
static char *sADC   = "";
static char *sBMP   = "";
static char *sDEBUG = "";
static char *sDBG   = "";
static char *sRBIST = "";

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

/* Ground-truth substitution flag from DMA status word bit 5 (FPGA side).
   Survives MCU reboots that the FPGA does not see, so it is the reliable
   "the resolver telemetry is synthetic RIGHT NOW" indicator. */
static bool     resbist_active_fpga = false;

/* Engineering unit <-> FPGA raw converters (BAM16: 0x10000 = 360 deg) */
#define RESBIST_DEG_TO_BAM16(deg)  ((int16_t)lroundf((deg) * (65536.0f / 360.0f)))
#define RESBIST_DPS_TO_RAW(dps)    ((int16_t)lroundf((dps) * 10.0f))
#define RESBIST_BAM16_TO_DEG(bam)  ((float)(bam) * (360.0f / 65536.0f))

/* Formatted DMS angle strings (Degrees, Minutes, Seconds) */
static char str_roll_dms[64]  = " 0° 00' 00\"";
static char str_pitch_dms[64] = " 0° 00' 00\"";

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

    /* Resolver BIST: ground-truth substitution marker from the DMA status
       word, plus FPGA model angle poll for on-screen cross-check against the
       PLL result (only while the substitution is enabled; a failed read keeps
       the last value, no terminal spam). */
    resbist_active_fpga = ((g_fpga_status_word & FPGA_ST_RES_BIST) != 0U);
    if (eAssist_resbist_en) {
        if (FPGA_Debug_ResBist_GetAngle(&hfpga_bridge, &resbist_fpga_angle_bam, 100) == FPGA_OK) {
            resbist_fpga_angle_deg = RESBIST_BAM16_TO_DEG(resbist_fpga_angle_bam);
        }
    }
}

/* ========================================================================= */
/*  DSPA TELEMETRY TREE DEFINITION (PSPM COMBAT)                             */
/* ========================================================================= */

SIGNALS_BEGIN(DSPA_SIGNALS_NAME)
	_STRING_R_  ("Primary Signal Processing Module(PSPM)-COMBAT-", sDEV, NULL),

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
			/* --- RESOLVER (RDC TYPE-II PLL) --- */
			_STRING_R_ ("Resolver", sRDC, &sANALOG),
				_FLOAT_R_ ("Roll angle [deg]",         g_rdc_telemetry.roll_angle_deg,  &sRDC),
				_FLOAT_R_ ("Pitch angle [deg]",        g_rdc_telemetry.pitch_angle_deg, &sRDC),
				_FLOAT_R_ ("Roll speed [deg/s]",       g_rdc_telemetry.roll_speed_dps,  &sRDC),
				_FLOAT_R_ ("Pitch speed [deg/s]",      g_rdc_telemetry.pitch_speed_dps, &sRDC),
				_I16_R_   ("Roll BAM16",             g_rdc_telemetry.roll_angle_bf,   &sRDC),
				_I16_R_   ("Pitch BAM16",            g_rdc_telemetry.pitch_angle_bf,  &sRDC),
				_STRING_R_("Roll [DMS]",             str_roll_dms,                    &sRDC),
				_STRING_R_("Pitch [DMS]",            str_pitch_dms,                   &sRDC),
				_FLOAT_R_ ("Roll track error [rad]", g_rdc_telemetry.roll_error,      &sRDC),
				_FLOAT_R_ ("Pitch track error [rad]",g_rdc_telemetry.pitch_error,     &sRDC),
				_U16_R_   ("Sample count (400Hz)",   g_rdc_telemetry.samples_cnt,     &sRDC),
				_BOOL_R_  ("Carrier 400Hz valid",    g_rdc_telemetry.is_valid,        &sRDC),
			/* --- ADC SUBSYSTEM (GUN DATA) --- */
			_STRING_R_ ("ADC (gun)", sADC, &sANALOG),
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
			/* --- BMP280 BAROMETRIC SENSOR --- */
			_STRING_R_ ("BMP280", sBMP, &sANALOG),
				_FLOAT_R_("Temperature [°C]",   g_bmp280_telemetry.temperature_c, &sBMP),
				_FLOAT_R_("Pressure [Pa]",      g_bmp280_telemetry.pressure_pa,   &sBMP),
				_FLOAT_R_("Pressure [mmHg]",    g_bmp280_telemetry.pressure_mmhg, &sBMP),
				_FLOAT_R_("Altitude [m]",       g_bmp280_telemetry.altitude_m,    &sBMP),
				_BOOL_R_ ("Data valid",         g_bmp280_telemetry.is_valid,      &sBMP),
				_BOOL_R_ ("Sensor present",     g_bmp280_present,                 &sBMP),

/* ============================== [ DEBUG ] =============================== */
		_STRING_R_ ("DEBUG", sDEBUG, &sDEV),
			_U32_R_  ("Test hardware (0=OK)",   test_hardware_result,  &sDEBUG),
			_U64_R_  ("Serial number",          dev_cfg.item.serial,   &sDEBUG),
			_FLOAT_R_("CPU temperature [°C]",   cpu_temperature,       &sDEBUG),
			_FLOAT_R_("ADC voltage [V]",        adc_voltage,           &sDEBUG),
			_U32_RW_ ("PSPM 400Hz task counter",pspm_task_counter,     &sDEBUG),
			_U32_R_  ("Host TX packets",        host_stats.tx_count,   &sDEBUG),
			_U32_R_  ("Host RX packets",        host_stats.rx_count,   &sDEBUG),
			_U32_R_  ("Host RX CRC errors",     host_stats.rx_crc_err, &sDEBUG),
			_U32_R_  ("Host RX XOR errors",     host_stats.rx_xor_err, &sDEBUG),
			_U32_R_  ("Host RX dropped bytes",  host_stats.rx_drop,    &sDEBUG),
			_U16_R_  ("FPGA status word",       g_fpga_status_word,    &sDEBUG),
			_U32_R_  ("ST evt ADC watchdog",    g_fpga_st_evt[IC_ST_EVT_ADC_ERR], &sDEBUG),
			_U32_R_  ("ST evt RES watchdog",    g_fpga_st_evt[IC_ST_EVT_RES_ERR], &sDEBUG),
			_U32_R_  ("ST evt RES overrun",     g_fpga_st_evt[IC_ST_EVT_RES_OVR], &sDEBUG),
			_U32_R_  ("ST evt COMP 1-2",        g_fpga_st_evt[IC_ST_EVT_ERR_12],  &sDEBUG),
			_U32_R_  ("ST evt COMP 2-3",        g_fpga_st_evt[IC_ST_EVT_ERR_23],  &sDEBUG),
			_BOOL_RW_ ("Own gen instead of UON (on/off)", eAssist_fpga_bist_en,     &sDEBUG),
			/* --- DAC DEBUG WAVEFORM GENERATOR (1 ms task, see app_tasks.c) --- */
			_STRING_R_ ("DAC debug gen", sDBG, &sDEBUG),
				_BOOL_RW_  ("Mode (on/off)",        g_app_dbg_gen.mode,           &sDBG),
				_BYTE_RW_  ("Form (0..6)",          g_app_dbg_gen.gen.waveform,   &sDBG),
				_FLOAT_RW_ ("Freq [Hz 0.01..30]",   g_app_dbg_gen.gen.freq_hz,    &sDBG),
				_FLOAT_RW_ ("Amplitude [0..32768]", g_app_dbg_gen.gen.amplitude,  &sDBG),
				_FLOAT_RW_ ("Bias [-32768..32768]", g_app_dbg_gen.gen.offset,     &sDBG),
				_BYTE_RW_  ("DAC ch [1..10]",       g_app_dbg_gen.dac_ch,         &sDBG),
				_FLOAT_R_  ("Last value [code]",    g_app_dbg_gen.gen.value,      &sDBG),
			/* --- RESOLVER TELEMETRY BIST (FPGA resolver_bist model) --- */
			_STRING_R_ ("RESOLVER BIST", sRBIST, &sDEBUG),
				_BOOL_R_   ("ACTIVE in FPGA (st bit5)", resbist_active_fpga,    &sRBIST),
				_BOOL_RW_  ("Enable (frame subst.)",  eAssist_resbist_en,       &sRBIST),
				_BYTE_RW_  ("Mode 0H/1C/2Tri/3Slip",  g_resbist_cfg.mode,       &sRBIST),
				_FLOAT_RW_ ("Speed [deg/s +/-360]",   g_resbist_cfg.speed_dps,  &sRBIST),
				_FLOAT_RW_ ("Hold off/Tri lim [deg]", g_resbist_cfg.amp_deg,    &sRBIST),
				_U16_R_    ("FPGA model angle BAM",   resbist_fpga_angle_bam,   &sRBIST),
				_FLOAT_R_  ("FPGA model angle [deg]", resbist_fpga_angle_deg,   &sRBIST),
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

	// RS-485 transceiver routing: the terminal write is only persisted here
	// (false = DD4, true = DD5). The value is applied to FPGA MISC bit 3 at
	// boot ONLY (init_hardware step 9a) - no dynamic switching at runtime.
	if (s == (void *)&dev_cfg.item.uart_mux) {
		(void)save_dev_cfg();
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
		} else {
			if (FPGA_Debug_Set_ResolverBist(&hfpga_bridge, false, 100) != FPGA_OK) {
				eAssist_resbist_en = true; // FPGA still substitutes: keep truth
			}
		}
	}
}
