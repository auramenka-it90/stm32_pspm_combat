/**
 ******************************************************************************
 * @file    terminal.c
 * @brief   DSPAssist Terminal Communication and Flash Interface for PSPM.
 *          Target MCU: STM32F411 (FreeRTOS CMSIS-OS v2).
 *          All comments in ASCII English.
 ******************************************************************************
 */

#include "dspa.h"
#include "dspa_defs.h"
#include "dspa_sigdefs.h"

#include "board_support_package.h"
#include "terminal.h"
#include "std_com.h"
#include "wrapper.h"
#include "version_control.h"

#include "pin_mgmt.h"
#include "terminal_signals.h"
#include "configuration.h"
#include "usart.h"

/* Main terminal UART handle structure */
Uart_ctrl_t uctrl;

/* DSPAssist engine configuration structures */
static SYS_Config_t SYS_Config;
static bool         reset_request = false;

static void  led_blink(bool fl_stay_here);

static bool  fl_stay_here = false;
static int   handle;

/* Terminal communication callbacks for DSPA */
static int   Send(du8 *const pbuf, const unsigned int num);
static int   InBufUsed(void);
static int   GetData(du8 *const pbuf, const unsigned int num);
static void  FlushInBuffer(void);

/* Main device control callbacks */
static dboolean sys_SaveSettings(void);
static void     sys_Reset(void);
static char*    sys_SelfTest(void);

/* Telemetry descriptor */
TEL_Descriptor_t TEL_dscr = {
    100 /*us*/ * (_TERMINAL_TASK_TICK_ * 1000), /* Period (lsb = 0.01 us) */
    TEL_MAX_SIGNALS,                            /* Maximum number of signals */
    0,                                          /* Frame size */
    TEL_ATTR_SUPPORT_BUFFER                     /* Attributes */
};

/**
 * @brief  Initializes the DSPAssist terminal engine and binds communication channels.
 */
bool terminal_init(void) {
    SYS_Config.FuncPtr_SaveSettings = &sys_SaveSettings;
    SYS_Config.FuncPtr_SelfTest     = &sys_SelfTest;
    SYS_Config.FuncPtr_SysReset     = &sys_Reset;

    SYS_Config.system_info = (char*)get_device_info();

    SYS_Init(&SYS_Config);

    TEL_Set_descriptor(&TEL_dscr);
    dspa_dispatcher_init(Send, GetData, InBufUsed, FlushInBuffer);
    handle = init_terminal_signals();

    /* UART hardware selection based on ST-Link presence */
    if (!STLINK_Is_Connected()) {
        /* Operational mode: USART1 (RS-485 connector) */
        uctrl.huart         = &huart1;
        uctrl.dma_handle_rx = &hdma_usart1_rx;
        uctrl.dma_handle_tx = &hdma_usart1_tx;
    } else {
        /* Bench Debug mode: USART6 (ST-Link Virtual COM Port) */
        uctrl.huart         = &huart6;
        uctrl.dma_handle_rx = &hdma_usart6_rx;
        uctrl.dma_handle_tx = &hdma_usart6_tx;
    }

    uctrl.rx_buf_size = _TERMINAL_RX_BUFF_SIZE_;
    uctrl.tx_buf_size = _TERMINAL_TX_BUFF_SIZE_;
    com_init(&uctrl);

#ifdef _TERMINAL_PERMISSION_WRAPPER_
    wrp_init(&uctrl, _TERMINAL_WRAPPER_ADDRESS_, _TERMINAL_WRAPPER_ALT_ADDRESS_, _TERMINAL_RECEIVE_TIMEOUT_US_);
#endif

    com_start_receive(&uctrl);
    return true;
}

/**
 * @brief  Handles DSPAssist Task using precise periodic execution.
 */
void terminal_task(void) {
    static uint32_t tick_periodic = 0;
    if (tick_periodic == 0) {
        tick_periodic = osKernelGetTickCount();
    }
    tick_periodic += _TERMINAL_TASK_TICK_;

    /* 1. Execute background telemetry and dispatcher */
    terminal_telemetry_handler();
    dspa_dispatcher(_TERMINAL_TASK_TICK_ * 1000);

#ifdef _TERMINAL_PERMISSION_WRAPPER_
    com_check_timeout(&uctrl, _TERMINAL_TASK_TICK_ * 1000);
#endif

    /* 2. Process system reset requests */
    if (reset_request) {
        osDelay(100);
        bsp_system_reset();
    }

    /* 3. Update status LED blink */
    led_blink(fl_stay_here);

    /* 4. Block thread until next periodic tick */
    osDelayUntil(tick_periodic);
}

/**
 * @brief  Updates and saves current telemetry samples.
 */
void terminal_telemetry_handler(void) {
    terminal_update_dynamic_strings(); // <-- Обновление строк DMS перед сохранением кадра
    TEL_Sample_Update(handle);
    TEL_Sample_Save();
}

/* ========================================================================= */
/*  TERMINAL LOW LEVEL COMMUNICATION FUNCTIONS                               */
/* ========================================================================= */

static int Send(unsigned char *const buf, const unsigned int num) {
    com_send(&uctrl, buf, num);
    fl_stay_here = true;
    return num;
}

static int GetData(unsigned char *const buf, const unsigned int num) {
    unsigned int num_i = num;
    if (num_i == 0) {
        num_i = com_inbuf_used(&uctrl);
    }
    if (num_i == 0) {
        return 0;
    }
    com_inbuf_fetch(&uctrl, buf, num_i);
    return num_i;
}

static int InBufUsed(void) {
    return com_inbuf_used(&uctrl);
}

static void FlushInBuffer(void) {
    com_flush_in_buffer(&uctrl);
}

/* ========================================================================= */
/*  SYSTEM DIAGNOSTICS & MANAGEMENT API                                      */
/* ========================================================================= */

static dboolean sys_SaveSettings(void) {
    return (dboolean)save_setting();
}

static void sys_Reset(void) {
    reset_request = true;
}

static char* sys_SelfTest(void) {
	static char result[128];
	static const struct {
		uint32_t    bit;
		const char *name;
	} faults[] = {
		{ _B_FAULT_OS_,        _B_FAULT_OS_STR_        },
		{ _B_FAULT_PINS_,      _B_FAULT_PINS_STR_      },
		{ _B_FAULT_TERMINAL_,  _B_FAULT_TERMINAL_STR_  },
		{ _B_FAULT_CFG_,       _B_FAULT_CFG_STR_       },
		{ _B_FAULT_BMP280_,    _B_FAULT_BMP280_STR_    },
		{ _B_FAULT_FPGA_,      _B_FAULT_FPGA_STR_      },
		{ _B_FAULT_HOST_UART_, _B_FAULT_HOST_UART_STR_ },
	};
	size_t used;
	uint8_t i, b;
	bool covered;

	if (test_hardware_result == _B_TEST_HARDWARE_SUCCESS_) {
		snprintf(result, sizeof(result), "Self-diagnosis: POST OK | mask=0x%08lX",
		         (unsigned long)test_hardware_result);
		return result;
	}

	used = (size_t)snprintf(result, sizeof(result), "Self-diagnosis: FAULTS:");
	if (used >= sizeof(result)) {
		return result;
	}
	for (i = 0U; i < (sizeof(faults) / sizeof(faults[0])); i++) {
		if ((test_hardware_result & faults[i].bit) != 0U) {
			int n = snprintf(result + used, sizeof(result) - used, " %s", faults[i].name);
			if ((n > 0) && (used + (size_t)n < sizeof(result))) {
				used += (size_t)n;
			}
		}
	}
	/* Bits without a name in the table: show them as bitN, never lose info */
	for (b = 0U; b < 32U; b++) {
		if ((test_hardware_result & (1UL << b)) == 0U) {
			continue;
		}
		covered = false;
		for (i = 0U; i < (sizeof(faults) / sizeof(faults[0])); i++) {
			if (faults[i].bit == (1UL << b)) {
				covered = true;
				break;
			}
		}
		if (!covered) {
			int n = snprintf(result + used, sizeof(result) - used, " bit%u", b);
			if ((n > 0) && (used + (size_t)n < sizeof(result))) {
				used += (size_t)n;
			}
		}
	}
	snprintf(result + used, sizeof(result) - used, " | mask=0x%08lX",
	         (unsigned long)test_hardware_result);
	return result;
}

/* ========================================================================= */
/*  UTILITY FUNCTIONS                                                        */
/* ========================================================================= */

/**
 * @brief  Blinks the green status LED (VD35).
 */
static void led_blink(bool f) {
#define _LED_PERIOD_ (1500 * _TERMINAL_TASK_TICK_)

    static uint32_t tick_old = 0;

    uint32_t now = osKernelGetTickCount();
    uint32_t delta = now - tick_old;
    uint32_t time_on = (f) ? (_LED_PERIOD_ / 2) : (_LED_PERIOD_ / 30);

    if (delta < time_on) {
        PIN_Set(&pin_led_green);
    } else {
        PIN_Reset(&pin_led_green);
    }

    if (delta >= _LED_PERIOD_) {
        tick_old = now;
    }
}
