/* generated HAL header file - do not edit */
#ifndef HAL_DATA_H_
#define HAL_DATA_H_
#include <stdint.h>
#include "bsp_api.h"
#include "common_data.h"
#include "r_sci_b_uart.h"
            #include "r_uart_api.h"
#include "r_wdt.h"
#include "r_wdt_api.h"
#include "r_gpt.h"
#include "r_timer_api.h"
FSP_HEADER
/** UART on SCI Instance. */
            extern const uart_instance_t      g_esp_uart;

            /** Access the UART instance using these structures when calling API functions directly (::p_api is not used). */
            extern sci_b_uart_instance_ctrl_t     g_esp_uart_ctrl;
            extern const uart_cfg_t g_esp_uart_cfg;
            extern const sci_b_uart_extended_cfg_t g_esp_uart_cfg_extend;

            #ifndef esp_uart_callback
            void esp_uart_callback(uart_callback_args_t * p_args);
            #endif
/** UART on SCI Instance. */
            extern const uart_instance_t      bms_uart0;

            /** Access the UART instance using these structures when calling API functions directly (::p_api is not used). */
            extern sci_b_uart_instance_ctrl_t     bms_uart0_ctrl;
            extern const uart_cfg_t bms_uart0_cfg;
            extern const sci_b_uart_extended_cfg_t bms_uart0_cfg_extend;

            #ifndef bms_uart0_callback
            void bms_uart0_callback(uart_callback_args_t * p_args);
            #endif
/** WDT on WDT Instance. */
extern const wdt_instance_t g_wdt0;

/** Access the WDT instance using these structures when calling API functions directly (::p_api is not used). */
extern wdt_instance_ctrl_t g_wdt0_ctrl;
extern const wdt_cfg_t g_wdt0_cfg;

#ifndef wdt_callback
void wdt_callback(wdt_callback_args_t * p_args);
#endif
/** Timer on GPT Instance. */
extern const timer_instance_t g_servo_pwm;

/** Access the GPT instance using these structures when calling API functions directly (::p_api is not used). */
extern gpt_instance_ctrl_t g_servo_pwm_ctrl;
extern const timer_cfg_t g_servo_pwm_cfg;

#ifndef NULL
void NULL(timer_callback_args_t * p_args);
#endif
/** Timer on GPT Instance. */
extern const timer_instance_t y_step_pwm;

/** Access the GPT instance using these structures when calling API functions directly (::p_api is not used). */
extern gpt_instance_ctrl_t y_step_pwm_ctrl;
extern const timer_cfg_t y_step_pwm_cfg;

#ifndef y_gpt_callback
void y_gpt_callback(timer_callback_args_t * p_args);
#endif
/** Timer on GPT Instance. */
extern const timer_instance_t z_step_pwm;

/** Access the GPT instance using these structures when calling API functions directly (::p_api is not used). */
extern gpt_instance_ctrl_t z_step_pwm_ctrl;
extern const timer_cfg_t z_step_pwm_cfg;

#ifndef z_gpt_callback
void z_gpt_callback(timer_callback_args_t * p_args);
#endif
/** Timer on GPT Instance. */
extern const timer_instance_t x_step_pwm;

/** Access the GPT instance using these structures when calling API functions directly (::p_api is not used). */
extern gpt_instance_ctrl_t x_step_pwm_ctrl;
extern const timer_cfg_t x_step_pwm_cfg;

#ifndef x_gpt_callback
void x_gpt_callback(timer_callback_args_t * p_args);
#endif
/** UART on SCI Instance. */
            extern const uart_instance_t      screen_uart3;

            /** Access the UART instance using these structures when calling API functions directly (::p_api is not used). */
            extern sci_b_uart_instance_ctrl_t     screen_uart3_ctrl;
            extern const uart_cfg_t screen_uart3_cfg;
            extern const sci_b_uart_extended_cfg_t screen_uart3_cfg_extend;

            #ifndef screen_uart3_callback
            void screen_uart3_callback(uart_callback_args_t * p_args);
            #endif
/** UART on SCI Instance. */
            extern const uart_instance_t      debug_uart9;

            /** Access the UART instance using these structures when calling API functions directly (::p_api is not used). */
            extern sci_b_uart_instance_ctrl_t     debug_uart9_ctrl;
            extern const uart_cfg_t debug_uart9_cfg;
            extern const sci_b_uart_extended_cfg_t debug_uart9_cfg_extend;

            #ifndef debug_uart9_callback
            void debug_uart9_callback(uart_callback_args_t * p_args);
            #endif
void hal_entry(void);
void g_hal_init(void);
FSP_FOOTER
#endif /* HAL_DATA_H_ */
