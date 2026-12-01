/* generated vector source file - do not edit */
        #include "bsp_api.h"
        /* Do not build these data structures if no interrupts are currently allocated because IAR will have build errors. */
        #if VECTOR_DATA_IRQ_COUNT > 0
        BSP_DONT_REMOVE const fsp_vector_t g_vector_table[BSP_ICU_VECTOR_MAX_ENTRIES] BSP_PLACE_IN_SECTION(BSP_SECTION_APPLICATION_VECTORS) =
        {
                        [0] = sci_b_uart_rxi_isr, /* SCI9 RXI (Receive data full) */
            [1] = sci_b_uart_txi_isr, /* SCI9 TXI (Transmit data empty) */
            [2] = sci_b_uart_tei_isr, /* SCI9 TEI (Transmit end) */
            [3] = sci_b_uart_eri_isr, /* SCI9 ERI (Receive error) */
            [4] = sci_b_uart_rxi_isr, /* SCI3 RXI (Receive data full) */
            [5] = sci_b_uart_txi_isr, /* SCI3 TXI (Transmit data empty) */
            [6] = sci_b_uart_tei_isr, /* SCI3 TEI (Transmit end) */
            [7] = sci_b_uart_eri_isr, /* SCI3 ERI (Receive error) */
            [8] = gpt_capture_compare_a_isr, /* GPT7 CAPTURE COMPARE A (Capture/Compare match A) */
            [9] = gpt_capture_compare_a_isr, /* GPT9 CAPTURE COMPARE A (Capture/Compare match A) */
            [10] = gpt_capture_compare_a_isr, /* GPT8 CAPTURE COMPARE A (Capture/Compare match A) */
            [11] = sci_b_uart_rxi_isr, /* SCI0 RXI (Receive data full) */
            [12] = sci_b_uart_txi_isr, /* SCI0 TXI (Transmit data empty) */
            [13] = sci_b_uart_tei_isr, /* SCI0 TEI (Transmit end) */
            [14] = sci_b_uart_eri_isr, /* SCI0 ERI (Receive error) */
            [15] = sci_b_uart_rxi_isr, /* SCI4 RXI (Receive data full) */
            [16] = sci_b_uart_txi_isr, /* SCI4 TXI (Transmit data empty) */
            [17] = sci_b_uart_tei_isr, /* SCI4 TEI (Transmit end) */
            [18] = sci_b_uart_eri_isr, /* SCI4 ERI (Receive error) */
        };
        #if BSP_FEATURE_ICU_HAS_IELSR
        const bsp_interrupt_event_t g_interrupt_event_link_select[BSP_ICU_VECTOR_MAX_ENTRIES] =
        {
            [0] = BSP_PRV_VECT_ENUM(EVENT_SCI9_RXI,GROUP0), /* SCI9 RXI (Receive data full) */
            [1] = BSP_PRV_VECT_ENUM(EVENT_SCI9_TXI,GROUP1), /* SCI9 TXI (Transmit data empty) */
            [2] = BSP_PRV_VECT_ENUM(EVENT_SCI9_TEI,GROUP2), /* SCI9 TEI (Transmit end) */
            [3] = BSP_PRV_VECT_ENUM(EVENT_SCI9_ERI,GROUP3), /* SCI9 ERI (Receive error) */
            [4] = BSP_PRV_VECT_ENUM(EVENT_SCI3_RXI,GROUP4), /* SCI3 RXI (Receive data full) */
            [5] = BSP_PRV_VECT_ENUM(EVENT_SCI3_TXI,GROUP5), /* SCI3 TXI (Transmit data empty) */
            [6] = BSP_PRV_VECT_ENUM(EVENT_SCI3_TEI,GROUP6), /* SCI3 TEI (Transmit end) */
            [7] = BSP_PRV_VECT_ENUM(EVENT_SCI3_ERI,GROUP7), /* SCI3 ERI (Receive error) */
            [8] = BSP_PRV_VECT_ENUM(EVENT_GPT7_CAPTURE_COMPARE_A,GROUP0), /* GPT7 CAPTURE COMPARE A (Capture/Compare match A) */
            [9] = BSP_PRV_VECT_ENUM(EVENT_GPT9_CAPTURE_COMPARE_A,GROUP1), /* GPT9 CAPTURE COMPARE A (Capture/Compare match A) */
            [10] = BSP_PRV_VECT_ENUM(EVENT_GPT8_CAPTURE_COMPARE_A,GROUP2), /* GPT8 CAPTURE COMPARE A (Capture/Compare match A) */
            [11] = BSP_PRV_VECT_ENUM(EVENT_SCI0_RXI,GROUP3), /* SCI0 RXI (Receive data full) */
            [12] = BSP_PRV_VECT_ENUM(EVENT_SCI0_TXI,GROUP4), /* SCI0 TXI (Transmit data empty) */
            [13] = BSP_PRV_VECT_ENUM(EVENT_SCI0_TEI,GROUP5), /* SCI0 TEI (Transmit end) */
            [14] = BSP_PRV_VECT_ENUM(EVENT_SCI0_ERI,GROUP6), /* SCI0 ERI (Receive error) */
            [15] = BSP_PRV_VECT_ENUM(EVENT_SCI4_RXI,GROUP7), /* SCI4 RXI (Receive data full) */
            [16] = BSP_PRV_VECT_ENUM(EVENT_SCI4_TXI,GROUP0), /* SCI4 TXI (Transmit data empty) */
            [17] = BSP_PRV_VECT_ENUM(EVENT_SCI4_TEI,GROUP1), /* SCI4 TEI (Transmit end) */
            [18] = BSP_PRV_VECT_ENUM(EVENT_SCI4_ERI,GROUP2), /* SCI4 ERI (Receive error) */
        };
        #endif
        #endif