#include <stdbool.h>
#include <stdint.h>
#include "gpio.h"
#include "mxc_device.h"
#include "mxc_sys.h"
#include "tmr.h"

/* --- Pin Definitions --- */
/* Board 1 (Port 2) */
#define B1_PORT         MXC_GPIO2
#define B1_EN_PIN       MXC_GPIO_PIN_12
#define B1_STEP_PIN     MXC_GPIO_PIN_28   /* Moved from P2.22 (JH5.4 on EV Kit) */
#define B1_DIR_PIN      MXC_GPIO_PIN_23

/* Board 2 (Split: STEP stays on Port 0; EN & DIR moved to Port 2) */
#define B2_EN_PORT      MXC_GPIO2
#define B2_EN_PIN       MXC_GPIO_PIN_26   /* Moved from P0.10 (JH5.2 on EV Kit) */

#define B2_STEP_PORT    MXC_GPIO0
#define B2_STEP_PIN     MXC_GPIO_PIN_14   /* Kept on P0.14 */

#define B2_DIR_PORT     MXC_GPIO2
#define B2_DIR_PIN      MXC_GPIO_PIN_27   /* Moved from P0.23 (JH5.3 on EV Kit) */

/* Switch Input (P4.0 wired to P2.11 on EvKit, active LOW when pressed) */
#define SW_PORT         MXC_GPIO2
#define SW_PIN          MXC_GPIO_PIN_11

/* --- Timing Configuration --- */
#define STEP_FREQ_HZ        1600U
#define TMR_TOGGLE_FREQ_HZ  (STEP_FREQ_HZ * 2U)        /* 3200 Hz -> 312.5 us half-period */
#define DIR_TOGGLE_TICKS    (TMR_TOGGLE_FREQ_HZ * 5U)  /* 16,000 ticks = 5.000 seconds    */
#define SW_DEBOUNCE_TICKS   64U                        /* 64 ticks @ 3200 Hz = 20 ms      */

/* --- Shared State --- */
static volatile bool g_switch_pressed = false;
static volatile uint32_t g_tick_count = 0;

static void init_gpio(void)
{
    const uint32_t port2_out_mask = B1_EN_PIN | B1_STEP_PIN | B1_DIR_PIN |
                                    B2_EN_PIN | B2_DIR_PIN;

    /* PinInit() in soc_init.c locks GPIO config; unlock so we can configure
     * all motor/switch pins and force 3.3 V (VDDIOH) logic levels.
     */
    MXC_GPIO_SetConfigLock(MXC_GPIO_CONFIG_UNLOCKED);
    MXC_GPIO_Init(MXC_GPIO_PORT_0 | MXC_GPIO_PORT_2 | MXC_GPIO_PORT_4);

    /* Pre-load initial output levels before enabling output drivers:
     * EN   -> HIGH (disabled, active-LOW on TMC2209)
     * STEP -> LOW
     * DIR  -> Opposite: Board 2 (P2.27) = HIGH (3.3 V), Board 1 (P2.23) = LOW (0 V)
     */
    MXC_GPIO_OutSet(B1_PORT, B1_EN_PIN);
    MXC_GPIO_OutClr(B1_PORT, B1_STEP_PIN | B1_DIR_PIN);

    MXC_GPIO_OutSet(B2_EN_PORT, B2_EN_PIN);
    MXC_GPIO_OutSet(B2_DIR_PORT, B2_DIR_PIN);
    MXC_GPIO_OutClr(B2_STEP_PORT, B2_STEP_PIN);

    /* Configure Board 1 outputs on Port 2 (3.3 V VDDIOH, max drive strength) */
    mxc_gpio_cfg_t b1_out = {
        .port   = B1_PORT,
        .mask   = B1_EN_PIN | B1_STEP_PIN | B1_DIR_PIN,
        .func   = MXC_GPIO_FUNC_OUT,
        .pad    = MXC_GPIO_PAD_NONE,
        .vssel  = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_3
    };
    MXC_GPIO_Config(&b1_out);

    /* Configure Board 2 EN (P2.26) on Port 2 (3.3 V VDDIOH, max drive strength) */
    mxc_gpio_cfg_t b2_en_out = {
        .port   = B2_EN_PORT,
        .mask   = B2_EN_PIN,
        .func   = MXC_GPIO_FUNC_OUT,
        .pad    = MXC_GPIO_PAD_NONE,
        .vssel  = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_3
    };
    MXC_GPIO_Config(&b2_en_out);

    /* Configure Board 2 DIR (P2.27) on Port 2 (3.3 V VDDIOH, max drive strength) */
    mxc_gpio_cfg_t b2_dir_out = {
        .port   = B2_DIR_PORT,
        .mask   = B2_DIR_PIN,
        .func   = MXC_GPIO_FUNC_OUT,
        .pad    = MXC_GPIO_PAD_NONE,
        .vssel  = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_3
    };
    MXC_GPIO_Config(&b2_dir_out);

    /* Configure Board 2 STEP (P0.14) on Port 0 (3.3 V VDDIOH, max drive strength) */
    mxc_gpio_cfg_t b2_step_out = {
        .port   = B2_STEP_PORT,
        .mask   = B2_STEP_PIN,
        .func   = MXC_GPIO_FUNC_OUT,
        .pad    = MXC_GPIO_PAD_NONE,
        .vssel  = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_3
    };
    MXC_GPIO_Config(&b2_step_out);

    /* Configure Switch input on P2.11 with internal pull-up (3.3 V VDDIOH) */
    mxc_gpio_cfg_t sw_in = {
        .port   = SW_PORT,
        .mask   = SW_PIN,
        .func   = MXC_GPIO_FUNC_IN,
        .pad    = MXC_GPIO_PAD_PULL_UP,
        .vssel  = MXC_GPIO_VSSEL_VDDIOH,
        .drvstr = MXC_GPIO_DRVSTR_0
    };
    MXC_GPIO_Config(&sw_in);

    /* Explicitly enforce 3.3 V VDDIOH rail on all used pins */
    MXC_GPIO_SetVSSEL(MXC_GPIO2, MXC_GPIO_VSSEL_VDDIOH, port2_out_mask | SW_PIN);
    MXC_GPIO_SetVSSEL(B2_STEP_PORT, MXC_GPIO_VSSEL_VDDIOH, B2_STEP_PIN);
}

void TMR0_IRQHandler(void)
{
    static bool step_high      = false;
    static bool motors_enabled = false;
    static bool dir_b2_high    = true; /* P2.27 starts HIGH (3.3 V), P2.23 starts LOW (0 V) */
    static uint32_t dir_ticks  = 0;

    MXC_TMR_ClearFlags(MXC_TMR0);
    g_tick_count++;

    bool was_step_high = step_high;

    /* 1. Complete any active STEP HIGH half-cycle so STEP always returns LOW */
    if (was_step_high) {
        MXC_GPIO_OutClr(B1_PORT, B1_STEP_PIN);
        MXC_GPIO_OutClr(B2_STEP_PORT, B2_STEP_PIN);
        step_high = false;
    }

    /* 2. Background 5-second DIR toggle (only on falling edge or while disabled -> >=312.5 us setup/hold) */
    dir_ticks++;
    if ((dir_ticks >= DIR_TOGGLE_TICKS) && !step_high && (was_step_high || !motors_enabled)) {
        dir_ticks = 0;
        dir_b2_high = !dir_b2_high;
        if (dir_b2_high) {
            MXC_GPIO_OutSet(B2_DIR_PORT, B2_DIR_PIN);
            MXC_GPIO_OutClr(B1_PORT, B1_DIR_PIN);
        } else {
            MXC_GPIO_OutClr(B2_DIR_PORT, B2_DIR_PIN);
            MXC_GPIO_OutSet(B1_PORT, B1_DIR_PIN);
        }
    }

    /* 3. Synchronize EN and generate 1600 Hz STEP rising edges while STEP is LOW */
    if (!was_step_high) {
        bool want_enable = g_switch_pressed;
        if (want_enable != motors_enabled) {
            if (want_enable) {
                /* Enable both TMC2209 drivers (active LOW); first STEP edge follows next tick */
                MXC_GPIO_OutClr(B1_PORT, B1_EN_PIN);
                MXC_GPIO_OutClr(B2_EN_PORT, B2_EN_PIN);
                motors_enabled = true;
            } else {
                /* Disable both TMC2209 drivers (active HIGH) */
                MXC_GPIO_OutSet(B1_PORT, B1_EN_PIN);
                MXC_GPIO_OutSet(B2_EN_PORT, B2_EN_PIN);
                motors_enabled = false;
            }
        } else if (motors_enabled) {
            MXC_GPIO_OutSet(B1_PORT, B1_STEP_PIN);
            MXC_GPIO_OutSet(B2_STEP_PORT, B2_STEP_PIN);
            step_high = true;
        }
    }
}

static void init_timer0(void)
{
    MXC_TMR_Shutdown(MXC_TMR0);

    mxc_tmr_cfg_t tmr_cfg = {
        .pres    = TMR_PRES_1,
        .mode    = TMR_MODE_CONTINUOUS,
        .bitMode = TMR_BIT_MODE_32,
        .clock   = MXC_TMR_APB_CLK,
        .cmp_cnt = PeripheralClock / TMR_TOGGLE_FREQ_HZ,
        .pol     = 0
    };

    MXC_TMR_Init(MXC_TMR0, &tmr_cfg, false);
    MXC_TMR_ClearFlags(MXC_TMR0);
    MXC_TMR_EnableInt(MXC_TMR0);

    NVIC_ClearPendingIRQ(TMR0_IRQn);
    NVIC_EnableIRQ(TMR0_IRQn);

    MXC_TMR_Start(MXC_TMR0);
}

int main(void)
{
    init_gpio();

    bool last_raw_pressed = (MXC_GPIO_InGet(SW_PORT, SW_PIN) == 0U);
    bool stable_pressed   = last_raw_pressed;
    uint32_t last_change_tick = 0;
    g_switch_pressed = stable_pressed;

    init_timer0();

    while (1) {
        /* Switch pressed pulls P2.11 LOW */
        bool raw_pressed = (MXC_GPIO_InGet(SW_PORT, SW_PIN) == 0U);
        uint32_t now = g_tick_count;

        if (raw_pressed != last_raw_pressed) {
            last_raw_pressed = raw_pressed;
            last_change_tick = now;
        } else if ((raw_pressed != stable_pressed) &&
                   ((now - last_change_tick) >= SW_DEBOUNCE_TICKS)) {
            stable_pressed = raw_pressed;
            g_switch_pressed = stable_pressed;
        }
    }
}