/*
 * NXP i.MX RT1062 peripheral models
 *
 * SPDX-License-Identifier: GPL-2.0-or-later
 */
#ifndef HW_ARM_IMXRT1062_H
#define HW_ARM_IMXRT1062_H

#include "hw/core/sysbus.h"
#include "hw/core/ptimer.h"
#include "chardev/char-fe.h"
#include "qom/object.h"

/* Clock controller: CCM, CCM_ANALOG/PMU/XTALOSC/TEMPMON page, DCDC */
#define TYPE_IMXRT_CCM "imxrt-ccm"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTCCMState, IMXRT_CCM)

struct IMXRTCCMState {
    SysBusDevice parent_obj;
    MemoryRegion ccm_mr, analog_mr, dcdc_mr;
    uint32_t ccm[0x100 / 4];
    uint32_t analog[0x300 / 4];
    uint32_t dcdc[0x10 / 4];
};

typedef enum {
    IMXRT_CLK_CPU,      /* AHB / core clock */
    IMXRT_CLK_IPG,
    IMXRT_CLK_PERCLK,   /* PIT and GPT */
} IMXRTClock;

uint32_t imxrt_ccm_get_hz(IMXRTCCMState *s, IMXRTClock clk);

/* GPIO */
#define TYPE_IMXRT_GPIO "imxrt-gpio"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTGPIOState, IMXRT_GPIO)

struct IMXRTGPIOState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    uint32_t dr, gdir, icr[2], imr, isr, edge_sel;
    uint32_t in;                /* level driven onto input pins */
    qemu_irq irq[2];            /* pins 0-15, pins 16-31 */
    qemu_irq out[32];
};

/* LPUART */
#define TYPE_IMXRT_LPUART "imxrt-lpuart"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTLPUARTState, IMXRT_LPUART)

#define IMXRT_LPUART_FIFO 4

struct IMXRTLPUARTState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    CharFrontend chr;
    qemu_irq irq;
    uint32_t global, pincfg, baud, stat, ctrl, match, modir, fifo, water;
    uint8_t rx[IMXRT_LPUART_FIFO];
    unsigned rx_count;
};

/* Periodic Interrupt Timer */
#define TYPE_IMXRT_PIT "imxrt-pit"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTPITState, IMXRT_PIT)

typedef struct IMXRTPITChannel {
    struct IMXRTPITState *pit;
    ptimer_state *timer;
    uint32_t ldval, tctrl, tflg;
} IMXRTPITChannel;

struct IMXRTPITState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    qemu_irq irq;
    IMXRTCCMState *ccm;
    uint32_t mcr;
    IMXRTPITChannel ch[4];
};

/* On-chip OTP fuses (read-only shadow registers) */
#define TYPE_IMXRT_OCOTP "imxrt-ocotp"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTOCOTPState, IMXRT_OCOTP)

struct IMXRTOCOTPState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    uint32_t regs[0x900 / 4];
    uint32_t serial;
};

/* Secure Non-Volatile Storage: only the real-time clock is modelled */
#define TYPE_IMXRT_SNVS "imxrt-snvs"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTSNVSState, IMXRT_SNVS)

struct IMXRTSNVSState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    uint32_t regs[0x200 / 4];
    int64_t srtc_offset;        /* in 1/32768 s, relative to the host RTC */
};

/* ADC: conversions finish at once and return a fixed mid-scale value */
#define TYPE_IMXRT_ADC "imxrt-adc"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTADCState, IMXRT_ADC)

struct IMXRTADCState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    uint32_t regs[0x60 / 4];
    bool coco;
};

/* FlexSPI controller; "flash" is the NOR flash contents, or NULL */
#define TYPE_IMXRT_FLEXSPI "imxrt-flexspi"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTFlexSPIState, IMXRT_FLEXSPI)

struct IMXRTFlexSPIState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    MemoryRegion *flash;
    uint32_t regs[0x400 / 4];
    uint8_t cmd;
    bool writing;
    uint32_t data_len, data_want, rx_len;
    uint8_t data[4096];
};

#endif
