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
#include "hw/sd/sd.h"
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

/* uSDHC SD host controller */
#define TYPE_IMXRT_USDHC "imxrt-usdhc"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTUSDHCState, IMXRT_USDHC)

struct IMXRTUSDHCState {
    SysBusDevice parent_obj;
    MemoryRegion mr;
    qemu_irq irq;
    SDBus sdbus;
    QEMUTimer *data_timer;
    uint32_t regs[0x100 / 4];   /* registers with no behaviour */
    uint32_t dsaddr, blkattr, cmdarg, xfertyp, cmdrsp[4];
    uint32_t proctl, sysctl, irqstat, irqstaten, irqsigen, wml, mix_ctrl;
    uint32_t deferred_irqstat;
    int xfer;                   /* programmed I/O transfer in progress */
    bool paused, counted;
    uint32_t blocks_left, fifo_pos;
    uint8_t fifo[4096];
};

/*
 * USB OTG controller in device mode, with its PHY.
 *
 * The controller side follows the hardware's queue head / transfer
 * descriptor interface. There is no bus: a built-in host (imxrt_usb_host.c)
 * enumerates the guest's device and connects its functions to backends.
 */
#define TYPE_IMXRT_USB "imxrt-usb"
OBJECT_DECLARE_SIMPLE_TYPE(IMXRTUSBState, IMXRT_USB)

#define IMXRT_USB_EPS       8
#define IMXRT_USB_SERIALS   3
#define IMXRT_USB_MAX_PKT   1024

typedef struct IMXRTUSBEndpoint {
    uint8_t addr;               /* bEndpointAddress, 0 if unused */
    uint16_t max_packet;
} IMXRTUSBEndpoint;

typedef struct IMXRTUSBSerial {
    struct IMXRTUSBState *usb;
    CharFrontend chr;
    uint8_t comm_iface;
    IMXRTUSBEndpoint in, out;
} IMXRTUSBSerial;

typedef struct IMXRTUSBHost {
    bool attached, configured;
    bool debug;                 /* log enumeration progress */
    QEMUTimer *attach_timer, *work_timer;

    /* control transfer in progress on endpoint 0 */
    int ctrl_state;
    uint8_t setup[8];
    uint8_t ctrl_buf[1024];
    uint32_t ctrl_len, ctrl_done;

    int enum_step, enum_sub;
    uint8_t dev_desc[18];
    uint8_t cfg_desc[1024];
    uint32_t cfg_len;

    IMXRTUSBSerial serial[IMXRT_USB_SERIALS];
    int num_serial;
} IMXRTUSBHost;

struct IMXRTUSBState {
    SysBusDevice parent_obj;
    MemoryRegion mr, phy_mr;
    qemu_irq irq;
    uint32_t regs[0x200 / 4];
    uint32_t phy[0x100 / 4];
    uint32_t td_done[IMXRT_USB_EPS][2]; /* progress in the current dTD */
    QEMUTimer *gpt[2];
    IMXRTUSBHost host;
};

/* Controller services used by the host side */
bool imxrt_usb_ep_primed(IMXRTUSBState *s, int ep, bool in);
void imxrt_usb_bus_reset(IMXRTUSBState *s);
void imxrt_usb_send_setup(IMXRTUSBState *s, const uint8_t *setup);
/* Move one packet; returns its length, or -1 if the endpoint would NAK. */
int imxrt_usb_packet_in(IMXRTUSBState *s, int ep, uint8_t *buf, int size);
int imxrt_usb_packet_out(IMXRTUSBState *s, int ep, const uint8_t *buf,
                         int len);

/* Host side hooks called by the controller */
void imxrt_usb_host_init(IMXRTUSBState *s);
void imxrt_usb_host_realize(IMXRTUSBState *s);
void imxrt_usb_host_reset(IMXRTUSBState *s);
void imxrt_usb_host_run_stop(IMXRTUSBState *s, bool run);
void imxrt_usb_host_kick(IMXRTUSBState *s);
void imxrt_usb_host_stalled(IMXRTUSBState *s);

#endif
