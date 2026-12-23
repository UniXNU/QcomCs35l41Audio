/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Dual Cirrus Logic CS35L41 speaker/earpiece amplifier driver for SM8550 (fuxi).
 * Hardware topology (verified from live Xiaomi 13 DTBO/DT & odm mixer_paths_overlay_static.xml):
 *   - I2C control bus:                QUP2 SE0 @ 0x00880000 (SDA GPIO 0, SCL GPIO 1)
 *   - Secondary LPAIF I2S/TDM bus:    GPIO 121..124 (tdm1_{clk,din,ws,dout} -> i2s1_{sck,data0,ws,data1})
 *   - Amp 0 ("T", Top/Left/Receiver): I2C 0x42, RST GPIO 182 (0xb6), IRQ GPIO 98 (0x62), slot 0
 *   - Amp 1 ("B", Bottom/Right):      I2C 0x40, RST GPIO 183 (0xb7), IRQ GPIO 99 (0x63), slot 1
 *   - Receiver acoustic switch:       TLMM GPIO 68 (pinctrl rcv_gpio_high = HIGH earpiece,
 *                                     rcv_gpio_low = LOW speaker)
 *   - Internal boost:                 1000 nH inductor, 15 uF cap, 4000 mA peak current
 *   - DAI modes supported:
 *       * Secondary MI2S: 48 kHz, 16-bit slot/WL, I2S fmt=2, 1.536 MHz SCLK (PLL code 0x1B)
 *       * Secondary TDM:  48 kHz, 4x32-bit slots, 24-bit WL, DSP_A fmt=0, 6.144 MHz SCLK (PLL code 0x28)
 */
#ifndef QCOM_CS35L41_H
#define QCOM_CS35L41_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Board hardware topology constants */
#define QCOM_CS35L41_I2C_SE_BASE        0x00880000ULL /* QUP2 SE0 */
#define QCOM_CS35L41_I2C_SDA_GPIO       0u
#define QCOM_CS35L41_I2C_SCL_GPIO       1u
#define QCOM_CS35L41_MI2S_GPIO_FIRST    121u
#define QCOM_CS35L41_MI2S_GPIO_COUNT    4u            /* GPIO 121..124 (i2s1_sck/data0/ws/data1) */

#define QCOM_CS35L41_AMP_TOP            0u            /* Top / Left / Receiver ("T") */
#define QCOM_CS35L41_AMP_BOTTOM         1u            /* Bottom / Right ("B") */
#define QCOM_CS35L41_AMP_COUNT          2u

#define QCOM_CS35L41_ADDR_TOP           0x42u
#define QCOM_CS35L41_ADDR_BOTTOM        0x40u
#define QCOM_CS35L41_RST_GPIO_TOP       182u
#define QCOM_CS35L41_RST_GPIO_BOTTOM    183u
#define QCOM_CS35L41_IRQ_GPIO_TOP       98u
#define QCOM_CS35L41_IRQ_GPIO_BOTTOM    99u
#define QCOM_CS35L41_RCV_SWITCH_GPIO    68u           /* rcv_gpio_high (HIGH) / rcv_gpio_low (LOW) */

#define QCOM_CS35L41_BOOST_IND_NH       1000u
#define QCOM_CS35L41_BOOST_CAP_UF       15u
#define QCOM_CS35L41_BOOST_IPK_MA       4000u

/* CS35L41 32-bit register addresses (big-endian on I2C wire) */
#define CS35L41_REG_DEVID               0x00000000u
#define CS35L41_REG_REVID               0x00000004u
#define CS35L41_REG_OTPID               0x00000010u
#define CS35L41_REG_SFT_RESET           0x00000020u
#define CS35L41_REG_TEST_KEY            0x00000040u
#define CS35L41_REG_PWR_CTRL1           0x00002014u
#define CS35L41_REG_PWR_CTRL2           0x00002018u
#define CS35L41_REG_PWR_CTRL3           0x0000201Cu
#define CS35L41_REG_PROTECT_REL_ERR_IGN 0x00002034u
#define CS35L41_REG_PUP_PDN_PATCH       0x00002084u
#define CS35L41_REG_GPIO_PAD_CONTROL    0x0000242Cu
#define CS35L41_REG_PWRMGT_STS          0x00002908u
#define CS35L41_REG_PLL_CLK_CTRL        0x00002C04u
#define CS35L41_REG_GLOBAL_CLK_CTRL     0x00002C0Cu
#define CS35L41_REG_TST_FS_MON0         0x00002D10u
#define CS35L41_REG_BSTCVRT_PEAK_CUR    0x00003808u
#define CS35L41_REG_BSTCVRT_COEFF       0x00003810u
#define CS35L41_REG_BSTCVRT_SLOPE_LBST  0x00003814u
#define CS35L41_REG_BSTCVRT_DCM_CTRL    0x0000381Cu
#define CS35L41_REG_VIMON_SPKMON_RESYNC 0x00004100u
#define CS35L41_REG_ERRATA_4310         0x00004310u
#define CS35L41_REG_VPVBST_FS_SEL       0x00004400u
#define CS35L41_REG_SP_ENABLES          0x00004800u
#define CS35L41_REG_SP_FORMAT           0x00004808u
#define CS35L41_REG_SP_HIZ_CTRL         0x0000480Cu
#define CS35L41_REG_SP_FRAME_RX_SLOT    0x00004820u
#define CS35L41_REG_SP_RX_WL            0x00004840u
#define CS35L41_REG_DAC_PCM1_SRC        0x00004C00u
#define CS35L41_REG_ASP_TX3_SRC         0x00004C28u
#define CS35L41_REG_ASP_TX4_SRC         0x00004C2Cu
#define CS35L41_REG_AMP_DIG_VOL_CTRL    0x00006000u
#define CS35L41_REG_AMP_GAIN_CTRL       0x00006C04u
#define CS35L41_REG_IRQ1_STATUS1        0x00010010u
#define CS35L41_REG_IRQ1_STATUS3        0x00010018u
#define CS35L41_REG_IRQ1_STATUS4        0x0001001Cu
#define CS35L41_REG_IRQ1_MASK1          0x00010110u
#define CS35L41_REG_IRQ1_MASK2          0x00010114u
#define CS35L41_REG_IRQ1_MASK3          0x00010118u
#define CS35L41_REG_IRQ1_MASK4          0x0001011Cu
#define CS35L41_REG_DSP1_CCM_CORE_CTRL  0x02BC1000u
#define CS35L41_REG_DSP1_XM_ACCEL_PL0   0x02BC2020u
#define CS35L41_REG_DSP1_YM_ACCEL_PL0   0x02BC20E0u

/* Chip ID and status bitfields */
#define CS35L41_CHIP_ID                 0x00035A40u
#define CS35L41_OTP_BOOT_DONE           0x00000002u   /* IRQ1_STATUS4 */
#define CS35L41_OTP_BOOT_ERR            0x80000000u   /* IRQ1_STATUS3 */
#define CS35L41_IRQ1_PUP_DONE           0x01000000u   /* IRQ1_STATUS1 */
#define CS35L41_IRQ1_PDN_DONE           0x00800000u   /* IRQ1_STATUS1 */
#define CS35L41_IRQ3_PLL_LOCK           0x00000002u   /* IRQ1_STATUS3 */
#define CS35L41_IRQ1_ERROR_MASK         0x800281C0u

/* PLL reference clock codes & FS monitor thresholds (from cs35l41_pll_sysclk / cs35l41_fs_mon) */
#define CS35L41_PLL_CLK_1P536MHZ        0x1Bu         /* 1.536 MHz SCLK (48 kHz 2x16-bit I2S) */
#define CS35L41_PLL_CLK_6P144MHZ        0x28u         /* 6.144 MHz SCLK (48 kHz 4x32-bit TDM) */
#define CS35L41_FS_MON_1P536MHZ         (52u | (84u << 12))
#define CS35L41_FS_MON_6P144MHZ         (16u | (24u << 12))

/* PCM source and analog gain settings (from odm mixer_paths_overlay_static.xml) */
#define CS35L41_DAC_SRC_ASPRX1          0x08u         /* PCM Source = ASP */
#define CS35L41_GAIN_SPEAKER            18u           /* T/B AMP PCM Gain = 18 (18.5 dB) */
#define CS35L41_GAIN_HANDSET            13u           /* T AMP PCM Gain = 13 (13.5 dB) */
#define CS35L41_GAIN_MAX                20u

typedef enum {
    QCOM_CS35L41_ROUTE_OFF = 0,
    QCOM_CS35L41_ROUTE_SPEAKER_STEREO = 1,
    QCOM_CS35L41_ROUTE_EARPIECE_HANDSET = 2,
    QCOM_CS35L41_ROUTE_SPEAKERPHONE = 3,
} QcomCs35l41Route;

typedef enum {
    QCOM_CS35L41_DAI_I2S_16BIT_48K = 0,       /* Secondary MI2S: I2S fmt=2, 16b slot/WL, 1.536 MHz */
    QCOM_CS35L41_DAI_TDM_4X32_24BIT_48K = 1,  /* Stock fuxi TDM: DSP_A fmt=0, 32b slot, 24b WL, 6.144 MHz */
} QcomCs35l41DaiMode;

enum {
    CS35L41_STEP_WRITE = 1,
    CS35L41_STEP_UPDATE = 2,
    CS35L41_STEP_READ = 3,
    CS35L41_STEP_DELAY_MS = 4,
};

typedef struct {
    uint8_t op;
    uint32_t reg;
    uint32_t mask;
    uint32_t value;
} QcomCs35l41Step;

#define QCOM_CS35L41_MAX_STEPS          48u

typedef struct {
    const QcomCs35l41Step *steps;
    unsigned count;
    unsigned index;
    uint8_t phase;
    uint32_t pending;
    uint32_t reads[4];
    unsigned read_count;
} QcomCs35l41Run;

enum {
    CS35L41_ACT_TRANSFER = 1,
    CS35L41_ACT_WAIT = 2,
    CS35L41_ACT_FINISHED = 3,
};

typedef struct {
    uint8_t bytes[8];
    uint32_t length;
    uint32_t read_length;
    uint32_t delay_ms;
} QcomCs35l41Action;

/* Low-level transport hooks supplied by the board/kernel I2C & TLMM driver. */
typedef struct {
    /* Performs an I2C write (read_len == 0) or write-then-read (read_len == 4). Returns 0 on success. */
    int (*i2c_xfer)(void *ctx, uint8_t addr, const uint8_t *tx, uint32_t tx_len,
                    uint8_t *rx, uint32_t rx_len);
    /* Drives a TLMM GPIO pin high (level != 0) or low (level == 0). Returns 0 on success. */
    int (*gpio_set)(void *ctx, uint32_t gpio, bool high);
    /* Sleeps for ms milliseconds. Optional (may be NULL in tests). */
    void (*delay_ms)(void *ctx, uint32_t ms);
} QcomCs35l41BusOps;

typedef struct {
    QcomCs35l41BusOps ops;
    void *ctx;
    bool initialized;
    bool rcv_gpio_high;
    QcomCs35l41Route route;
    QcomCs35l41DaiMode dai_mode;
    bool amp_powered[QCOM_CS35L41_AMP_COUNT];
    uint32_t amp_gain[QCOM_CS35L41_AMP_COUNT];
    uint32_t devid[QCOM_CS35L41_AMP_COUNT];
    uint32_t revid[QCOM_CS35L41_AMP_COUNT];
    uint32_t last_irq1[QCOM_CS35L41_AMP_COUNT];
    uint32_t last_irq3[QCOM_CS35L41_AMP_COUNT];
} QcomCs35l41Controller;

static inline uint8_t qcom_cs35l41_addr(unsigned amp) {
    return amp == QCOM_CS35L41_AMP_TOP ? QCOM_CS35L41_ADDR_TOP : QCOM_CS35L41_ADDR_BOTTOM;
}

static inline unsigned qcom_cs35l41_slot(unsigned amp) {
    return amp == QCOM_CS35L41_AMP_TOP ? 0u : 1u;
}

static inline uint32_t qcom_cs35l41_be32_decode(const uint8_t b[4]) {
    return ((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) |
           ((uint32_t)b[2] << 8) | (uint32_t)b[3];
}

/* Program builders */
unsigned qcom_cs35l41_init_program(QcomCs35l41Step *out, unsigned slot, uint32_t gain_idx);
unsigned qcom_cs35l41_set_dai_mode_program(QcomCs35l41Step *out, QcomCs35l41DaiMode mode);
unsigned qcom_cs35l41_power_up_program(QcomCs35l41Step *out, uint32_t gain_idx);
unsigned qcom_cs35l41_power_down_program(QcomCs35l41Step *out);
unsigned qcom_cs35l41_set_gain_program(QcomCs35l41Step *out, uint32_t gain_idx);
unsigned qcom_cs35l41_status_program(QcomCs35l41Step *out);

/* Step runner */
void qcom_cs35l41_run_start(QcomCs35l41Run *r, const QcomCs35l41Step *steps, unsigned count);
int qcom_cs35l41_run_next(QcomCs35l41Run *r, QcomCs35l41Action *a);
void qcom_cs35l41_run_result(QcomCs35l41Run *r, uint32_t value);

/* High-level dual-amp, DAI mode & GPIO 68 route controller */
int qcom_cs35l41_init(QcomCs35l41Controller *ctrl, const QcomCs35l41BusOps *ops, void *ctx);
int qcom_cs35l41_set_dai_mode(QcomCs35l41Controller *ctrl, QcomCs35l41DaiMode mode);
int qcom_cs35l41_set_route(QcomCs35l41Controller *ctrl, QcomCs35l41Route route);
int qcom_cs35l41_read_status(QcomCs35l41Controller *ctrl, unsigned amp,
                             uint32_t *out_irq1, uint32_t *out_irq3);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_CS35L41_H */
