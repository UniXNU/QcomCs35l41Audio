/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Dual Cirrus Logic CS35L41 register programs, wire runner, DAI mode selector
 * (Secondary MI2S 1.536 MHz <-> Secondary TDM 6.144 MHz), and TLMM GPIO 68
 * handset/speaker route controller for SM8550 (fuxi).
 */
#include "QcomCs35l41.h"

typedef struct {
    QcomCs35l41Step *steps;
    unsigned count;
} Prog;

static void p_write(Prog *p, uint32_t reg, uint32_t value) {
    if (p->count < QCOM_CS35L41_MAX_STEPS) {
        p->steps[p->count++] = (QcomCs35l41Step){ CS35L41_STEP_WRITE, reg, 0u, value };
    }
}

static void p_update(Prog *p, uint32_t reg, uint32_t mask, uint32_t value) {
    if (p->count < QCOM_CS35L41_MAX_STEPS) {
        p->steps[p->count++] = (QcomCs35l41Step){ CS35L41_STEP_UPDATE, reg, mask, value & mask };
    }
}

static void p_read(Prog *p, uint32_t reg) {
    if (p->count < QCOM_CS35L41_MAX_STEPS) {
        p->steps[p->count++] = (QcomCs35l41Step){ CS35L41_STEP_READ, reg, 0u, 0u };
    }
}

static void p_delay(Prog *p, uint32_t ms) {
    if (p->count < QCOM_CS35L41_MAX_STEPS) {
        p->steps[p->count++] = (QcomCs35l41Step){ CS35L41_STEP_DELAY_MS, 0u, 0u, ms };
    }
}

static void p_unlock(Prog *p) {
    p_write(p, CS35L41_REG_TEST_KEY, 0x55u);
    p_write(p, CS35L41_REG_TEST_KEY, 0xAAu);
}

static void p_lock(Prog *p) {
    p_write(p, CS35L41_REG_TEST_KEY, 0xCCu);
    p_write(p, CS35L41_REG_TEST_KEY, 0x33u);
}

static uint32_t clamp_gain(uint32_t gain_idx) {
    return gain_idx > CS35L41_GAIN_MAX ? CS35L41_GAIN_MAX : gain_idx;
}

static void p_append_dai_mode(Prog *p, QcomCs35l41DaiMode mode) {
    const bool tdm = (mode == QCOM_CS35L41_DAI_TDM_4X32_24BIT_48K);
    const uint32_t slot_width = tdm ? 32u : 16u;
    const uint32_t asp_fmt = tdm ? 0u : 2u; /* 0 = DSP_A (1-bit sync delay), 2 = I2S */
    const uint32_t rx_wl = tdm ? 24u : 16u;
    const uint32_t pll_code = tdm ? CS35L41_PLL_CLK_6P144MHZ : CS35L41_PLL_CLK_1P536MHZ;
    const uint32_t fs_mon = tdm ? CS35L41_FS_MON_6P144MHZ : CS35L41_FS_MON_1P536MHZ;

    p_update(p, CS35L41_REG_SP_FORMAT, 0xFF000000u | 0x0755u, (slot_width << 24) | (asp_fmt << 8));
    p_update(p, CS35L41_REG_SP_RX_WL, 0x3Fu, rx_wl);
    p_update(p, CS35L41_REG_GLOBAL_CLK_CTRL, 0x1Fu, 0x03u); /* 48 kHz */

    p_update(p, CS35L41_REG_PLL_CLK_CTRL, 0x800u, 0x800u);
    p_update(p, CS35L41_REG_PLL_CLK_CTRL, 0x7E0u, pll_code << 5);
    p_update(p, CS35L41_REG_PLL_CLK_CTRL, 0x10u, 0u);
    p_update(p, CS35L41_REG_PLL_CLK_CTRL, 0x7u, 0u);
    p_update(p, CS35L41_REG_PLL_CLK_CTRL, 0x800u, 0u);
    p_update(p, CS35L41_REG_PLL_CLK_CTRL, 0x10u, 0x10u);
    p_write(p, CS35L41_REG_TST_FS_MON0, fs_mon);
}

unsigned qcom_cs35l41_init_program(QcomCs35l41Step *out, unsigned slot, uint32_t gain_idx) {
    if (!out) return 0u;
    Prog p = { out, 0u };
    const uint32_t gain = clamp_gain(gain_idx);

    /* Software reset + OTP boot settle + identity & boot status reads */
    p_write(&p, CS35L41_REG_SFT_RESET, 0x5A000000u);
    p_delay(&p, 20u);
    p_read(&p, CS35L41_REG_DEVID);
    p_read(&p, CS35L41_REG_REVID);
    p_read(&p, CS35L41_REG_IRQ1_STATUS4);
    p_read(&p, CS35L41_REG_IRQ1_STATUS3);

    /* Rev B0/B2 errata sequence + DSP1 held in bypass (pure ASP PCM path) */
    p_unlock(&p);
    p_write(&p, CS35L41_REG_VIMON_SPKMON_RESYNC, 0u);
    p_write(&p, CS35L41_REG_ERRATA_4310, 0u);
    p_write(&p, CS35L41_REG_VPVBST_FS_SEL, 0u);
    p_write(&p, CS35L41_REG_BSTCVRT_DCM_CTRL, 0x00000051u);
    p_write(&p, CS35L41_REG_DSP1_YM_ACCEL_PL0, 0u);
    p_write(&p, CS35L41_REG_DSP1_XM_ACCEL_PL0, 0u);
    p_write(&p, CS35L41_REG_PWR_CTRL2, 0u);
    p_write(&p, CS35L41_REG_AMP_GAIN_CTRL, 0u);
    p_write(&p, CS35L41_REG_ASP_TX3_SRC, 0u);
    p_write(&p, CS35L41_REG_ASP_TX4_SRC, 0u);
    p_write(&p, CS35L41_REG_DSP1_CCM_CORE_CTRL, 0u);
    p_lock(&p);

    /* Mask IRQ lines (status polled by driver) */
    p_write(&p, CS35L41_REG_IRQ1_MASK1, 0xFFFFFFFFu);
    p_write(&p, CS35L41_REG_IRQ1_MASK2, 0xFFFFFFFFu);
    p_write(&p, CS35L41_REG_IRQ1_MASK3, 0xFFFFFFFFu);
    p_write(&p, CS35L41_REG_IRQ1_MASK4, 0xFFFFFFFFu);

    /* Boost: 1000 nH, 15 uF, 4000 mA peak (K1=0x24, K2=0x24, SLOPE=0x75, LBST=0, IPK=0x40) */
    p_update(&p, CS35L41_REG_BSTCVRT_COEFF, 0xFFFFu, (0x24u << 8) | 0x24u);
    p_update(&p, CS35L41_REG_BSTCVRT_SLOPE_LBST, 0xFF03u, 0x75u << 8);
    p_update(&p, CS35L41_REG_BSTCVRT_PEAK_CUR, 0x7Fu,
             ((QCOM_CS35L41_BOOST_IPK_MA - 1600u) / 50u) + 0x10u);
    p_update(&p, CS35L41_REG_PWR_CTRL2, 0x30u, 2u << 4); /* BST_EN = internal boost */

    /* DT board settings: ASP SDOUT Hi-Z = 3, GPIO2 output src = 4 */
    p_update(&p, CS35L41_REG_SP_HIZ_CTRL, 0x3u, 0x3u);
    p_update(&p, CS35L41_REG_GPIO_PAD_CONTROL, 0x07000000u, 4u << 24);

    /* Default DAI format: I2S clock slave, 16-bit word length, 48 kHz, 1.536 MHz SCLK */
    p_append_dai_mode(&p, QCOM_CS35L41_DAI_I2S_16BIT_48K);

    /* Route DAC PCM1 from ASPRX1, select channel slot, set gain and 0 dB digital volume */
    p_update(&p, CS35L41_REG_DAC_PCM1_SRC, 0x7Fu, CS35L41_DAC_SRC_ASPRX1);
    p_update(&p, CS35L41_REG_SP_FRAME_RX_SLOT, 0x3Fu, slot & 0x3Fu);
    p_update(&p, CS35L41_REG_AMP_GAIN_CTRL, 0x3E0u, gain << 5);
    p_update(&p, CS35L41_REG_AMP_DIG_VOL_CTRL, 0x7FFu << 3, 0u);

    return p.count;
}

unsigned qcom_cs35l41_set_dai_mode_program(QcomCs35l41Step *out, QcomCs35l41DaiMode mode) {
    if (!out) return 0u;
    if (mode != QCOM_CS35L41_DAI_I2S_16BIT_48K && mode != QCOM_CS35L41_DAI_TDM_4X32_24BIT_48K) {
        return 0u;
    }
    Prog p = { out, 0u };
    p_append_dai_mode(&p, mode);
    return p.count;
}

unsigned qcom_cs35l41_power_up_program(QcomCs35l41Step *out, uint32_t gain_idx) {
    if (!out) return 0u;
    Prog p = { out, 0u };
    const uint32_t gain = clamp_gain(gain_idx);

    p_update(&p, CS35L41_REG_DAC_PCM1_SRC, 0x7Fu, CS35L41_DAC_SRC_ASPRX1);
    p_update(&p, CS35L41_REG_AMP_GAIN_CTRL, 0x3E0u, gain << 5);
    p_update(&p, CS35L41_REG_SP_ENABLES, 1u << 16, 1u << 16);
    p_unlock(&p);
    p_write(&p, CS35L41_REG_PUP_PDN_PATCH, 0x002F1AA0u);
    p_lock(&p);
    p_update(&p, CS35L41_REG_PWR_CTRL1, 1u, 1u);
    p_delay(&p, 5u);
    p_read(&p, CS35L41_REG_IRQ1_STATUS1);
    p_write(&p, CS35L41_REG_IRQ1_STATUS1, CS35L41_IRQ1_PUP_DONE);
    p_update(&p, CS35L41_REG_PWR_CTRL2, 1u, 1u);

    return p.count;
}

unsigned qcom_cs35l41_power_down_program(QcomCs35l41Step *out) {
    if (!out) return 0u;
    Prog p = { out, 0u };

    p_update(&p, CS35L41_REG_PWR_CTRL2, 1u, 0u);
    p_update(&p, CS35L41_REG_PWR_CTRL1, 1u, 0u);
    p_delay(&p, 5u);
    p_read(&p, CS35L41_REG_IRQ1_STATUS1);
    p_write(&p, CS35L41_REG_IRQ1_STATUS1, CS35L41_IRQ1_PDN_DONE);
    p_unlock(&p);
    p_write(&p, CS35L41_REG_PUP_PDN_PATCH, 0x002F1AA3u);
    p_lock(&p);
    p_update(&p, CS35L41_REG_SP_ENABLES, 1u << 16, 0u);

    return p.count;
}

unsigned qcom_cs35l41_set_gain_program(QcomCs35l41Step *out, uint32_t gain_idx) {
    if (!out) return 0u;
    Prog p = { out, 0u };
    const uint32_t gain = clamp_gain(gain_idx);
    p_update(&p, CS35L41_REG_DAC_PCM1_SRC, 0x7Fu, CS35L41_DAC_SRC_ASPRX1);
    p_update(&p, CS35L41_REG_AMP_GAIN_CTRL, 0x3E0u, gain << 5);
    return p.count;
}

unsigned qcom_cs35l41_status_program(QcomCs35l41Step *out) {
    if (!out) return 0u;
    Prog p = { out, 0u };
    p_read(&p, CS35L41_REG_IRQ1_STATUS1);
    p_read(&p, CS35L41_REG_IRQ1_STATUS3);
    p_write(&p, CS35L41_REG_IRQ1_STATUS1, 0xFFFFFFFFu);
    p_write(&p, CS35L41_REG_IRQ1_STATUS3, 0xFFFFFFFFu);
    return p.count;
}

static void be32_encode(uint8_t *dst, uint32_t v) {
    dst[0] = (uint8_t)(v >> 24);
    dst[1] = (uint8_t)(v >> 16);
    dst[2] = (uint8_t)(v >> 8);
    dst[3] = (uint8_t)v;
}

void qcom_cs35l41_run_start(QcomCs35l41Run *r, const QcomCs35l41Step *steps, unsigned count) {
    if (!r) return;
    r->steps = steps;
    r->count = count;
    r->index = 0u;
    r->phase = 0u;
    r->pending = 0u;
    r->read_count = 0u;
    for (unsigned i = 0u; i < 4u; ++i) r->reads[i] = 0u;
}

int qcom_cs35l41_run_next(QcomCs35l41Run *r, QcomCs35l41Action *a) {
    if (!r || !a) return CS35L41_ACT_FINISHED;
    a->length = 0u;
    a->read_length = 0u;
    a->delay_ms = 0u;
    if (r->index >= r->count || !r->steps) return CS35L41_ACT_FINISHED;

    const QcomCs35l41Step *s = &r->steps[r->index];
    if (r->phase == 4u) {
        be32_encode(a->bytes, s->reg);
        be32_encode(a->bytes + 4, r->pending);
        a->length = 8u;
        r->phase = 2u;
        return CS35L41_ACT_TRANSFER;
    }

    switch (s->op) {
    case CS35L41_STEP_DELAY_MS:
        a->delay_ms = s->value;
        r->index++;
        return CS35L41_ACT_WAIT;
    case CS35L41_STEP_WRITE:
        be32_encode(a->bytes, s->reg);
        be32_encode(a->bytes + 4, s->value);
        a->length = 8u;
        r->phase = 2u;
        return CS35L41_ACT_TRANSFER;
    case CS35L41_STEP_UPDATE:
    case CS35L41_STEP_READ:
        be32_encode(a->bytes, s->reg);
        a->length = 4u;
        a->read_length = 4u;
        r->phase = (s->op == CS35L41_STEP_UPDATE) ? 1u : 3u;
        return CS35L41_ACT_TRANSFER;
    default:
        r->index = r->count;
        return CS35L41_ACT_FINISHED;
    }
}

void qcom_cs35l41_run_result(QcomCs35l41Run *r, uint32_t value) {
    if (!r || r->index >= r->count || !r->steps) return;
    const QcomCs35l41Step *s = &r->steps[r->index];
    if (r->phase == 1u) {
        r->pending = (value & ~s->mask) | s->value;
        if (r->pending == value) {
            r->phase = 0u;
            r->index++;
        } else {
            r->phase = 4u;
        }
        return;
    }
    if (r->phase == 3u && r->read_count < 4u) {
        r->reads[r->read_count++] = value;
    }
    r->phase = 0u;
    r->index++;
}

static int exec_program(QcomCs35l41Controller *ctrl, unsigned amp,
                        const QcomCs35l41Step *steps, unsigned count,
                        QcomCs35l41Run *run_out) {
    QcomCs35l41Run run;
    qcom_cs35l41_run_start(&run, steps, count);
    const uint8_t addr = qcom_cs35l41_addr(amp);
    QcomCs35l41Action act;
    int kind;
    while ((kind = qcom_cs35l41_run_next(&run, &act)) != CS35L41_ACT_FINISHED) {
        if (kind == CS35L41_ACT_WAIT) {
            if (ctrl->ops.delay_ms) ctrl->ops.delay_ms(ctrl->ctx, act.delay_ms);
            continue;
        }
        uint8_t rx[4] = { 0u, 0u, 0u, 0u };
        const int rc = ctrl->ops.i2c_xfer(ctrl->ctx, addr, act.bytes, act.length,
                                          act.read_length ? rx : NULL, act.read_length);
        if (rc != 0) return rc;
        qcom_cs35l41_run_result(&run, act.read_length ? qcom_cs35l41_be32_decode(rx) : 0u);
    }
    if (run_out) *run_out = run;
    return 0;
}

static int set_rcv_gpio(QcomCs35l41Controller *ctrl, bool high) {
    if (!ctrl->ops.gpio_set) return -1;
    const int rc = ctrl->ops.gpio_set(ctrl->ctx, QCOM_CS35L41_RCV_SWITCH_GPIO, high);
    if (rc == 0) ctrl->rcv_gpio_high = high;
    return rc;
}

static int power_amp(QcomCs35l41Controller *ctrl, unsigned amp, bool on, uint32_t gain_idx) {
    QcomCs35l41Step steps[QCOM_CS35L41_MAX_STEPS];
    const uint32_t clamped = clamp_gain(gain_idx);
    if (!on) {
        if (!ctrl->amp_powered[amp]) return 0;
        const unsigned n = qcom_cs35l41_power_down_program(steps);
        const int rc = exec_program(ctrl, amp, steps, n, NULL);
        if (rc == 0) ctrl->amp_powered[amp] = false;
        return rc;
    }

    if (ctrl->amp_powered[amp]) {
        if (ctrl->amp_gain[amp] == clamped) return 0;
        const unsigned n = qcom_cs35l41_set_gain_program(steps, clamped);
        const int rc = exec_program(ctrl, amp, steps, n, NULL);
        if (rc == 0) ctrl->amp_gain[amp] = clamped;
        return rc;
    }

    const unsigned n = qcom_cs35l41_power_up_program(steps, clamped);
    const int rc = exec_program(ctrl, amp, steps, n, NULL);
    if (rc == 0) {
        ctrl->amp_powered[amp] = true;
        ctrl->amp_gain[amp] = clamped;
    }
    return rc;
}

int qcom_cs35l41_init(QcomCs35l41Controller *ctrl, const QcomCs35l41BusOps *ops, void *ctx) {
    if (!ctrl || !ops || !ops->i2c_xfer || !ops->gpio_set) return -1;

    for (size_t i = 0; i < sizeof(*ctrl); ++i) ((uint8_t *)ctrl)[i] = 0u;
    ctrl->ops = *ops;
    ctrl->ctx = ctx;

    /* Put receiver acoustic switch in default speaker state (GPIO 68 LOW) */
    int rc = set_rcv_gpio(ctrl, false);
    if (rc != 0) return rc;

    /* Pulse reset lines (GPIO 182 Top, GPIO 183 Bottom) low -> high */
    rc = ctrl->ops.gpio_set(ctrl->ctx, QCOM_CS35L41_RST_GPIO_TOP, false);
    if (rc != 0) return rc;
    rc = ctrl->ops.gpio_set(ctrl->ctx, QCOM_CS35L41_RST_GPIO_BOTTOM, false);
    if (rc != 0) return rc;
    if (ctrl->ops.delay_ms) ctrl->ops.delay_ms(ctrl->ctx, 2u);
    rc = ctrl->ops.gpio_set(ctrl->ctx, QCOM_CS35L41_RST_GPIO_TOP, true);
    if (rc != 0) return rc;
    rc = ctrl->ops.gpio_set(ctrl->ctx, QCOM_CS35L41_RST_GPIO_BOTTOM, true);
    if (rc != 0) return rc;
    if (ctrl->ops.delay_ms) ctrl->ops.delay_ms(ctrl->ctx, 2u);

    QcomCs35l41Step steps[QCOM_CS35L41_MAX_STEPS];
    for (unsigned amp = 0u; amp < QCOM_CS35L41_AMP_COUNT; ++amp) {
        const unsigned n = qcom_cs35l41_init_program(steps, qcom_cs35l41_slot(amp), CS35L41_GAIN_SPEAKER);
        QcomCs35l41Run run;
        rc = exec_program(ctrl, amp, steps, n, &run);
        if (rc != 0) return rc;
        ctrl->devid[amp] = run.reads[0];
        ctrl->revid[amp] = run.reads[1];
        ctrl->last_irq3[amp] = run.reads[3];
        ctrl->amp_gain[amp] = CS35L41_GAIN_SPEAKER;
        if (ctrl->devid[amp] != CS35L41_CHIP_ID) return -2;
    }

    ctrl->initialized = true;
    ctrl->route = QCOM_CS35L41_ROUTE_OFF;
    ctrl->dai_mode = QCOM_CS35L41_DAI_I2S_16BIT_48K;
    return 0;
}

int qcom_cs35l41_set_dai_mode(QcomCs35l41Controller *ctrl, QcomCs35l41DaiMode mode) {
    if (!ctrl || !ctrl->initialized) return -1;
    if (mode != QCOM_CS35L41_DAI_I2S_16BIT_48K && mode != QCOM_CS35L41_DAI_TDM_4X32_24BIT_48K) {
        return -1;
    }
    if (ctrl->dai_mode == mode) return 0;

    /* Power down both amps cleanly before modifying ASP format & PLL clock source. */
    int rc = power_amp(ctrl, QCOM_CS35L41_AMP_BOTTOM, false, CS35L41_GAIN_SPEAKER);
    if (rc != 0) return rc;
    rc = power_amp(ctrl, QCOM_CS35L41_AMP_TOP, false, CS35L41_GAIN_SPEAKER);
    if (rc != 0) return rc;
    ctrl->route = QCOM_CS35L41_ROUTE_OFF;

    QcomCs35l41Step steps[QCOM_CS35L41_MAX_STEPS];
    const unsigned n = qcom_cs35l41_set_dai_mode_program(steps, mode);
    for (unsigned amp = 0u; amp < QCOM_CS35L41_AMP_COUNT; ++amp) {
        rc = exec_program(ctrl, amp, steps, n, NULL);
        if (rc != 0) return rc;
    }
    ctrl->dai_mode = mode;
    return 0;
}

int qcom_cs35l41_set_route(QcomCs35l41Controller *ctrl, QcomCs35l41Route route) {
    if (!ctrl || !ctrl->initialized) return -1;
    if (ctrl->route == route) return 0;

    int rc = 0;
    switch (route) {
    case QCOM_CS35L41_ROUTE_OFF:
        rc = power_amp(ctrl, QCOM_CS35L41_AMP_BOTTOM, false, CS35L41_GAIN_SPEAKER);
        if (rc != 0) return rc;
        rc = power_amp(ctrl, QCOM_CS35L41_AMP_TOP, false, CS35L41_GAIN_SPEAKER);
        if (rc != 0) return rc;
        rc = set_rcv_gpio(ctrl, false);
        if (rc != 0) return rc;
        break;

    case QCOM_CS35L41_ROUTE_EARPIECE_HANDSET:
        /* Power down 0x40 Bottom first, drive TLMM GPIO 68 HIGH (rcv_gpio_high),
         * then enable 0x42 Top with PCM Source = ASP and AMP PCM Gain = 13. */
        rc = power_amp(ctrl, QCOM_CS35L41_AMP_BOTTOM, false, CS35L41_GAIN_SPEAKER);
        if (rc != 0) return rc;
        rc = set_rcv_gpio(ctrl, true);
        if (rc != 0) return rc;
        rc = power_amp(ctrl, QCOM_CS35L41_AMP_TOP, true, CS35L41_GAIN_HANDSET);
        if (rc != 0) return rc;
        break;

    case QCOM_CS35L41_ROUTE_SPEAKER_STEREO:
    case QCOM_CS35L41_ROUTE_SPEAKERPHONE:
        /* Drive TLMM GPIO 68 LOW (rcv_gpio_low), enable both 0x42 Top + 0x40 Bottom at full gain. */
        rc = set_rcv_gpio(ctrl, false);
        if (rc != 0) return rc;
        rc = power_amp(ctrl, QCOM_CS35L41_AMP_TOP, true, CS35L41_GAIN_SPEAKER);
        if (rc != 0) return rc;
        rc = power_amp(ctrl, QCOM_CS35L41_AMP_BOTTOM, true, CS35L41_GAIN_SPEAKER);
        if (rc != 0) return rc;
        break;

    default:
        return -1;
    }

    ctrl->route = route;
    return 0;
}

int qcom_cs35l41_read_status(QcomCs35l41Controller *ctrl, unsigned amp,
                             uint32_t *out_irq1, uint32_t *out_irq3) {
    if (!ctrl || !ctrl->initialized || amp >= QCOM_CS35L41_AMP_COUNT) return -1;
    QcomCs35l41Step steps[QCOM_CS35L41_MAX_STEPS];
    const unsigned n = qcom_cs35l41_status_program(steps);
    QcomCs35l41Run run;
    const int rc = exec_program(ctrl, amp, steps, n, &run);
    if (rc != 0) return rc;
    ctrl->last_irq1[amp] = run.reads[0];
    ctrl->last_irq3[amp] = run.reads[1];
    if (out_irq1) *out_irq1 = run.reads[0];
    if (out_irq3) *out_irq3 = run.reads[1];
    return 0;
}
