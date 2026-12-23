/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Comprehensive C11 host unit tests for QcomCs35l41Audio:
 *  - CS35L41 register programming, boost (1000 nH / 15 uF / 4000 mA), PLL, slot mapping
 *  - TLMM GPIO 68 handset (HIGH) vs speaker/speakerphone (LOW) route transitions
 *  - Earpiece gain (13, 0x42 only, 0x40 off) vs speaker/speakerphone gain (18, 0x42 + 0x40)
 *  - Normal NativeIOA2Audio endpoint callbacks (Speaker, Receiver, Mic)
 *  - Cellular voice call phases (LOCAL_RINGBACK -> EARLY_MEDIA -> DUPLEX -> IDLE)
 *  - Dual-SIM VSID binding (0x11c05000 / 0x11dc5000) & APM SET_CFG (0x080011bc / 0x08001310 / 0x0800116b)
 *  - Live mid-call handset <-> speakerphone switching without dropping VCPM voice graphs
 *  - Local 48 kHz 450 Hz ringback tone cadence, amplitude bounds, and __udivti3 math
 */
#include "QcomCs35l41.h"
#include "QcomFuxiAudioRt.h"
#include "QcomVoiceRingback.h"

#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

typedef struct {
    uint32_t reg;
    uint32_t val;
} RegEntry;

typedef struct {
    RegEntry regs[128];
    unsigned count;
} MockAmpRegs;

typedef struct {
    MockAmpRegs amp[2];
    bool gpio_level[256];
    uint32_t gpio_transitions[256];
    uint32_t delay_total_ms;
    uint32_t i2c_xfers;
    bool inject_bad_devid;
} MockHw;

static uint32_t mock_reg_get(const MockAmpRegs *a, uint32_t reg) {
    for (unsigned i = 0u; i < a->count; ++i) {
        if (a->regs[i].reg == reg) return a->regs[i].val;
    }
    return 0u;
}

static void mock_reg_set(MockAmpRegs *a, uint32_t reg, uint32_t val) {
    for (unsigned i = 0u; i < a->count; ++i) {
        if (a->regs[i].reg == reg) {
            a->regs[i].val = val;
            return;
        }
    }
    assert(a->count < 128u);
    a->regs[a->count].reg = reg;
    a->regs[a->count].val = val;
    a->count++;
}

static void mock_hw_init(MockHw *hw) {
    memset(hw, 0, sizeof(*hw));
    for (unsigned i = 0u; i < 2u; ++i) {
        mock_reg_set(&hw->amp[i], CS35L41_REG_DEVID, CS35L41_CHIP_ID);
        mock_reg_set(&hw->amp[i], CS35L41_REG_REVID, 0x000000B2u);
        mock_reg_set(&hw->amp[i], CS35L41_REG_IRQ1_STATUS1, CS35L41_IRQ1_PUP_DONE);
        mock_reg_set(&hw->amp[i], CS35L41_REG_IRQ1_STATUS3, CS35L41_IRQ3_PLL_LOCK);
        mock_reg_set(&hw->amp[i], CS35L41_REG_IRQ1_STATUS4, CS35L41_OTP_BOOT_DONE);
    }
}

static int mock_i2c_xfer(void *ctx, uint8_t addr, const uint8_t *tx, uint32_t tx_len,
                         uint8_t *rx, uint32_t rx_len) {
    MockHw *hw = (MockHw *)ctx;
    hw->i2c_xfers++;
    unsigned idx = 0u;
    if (addr == QCOM_CS35L41_ADDR_TOP) {
        idx = QCOM_CS35L41_AMP_TOP;
    } else if (addr == QCOM_CS35L41_ADDR_BOTTOM) {
        idx = QCOM_CS35L41_AMP_BOTTOM;
    } else {
        return -1;
    }

    assert(tx_len == 4u || tx_len == 8u);
    const uint32_t reg = qcom_cs35l41_be32_decode(tx);

    if (rx_len == 4u) {
        assert(tx_len == 4u && rx != NULL);
        uint32_t val = mock_reg_get(&hw->amp[idx], reg);
        if (reg == CS35L41_REG_DEVID && hw->inject_bad_devid) val = 0xDEADBEEFu;
        rx[0] = (uint8_t)(val >> 24);
        rx[1] = (uint8_t)(val >> 16);
        rx[2] = (uint8_t)(val >> 8);
        rx[3] = (uint8_t)val;
        return 0;
    }

    assert(tx_len == 8u && rx_len == 0u);
    const uint32_t val = qcom_cs35l41_be32_decode(tx + 4);
    mock_reg_set(&hw->amp[idx], reg, val);
    return 0;
}

static int mock_gpio_set(void *ctx, uint32_t gpio, bool high) {
    MockHw *hw = (MockHw *)ctx;
    assert(gpio < 256u);
    hw->gpio_level[gpio] = high;
    hw->gpio_transitions[gpio]++;
    return 0;
}

static void mock_delay_ms(void *ctx, uint32_t ms) {
    MockHw *hw = (MockHw *)ctx;
    hw->delay_total_ms += ms;
}

/* Captured GPR packets & mic state */
typedef struct {
    uint32_t opcode;
    uint32_t len;
    uint32_t iid;
    uint32_t pid;
    uint32_t arg0;
    uint32_t arg1;
    uint32_t raw[32];
} CapturedGpr;

typedef struct {
    CapturedGpr pkts[128];
    unsigned count;
    bool mic_enabled;
    uint32_t mic_mask;
    unsigned mic_calls;
} MockTransport;

static uint32_t le32(const uint8_t *p) {
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24);
}

static int mock_gpr_send(void *ctx, const uint8_t *pkt, uint32_t len) {
    MockTransport *t = (MockTransport *)ctx;
    assert(len >= QCOM_GPR_HEADER_BYTES && len <= 128u && (len & 3u) == 0u);
    assert(t->count < 128u);
    CapturedGpr *c = &t->pkts[t->count++];
    memset(c, 0, sizeof(*c));
    c->len = len;
    c->opcode = le32(pkt + 20u);
    for (uint32_t i = 0u; i < len / 4u && i < 32u; ++i) {
        c->raw[i] = le32(pkt + i * 4u);
    }
    /* APM in-band header starts at offset 24 (16 bytes), then param header at offset 40 */
    if (len >= 64u) {
        c->iid = le32(pkt + 40u);
        c->pid = le32(pkt + 44u);
        c->arg0 = le32(pkt + 56u);
        c->arg1 = le32(pkt + 60u);
    }
    return 0;
}

static int mock_mic_set(void *ctx, bool enabled, uint32_t mask) {
    MockTransport *t = (MockTransport *)ctx;
    t->mic_enabled = enabled;
    t->mic_mask = mask;
    t->mic_calls++;
    return 0;
}

static void test_cs35l41_init_and_routes(void) {
    MockHw hw;
    mock_hw_init(&hw);
    const QcomCs35l41BusOps ops = { mock_i2c_xfer, mock_gpio_set, mock_delay_ms };
    QcomCs35l41Controller ctrl;

    /* Bad DEVID must be rejected */
    hw.inject_bad_devid = true;
    assert(qcom_cs35l41_init(&ctrl, &ops, &hw) == -2);
    hw.inject_bad_devid = false;

    /* Clean init */
    mock_hw_init(&hw);
    assert(qcom_cs35l41_init(&ctrl, &ops, &hw) == 0);
    assert(ctrl.initialized);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_OFF);
    assert(!ctrl.rcv_gpio_high);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(hw.gpio_level[QCOM_CS35L41_RST_GPIO_TOP]);
    assert(hw.gpio_level[QCOM_CS35L41_RST_GPIO_BOTTOM]);
    assert(ctrl.devid[0] == CS35L41_CHIP_ID && ctrl.devid[1] == CS35L41_CHIP_ID);

    /* Verify boost (1000 nH / 15 uF / 4000 mA), PLL, slot mapping, ASPRX1 on both amps */
    for (unsigned i = 0u; i < 2u; ++i) {
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_BSTCVRT_COEFF) & 0xFFFFu) == 0x2424u);
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_BSTCVRT_SLOPE_LBST) & 0xFF03u) == (0x75u << 8));
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_BSTCVRT_PEAK_CUR) & 0x7Fu) == 0x40u);
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_DAC_PCM1_SRC) & 0x7Fu) == CS35L41_DAC_SRC_ASPRX1);
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_SP_FRAME_RX_SLOT) & 0x3Fu) == qcom_cs35l41_slot(i));
        assert((mock_reg_get(&hw.amp[i], CS35L41_REG_PWR_CTRL2) & 1u) == 0u);
    }

    /* Route: SPEAKER_STEREO -> GPIO 68 LOW, 0x42 + 0x40 powered at gain 18 */
    assert(qcom_cs35l41_set_route(&ctrl, QCOM_CS35L41_ROUTE_SPEAKER_STEREO) == 0);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.amp_powered[QCOM_CS35L41_AMP_TOP] && ctrl.amp_powered[QCOM_CS35L41_AMP_BOTTOM]);
    assert(ctrl.amp_gain[QCOM_CS35L41_AMP_TOP] == CS35L41_GAIN_SPEAKER);
    assert(ctrl.amp_gain[QCOM_CS35L41_AMP_BOTTOM] == CS35L41_GAIN_SPEAKER);
    assert(((mock_reg_get(&hw.amp[0], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 18u);
    assert(((mock_reg_get(&hw.amp[1], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 18u);
    assert((mock_reg_get(&hw.amp[0], CS35L41_REG_PWR_CTRL2) & 1u) == 1u);
    assert((mock_reg_get(&hw.amp[1], CS35L41_REG_PWR_CTRL2) & 1u) == 1u);

    /* Route: EARPIECE_HANDSET -> 0x40 Bottom OFF, GPIO 68 HIGH, 0x42 Top ON at gain 13 & ASP */
    assert(qcom_cs35l41_set_route(&ctrl, QCOM_CS35L41_ROUTE_EARPIECE_HANDSET) == 0);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.rcv_gpio_high);
    assert(ctrl.amp_powered[QCOM_CS35L41_AMP_TOP]);
    assert(!ctrl.amp_powered[QCOM_CS35L41_AMP_BOTTOM]);
    assert((mock_reg_get(&hw.amp[1], CS35L41_REG_PWR_CTRL2) & 1u) == 0u);
    assert((mock_reg_get(&hw.amp[0], CS35L41_REG_PWR_CTRL2) & 1u) == 1u);
    assert((mock_reg_get(&hw.amp[0], CS35L41_REG_DAC_PCM1_SRC) & 0x7Fu) == CS35L41_DAC_SRC_ASPRX1);
    assert(((mock_reg_get(&hw.amp[0], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 13u);

    /* Route: SPEAKERPHONE -> GPIO 68 LOW, both 0x42 + 0x40 ON at gain 18 */
    assert(qcom_cs35l41_set_route(&ctrl, QCOM_CS35L41_ROUTE_SPEAKERPHONE) == 0);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.amp_powered[QCOM_CS35L41_AMP_TOP] && ctrl.amp_powered[QCOM_CS35L41_AMP_BOTTOM]);
    assert(((mock_reg_get(&hw.amp[0], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 18u);
    assert(((mock_reg_get(&hw.amp[1], CS35L41_REG_AMP_GAIN_CTRL) >> 5) & 0x1Fu) == 18u);

    /* Status check */
    uint32_t irq1 = 0u, irq3 = 0u;
    assert(qcom_cs35l41_read_status(&ctrl, QCOM_CS35L41_AMP_TOP, &irq1, &irq3) == 0);
    assert((irq3 & CS35L41_IRQ3_PLL_LOCK) != 0u);

    /* Route: OFF */
    assert(qcom_cs35l41_set_route(&ctrl, QCOM_CS35L41_ROUTE_OFF) == 0);
    assert(!ctrl.amp_powered[0] && !ctrl.amp_powered[1]);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
}

static void test_normal_pcm_and_voice_vcpm(void) {
    MockHw hw;
    mock_hw_init(&hw);
    const QcomCs35l41BusOps bus_ops = { mock_i2c_xfer, mock_gpio_set, mock_delay_ms };
    QcomCs35l41Controller ctrl;
    assert(qcom_cs35l41_init(&ctrl, &bus_ops, &hw) == 0);

    MockTransport tr;
    memset(&tr, 0, sizeof(tr));
    const QcomFuxiAudioTransportOps tr_ops = { mock_gpr_send, mock_mic_set };
    QcomFuxiAudioRt rt;
    assert(qcom_fuxi_audio_rt_init(&rt, &ctrl, &tr_ops, &tr, 0x2001u) == 0);

    /* 1. NativeIOA2Audio Receiver endpoint active -> earpiece (GPIO 68 HIGH, 0x42 gain 13) */
    assert(qcom_fuxi_audio_on_endpoint_active(&rt, QCOM_FUXI_EP_RECEIVER, true) == 0);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_EARPIECE_HANDSET);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(rt.pcm_play_open && rt.pcm_play_started);

    /* 2. NativeIOA2Audio Mic endpoint active -> AMIC1 enabled */
    assert(qcom_fuxi_audio_on_endpoint_active(&rt, QCOM_FUXI_EP_MIC, true) == 0);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_AMIC1);
    assert(rt.pcm_cap_open && rt.pcm_cap_started);

    /* Stop Receiver + Mic -> amps & mic off */
    assert(qcom_fuxi_audio_on_endpoint_active(&rt, QCOM_FUXI_EP_RECEIVER, false) == 0);
    assert(qcom_fuxi_audio_on_endpoint_active(&rt, QCOM_FUXI_EP_MIC, false) == 0);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_OFF);
    assert(!tr.mic_enabled);

    /* 3. Cellular Voice Call: LOCAL_RINGBACK on SIM 1 -> earpiece (0x42 + GPIO 68 HIGH) + ringback audio */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_LOCAL_RINGBACK, 0u, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(rt.voice_phase == VOICE_PHASE_LOCAL_RINGBACK);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_EARPIECE_HANDSET);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(rt.voice_mic_muted);

    /* Render local ringback period and verify non-zero tone within safe earpiece bounds */
    int16_t period[480 * 2];
    qcom_fuxi_audio_render_period(&rt, NULL, 1u, 4096u, 0u, 32768u, period, 480u);
    qcom_fuxi_audio_render_period(&rt, NULL, 1u, 4096u, 0u, 32768u, period, 480u);
    int32_t peak = 0;
    for (unsigned i = 0u; i < 480u; ++i) {
        assert(period[i * 2u] == period[i * 2u + 1u]);
        int32_t a = period[i * 2u] < 0 ? -period[i * 2u] : period[i * 2u];
        if (a > peak) peak = a;
    }
    assert(peak > 1000 && peak <= (int32_t)QCOM_RINGBACK_PEAK_I16);

    /* 4. EARLY_MEDIA on SIM 1 -> RX-only VCPM graph, mic muted */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_EARLY_MEDIA, 0u, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(rt.voice_rx_open && rt.voice_rx_started);
    assert(!rt.voice_tx_open && !rt.voice_tx_started);
    assert(rt.voice_mic_muted && !tr.mic_enabled);

    /* Verify VCPM SET_CFG packets (0x080011bc, 0x08001310, 0x0800116b) bound to SIM 1 VSID 0x11c05000 */
    bool saw_vsid = false, saw_tx_ch = false, saw_cal_keys = false;
    for (unsigned i = 0u; i < tr.count; ++i) {
        if (tr.pkts[i].opcode == QCOM_AR_OP_SET_CFG && tr.pkts[i].iid == QCOM_AR_VCPM_IID) {
            if (tr.pkts[i].pid == QCOM_VCPM_PID_VSID) {
                assert(tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM1);
                saw_vsid = true;
            } else if (tr.pkts[i].pid == QCOM_VCPM_PID_VOICE_TX_CH) {
                assert(tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM1 && tr.pkts[i].arg1 == 1u);
                saw_tx_ch = true;
            } else if (tr.pkts[i].pid == QCOM_VCPM_PID_CAL_KEYS) {
                assert(tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM1 && tr.pkts[i].arg1 == 3u);
                saw_cal_keys = true;
            }
        }
    }
    assert(saw_vsid && saw_tx_ch && saw_cal_keys);

    /* 5. DUPLEX on SIM 1 (handset) -> RX + TX running, AMIC1 active */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_DUPLEX, 0u, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(rt.voice_rx_started && rt.voice_tx_started);
    assert(!rt.voice_mic_muted && tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_AMIC1);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);

    /* 6. Live mid-call switch: handset -> speakerphone -> handset WITHOUT GRAPH_CLOSE! */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_route(&rt, QCOM_VOICE_ROUTE_SPEAKERPHONE) == 0);
    assert(!hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.amp_powered[0] && ctrl.amp_powered[1]);
    assert(ctrl.amp_gain[0] == CS35L41_GAIN_SPEAKER && ctrl.amp_gain[1] == CS35L41_GAIN_SPEAKER);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_ENDFIRE);
    assert(rt.voice_rx_started && rt.voice_tx_started);
    bool saw_tx_ch2 = false;
    for (unsigned i = 0u; i < tr.count; ++i) {
        assert(tr.pkts[i].opcode != QCOM_AR_OP_GRAPH_CLOSE);
        assert(tr.pkts[i].opcode != QCOM_AR_OP_GRAPH_STOP);
        if (tr.pkts[i].pid == QCOM_VCPM_PID_VOICE_TX_CH) {
            assert(tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM1 && tr.pkts[i].arg1 == 2u);
            saw_tx_ch2 = true;
        }
    }
    assert(saw_tx_ch2);

    /* Switch back live to handset */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_route(&rt, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(hw.gpio_level[QCOM_CS35L41_RCV_SWITCH_GPIO]);
    assert(ctrl.amp_powered[0] && !ctrl.amp_powered[1]);
    assert(ctrl.amp_gain[0] == CS35L41_GAIN_HANDSET);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_AMIC1);
    for (unsigned i = 0u; i < tr.count; ++i) {
        assert(tr.pkts[i].opcode != QCOM_AR_OP_GRAPH_CLOSE);
    }

    /* Mic mute toggle during call */
    assert(qcom_fuxi_audio_voice_set_mic_mute(&rt, true) == 0);
    assert(!tr.mic_enabled);
    assert(qcom_fuxi_audio_voice_set_mic_mute(&rt, false) == 0);
    assert(tr.mic_enabled && tr.mic_mask == QCOM_FUXI_MIC_MASK_AMIC1);

    /* 7. Switch to SIM 2 (VSID 0x11dc5000) -> cleanly tears down SIM 1 graphs and binds 0x11dc5000 */
    tr.count = 0u;
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_DUPLEX, 1u, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(rt.voice_vsid == QCOM_VOICE_VSID_SIM2);
    bool saw_sim2_vsid = false;
    for (unsigned i = 0u; i < tr.count; ++i) {
        if (tr.pkts[i].pid == QCOM_VCPM_PID_VSID && tr.pkts[i].arg0 == QCOM_VOICE_VSID_SIM2) {
            saw_sim2_vsid = true;
        }
    }
    assert(saw_sim2_vsid);

    /* 8. End call -> VOICE_PHASE_IDLE tears down voice graphs & powers amps off */
    assert(qcom_fuxi_audio_voice_set_phase(&rt, VOICE_PHASE_IDLE, 1u, QCOM_VOICE_ROUTE_HANDSET) == 0);
    assert(!rt.voice_rx_open && !rt.voice_tx_open);
    assert(!tr.mic_enabled);
    assert(ctrl.route == QCOM_CS35L41_ROUTE_OFF);
}

static void test_ringback_and_udivti3(void) {
    QcomVoiceRingback rb;
    qcom_voice_ringback_reset(&rb);

    int32_t max_on = 0;
    for (uint32_t f = 0u; f < QCOM_RINGBACK_ON_FRAMES; ++f) {
        const int16_t s = qcom_voice_ringback_next_i16(&rb);
        const int32_t a = s < 0 ? -(int32_t)s : (int32_t)s;
        if (a > max_on) max_on = a;
        if (f == 0u) assert(s == 0);
    }
    assert(max_on >= 1700 && max_on <= (int32_t)QCOM_RINGBACK_PEAK_I16);

    /* Silence window (4.0 s) must be exact zero */
    for (uint32_t f = QCOM_RINGBACK_ON_FRAMES; f < QCOM_RINGBACK_CYCLE_FRAMES; ++f) {
        assert(qcom_voice_ringback_next_i16(&rb) == 0);
    }
    /* Wraps back to frame 0 */
    assert(rb.frame == 0u);

    /* Test freestanding 128-bit unsigned division */
    assert(qcom_fuxi_udivti3(0u, 0u) == 0u);
    assert(qcom_fuxi_udivti3(1000000u, 250u) == 4000u);
    const qcom_u128 big = ((qcom_u128)1u << 80) + 123456789u;
    assert(qcom_fuxi_udivti3(big, (qcom_u128)1u << 40) == ((qcom_u128)1u << 40));
}

int main(void) {
    test_cs35l41_init_and_routes();
    test_normal_pcm_and_voice_vcpm();
    test_ringback_and_udivti3();
    printf("test_cs35l41_audio: ALL PASSED\n");
    return 0;
}
