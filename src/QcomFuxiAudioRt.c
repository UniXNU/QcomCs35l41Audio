/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Pure-kernel SM8550 (fuxi) AudioReach / GPR / VCPM audio runtime implementation.
 */
#include "QcomFuxiAudioRt.h"

/* Freestanding shift-and-subtract 128-bit unsigned division (no compiler-rt recursion). */
qcom_u128 qcom_fuxi_udivti3(qcom_u128 n, qcom_u128 d) {
    if (d == 0u) return 0u;
    if ((n >> 64) == 0u && (d >> 64) == 0u) {
        return (qcom_u128)((uint64_t)n / (uint64_t)d);
    }
    qcom_u128 q = 0u;
    qcom_u128 r = 0u;
    for (int i = 127; i >= 0; --i) {
        r = (r << 1) | ((n >> i) & 1u);
        if (r >= d) {
            r -= d;
            q |= ((qcom_u128)1u) << i;
        }
    }
    return q;
}

#ifdef QCOM_FUXI_PROVIDE_UDIVTI3
qcom_u128 __udivti3(qcom_u128 n, qcom_u128 d);
qcom_u128 __udivti3(qcom_u128 n, qcom_u128 d) {
    return qcom_fuxi_udivti3(n, d);
}
#endif

/* Minimal little-endian GPR packet writer (24-byte GPR header + APM command payload). */
typedef struct {
    uint8_t *buf;
    uint32_t len;
    uint32_t cap;
    bool overflow;
} GprWriter;

static void w_put32(GprWriter *w, uint32_t v) {
    if (w->len + 4u > w->cap) {
        w->overflow = true;
        return;
    }
    w->buf[w->len + 0u] = (uint8_t)(v & 0xFFu);
    w->buf[w->len + 1u] = (uint8_t)((v >> 8) & 0xFFu);
    w->buf[w->len + 2u] = (uint8_t)((v >> 16) & 0xFFu);
    w->buf[w->len + 3u] = (uint8_t)((v >> 24) & 0xFFu);
    w->len += 4u;
}

static void w_patch32(GprWriter *w, uint32_t off, uint32_t v) {
    if (off + 4u <= w->len) {
        w->buf[off + 0u] = (uint8_t)(v & 0xFFu);
        w->buf[off + 1u] = (uint8_t)((v >> 8) & 0xFFu);
        w->buf[off + 2u] = (uint8_t)((v >> 16) & 0xFFu);
        w->buf[off + 3u] = (uint8_t)((v >> 24) & 0xFFu);
    }
}

static void w_begin(GprWriter *w, uint8_t *out, uint32_t cap,
                    uint32_t src_port, uint32_t dst_port,
                    uint32_t token, uint32_t opcode) {
    w->buf = out;
    w->len = 0u;
    w->cap = (cap < QCOM_GPR_MAX_PACKET) ? cap : QCOM_GPR_MAX_PACKET;
    w->overflow = (!out || cap < QCOM_GPR_HEADER_BYTES);
    if (w->overflow) return;
    w_put32(w, 0u);
    w_put32(w, QCOM_GPR_DOMAIN_ADSP | (QCOM_GPR_DOMAIN_APPS << 8));
    w_put32(w, src_port);
    w_put32(w, dst_port);
    w_put32(w, token);
    w_put32(w, opcode);
}

static uint32_t w_finish(GprWriter *w) {
    if (w->overflow) return 0u;
    w_patch32(w, 0u, (0u & 0xFu) | ((QCOM_GPR_HEADER_BYTES / 4u) << 4) | (w->len << 8));
    return w->len;
}

static void w_apm_cmd_hdr(GprWriter *w, uint32_t payload_bytes) {
    w_put32(w, 0u); /* mem_map_handle = 0 (in-band) */
    w_put32(w, 0u); /* payload_address_lsw */
    w_put32(w, 0u); /* payload_address_msw */
    w_put32(w, payload_bytes);
}

static void w_apm_param_hdr(GprWriter *w, uint32_t iid, uint32_t pid, uint32_t param_size) {
    w_put32(w, iid);
    w_put32(w, pid);
    w_put32(w, param_size);
    w_put32(w, 0u); /* error_code */
}

uint32_t qcom_ar_build_graph_cmd(uint8_t *out, uint32_t cap, uint32_t src_port,
                                 uint32_t token, uint32_t opcode, uint32_t sg_id) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, opcode);
    /* APM command payload = 16-byte param hdr + 8-byte sg_list ({count=1, sg_id}) = 24 bytes */
    w_apm_cmd_hdr(&w, 24u);
    w_apm_param_hdr(&w, QCOM_AR_APM_IID, 0x08001005u /* PARAM_SG_LIST */, 8u);
    w_put32(&w, 1u);
    w_put32(&w, sg_id);
    return w_finish(&w);
}

uint32_t qcom_ar_build_vcpm_vsid_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                     uint32_t token, uint32_t vsid) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* 16-byte param hdr + 4-byte vsid + 4-byte 8B alignment pad = 24 bytes */
    w_apm_cmd_hdr(&w, 24u);
    w_apm_param_hdr(&w, QCOM_AR_VCPM_IID, QCOM_VCPM_PID_VSID, 4u);
    w_put32(&w, vsid);
    w_put32(&w, 0u);
    return w_finish(&w);
}

uint32_t qcom_ar_build_vcpm_tx_channels_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                            uint32_t token, uint32_t vsid, uint32_t tx_channels) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* 16-byte param hdr + 8-byte body ({vsid, num_channels}) = 24 bytes */
    w_apm_cmd_hdr(&w, 24u);
    w_apm_param_hdr(&w, QCOM_AR_VCPM_IID, QCOM_VCPM_PID_VOICE_TX_CH, 8u);
    w_put32(&w, vsid);
    w_put32(&w, tx_channels ? tx_channels : 1u);
    return w_finish(&w);
}

uint32_t qcom_ar_build_vcpm_cal_keys_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                         uint32_t token, uint32_t vsid,
                                         uint32_t voc_mode, uint32_t tty_mode, uint32_t vol_step) {
    GprWriter w;
    w_begin(&w, out, cap, src_port, QCOM_AR_APM_IID, token, QCOM_AR_OP_SET_CFG);
    /* 16-byte param hdr + 32-byte body ({vsid, 3, key0, val0, key1, val1, key2, val2}) = 48 bytes */
    w_apm_cmd_hdr(&w, 48u);
    w_apm_param_hdr(&w, QCOM_AR_VCPM_IID, QCOM_VCPM_PID_CAL_KEYS, 32u);
    w_put32(&w, vsid);
    w_put32(&w, 3u);
    w_put32(&w, QCOM_VCPM_KEY_VOC_MODE);
    w_put32(&w, voc_mode);
    w_put32(&w, QCOM_VCPM_KEY_TTY_MODE);
    w_put32(&w, tty_mode);
    w_put32(&w, QCOM_VCPM_KEY_VOLUME_STEP);
    w_put32(&w, vol_step);
    return w_finish(&w);
}

static int send_pkt(QcomFuxiAudioRt *rt, const uint8_t *pkt, uint32_t len) {
    if (!len) return -1;
    if (!rt->transport.gpr_send) return 0;
    return rt->transport.gpr_send(rt->transport_ctx, pkt, len);
}

static int send_graph_cmd(QcomFuxiAudioRt *rt, uint32_t opcode, uint32_t sg_id) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_graph_cmd(pkt, sizeof(pkt), rt->gpr_src_port,
                                                 ++rt->gpr_token, opcode, sg_id);
    return send_pkt(rt, pkt, len);
}

static int send_vcpm_vsid(QcomFuxiAudioRt *rt, uint32_t vsid) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_vcpm_vsid_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                     ++rt->gpr_token, vsid);
    return send_pkt(rt, pkt, len);
}

static int send_vcpm_tx_channels(QcomFuxiAudioRt *rt, uint32_t vsid, uint32_t tx_channels) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_vcpm_tx_channels_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                            ++rt->gpr_token, vsid, tx_channels);
    return send_pkt(rt, pkt, len);
}

static int send_vcpm_cal_keys(QcomFuxiAudioRt *rt, uint32_t vsid, uint32_t voc_mode) {
    uint8_t pkt[128];
    const uint32_t len = qcom_ar_build_vcpm_cal_keys_cfg(pkt, sizeof(pkt), rt->gpr_src_port,
                                                         ++rt->gpr_token, vsid,
                                                         voc_mode, 0u, 0u);
    return send_pkt(rt, pkt, len);
}

static int set_mic_hw(QcomFuxiAudioRt *rt, bool enable, uint32_t mask) {
    rt->active_mic_mask = enable ? mask : 0u;
    if (!rt->transport.mic_set_path) return 0;
    return rt->transport.mic_set_path(rt->transport_ctx, enable, rt->active_mic_mask);
}

static QcomCs35l41Route cs35_route_for_voice(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_CS35L41_ROUTE_SPEAKERPHONE
               : QCOM_CS35L41_ROUTE_EARPIECE_HANDSET;
}

static uint32_t mic_mask_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE
               ? QCOM_FUXI_MIC_MASK_ENDFIRE
               : QCOM_FUXI_MIC_MASK_AMIC1;
}

static uint32_t tx_channels_for_voice_route(QcomVoiceRoute r) {
    return r == QCOM_VOICE_ROUTE_SPEAKERPHONE ? 2u : 1u;
}

static int sync_normal_pcm_route(QcomFuxiAudioRt *rt) {
    if (rt->voice_phase != VOICE_PHASE_IDLE) {
        /* Cellular voice call owns physical amp & mic routing while active. */
        return 0;
    }

    const bool want_rcv = (rt->active_ep_mask & QCOM_FUXI_EP_RECEIVER) != 0u;
    const bool want_spk = (rt->active_ep_mask & QCOM_FUXI_EP_SPEAKER) != 0u;
    const bool want_out = want_rcv || want_spk;
    const bool want_mic = (rt->active_ep_mask & QCOM_FUXI_EP_MIC) != 0u;

    int rc = 0;
    if (want_out) {
        const QcomCs35l41Route hw_route =
            want_rcv ? QCOM_CS35L41_ROUTE_EARPIECE_HANDSET : QCOM_CS35L41_ROUTE_SPEAKER_STEREO;
        if (!rt->pcm_play_open) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rt->pcm_play_open = true;
        }
        if (rt->amps) {
            rc = qcom_cs35l41_set_route(rt->amps, hw_route);
            if (rc != 0) return rc;
        }
        if (!rt->pcm_play_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rt->pcm_play_started = true;
        }
    } else if (rt->pcm_play_started) {
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_PLAY);
        if (rc != 0) return rc;
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_SPEAKER);
        if (rc != 0) return rc;
        rt->pcm_play_started = false;
        if (rt->amps) {
            rc = qcom_cs35l41_set_route(rt->amps, QCOM_CS35L41_ROUTE_OFF);
            if (rc != 0) return rc;
        }
    }

    if (want_mic) {
        rc = set_mic_hw(rt, true, QCOM_FUXI_MIC_MASK_AMIC1);
        if (rc != 0) return rc;
        if (!rt->pcm_cap_open) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_MIC);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_CAPTURE);
            if (rc != 0) return rc;
            rt->pcm_cap_open = true;
        }
        if (!rt->pcm_cap_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_MIC);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_CAPTURE);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_MIC);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_CAPTURE);
            if (rc != 0) return rc;
            rt->pcm_cap_started = true;
        }
    } else if (rt->pcm_cap_started) {
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_CAPTURE);
        if (rc != 0) return rc;
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_MIC);
        if (rc != 0) return rc;
        rt->pcm_cap_started = false;
        rc = set_mic_hw(rt, false, 0u);
        if (rc != 0) return rc;
    }

    return 0;
}

static int teardown_voice_graphs(QcomFuxiAudioRt *rt) {
    int rc = 0;
    if (rt->voice_tx_started) {
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_TUTU_SG_VOICE_TX_STRM);
        if (rc != 0) return rc;
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_TUTU_SG_VOICE_TX_DEV);
        if (rc != 0) return rc;
        rt->voice_tx_started = false;
    }
    if (rt->voice_rx_started) {
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_TUTU_SG_VOICE_RX_STRM);
        if (rc != 0) return rc;
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_TUTU_SG_VOICE_RX_DEV);
        if (rc != 0) return rc;
        rt->voice_rx_started = false;
    }
    if (rt->voice_tx_open) {
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_CLOSE, QCOM_TUTU_SG_VOICE_TX_STRM);
        if (rc != 0) return rc;
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_CLOSE, QCOM_TUTU_SG_VOICE_TX_DEV);
        if (rc != 0) return rc;
        rt->voice_tx_open = false;
    }
    if (rt->voice_rx_open) {
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_CLOSE, QCOM_TUTU_SG_VOICE_RX_STRM);
        if (rc != 0) return rc;
        rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_CLOSE, QCOM_TUTU_SG_VOICE_RX_DEV);
        if (rc != 0) return rc;
        rt->voice_rx_open = false;
    }
    return set_mic_hw(rt, false, 0u);
}

int qcom_fuxi_audio_rt_init(QcomFuxiAudioRt *rt, QcomCs35l41Controller *amps,
                            const QcomFuxiAudioTransportOps *transport, void *transport_ctx,
                            uint32_t gpr_src_port) {
    if (!rt) return -1;
    for (size_t i = 0; i < sizeof(*rt); ++i) ((uint8_t *)rt)[i] = 0u;
    rt->amps = amps;
    if (transport) rt->transport = *transport;
    rt->transport_ctx = transport_ctx;
    rt->gpr_src_port = gpr_src_port ? gpr_src_port : 0x2001u;
    rt->voice_phase = VOICE_PHASE_IDLE;
    rt->voice_route = QCOM_VOICE_ROUTE_HANDSET;
    rt->voice_vsid = QCOM_VOICE_VSID_SIM1;
    qcom_voice_ringback_reset(&rt->ringback);
    return 0;
}

int qcom_fuxi_audio_on_endpoint_active(QcomFuxiAudioRt *rt, uint32_t ep_mask, bool running) {
    if (!rt) return -1;
    if (running) {
        rt->active_ep_mask |= ep_mask;
    } else {
        rt->active_ep_mask &= ~ep_mask;
    }
    return sync_normal_pcm_route(rt);
}

int qcom_fuxi_audio_voice_set_phase(QcomFuxiAudioRt *rt, QcomVoicePhase phase,
                                    uint32_t sim_slot, QcomVoiceRoute route) {
    if (!rt || sim_slot > 1u) return -1;

    const uint32_t vsid = qcom_fuxi_voice_vsid_for_sim(sim_slot);
    int rc = 0;

    /* If VSID changed while voice graphs were open, cleanly tear them down first. */
    if ((rt->voice_rx_open || rt->voice_tx_open) && vsid != rt->voice_vsid) {
        rc = teardown_voice_graphs(rt);
        if (rc != 0) return rc;
    }

    rt->voice_sim_slot = sim_slot;
    rt->voice_vsid = vsid;
    rt->voice_route = route;

    switch (phase) {
    case VOICE_PHASE_IDLE:
        rc = teardown_voice_graphs(rt);
        if (rc != 0) return rc;
        rt->voice_phase = VOICE_PHASE_IDLE;
        rt->voice_mic_muted = false;
        qcom_voice_ringback_reset(&rt->ringback);
        if (rt->amps && (rt->active_ep_mask & (QCOM_FUXI_EP_SPEAKER | QCOM_FUXI_EP_RECEIVER)) == 0u) {
            rc = qcom_cs35l41_set_route(rt->amps, QCOM_CS35L41_ROUTE_OFF);
            if (rc != 0) return rc;
        }
        return sync_normal_pcm_route(rt);

    case VOICE_PHASE_LOCAL_RINGBACK:
        /* Local ringback plays via normal PCM path to earpiece (0x42 + GPIO 68 HIGH). */
        rc = teardown_voice_graphs(rt);
        if (rc != 0) return rc;
        qcom_voice_ringback_reset(&rt->ringback);
        rt->voice_phase = VOICE_PHASE_LOCAL_RINGBACK;
        rt->voice_mic_muted = true;
        if (!rt->pcm_play_open) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rt->pcm_play_open = true;
        }
        if (rt->amps) {
            rc = qcom_cs35l41_set_route(rt->amps, cs35_route_for_voice(route));
            if (rc != 0) return rc;
        }
        if (!rt->pcm_play_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rt->pcm_play_started = true;
        }
        return 0;

    case VOICE_PHASE_EARLY_MEDIA:
    case VOICE_PHASE_DUPLEX: {
        /* Pause local PCM playback/capture before bringing up VCPM voice graphs. */
        if (rt->pcm_play_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_PLAY);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_SPEAKER);
            if (rc != 0) return rc;
            rt->pcm_play_started = false;
        }
        if (rt->pcm_cap_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_CAPTURE);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_AR_SG_MIC);
            if (rc != 0) return rc;
            rt->pcm_cap_started = false;
        }

        if (!rt->voice_rx_open) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_TUTU_SG_VOICE_RX_DEV);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_TUTU_SG_VOICE_RX_STRM);
            if (rc != 0) return rc;
            rt->voice_rx_open = true;
        }

        const bool want_tx = (phase == VOICE_PHASE_DUPLEX);
        if (want_tx && !rt->voice_tx_open) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_TUTU_SG_VOICE_TX_DEV);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_OPEN, QCOM_TUTU_SG_VOICE_TX_STRM);
            if (rc != 0) return rc;
            rt->voice_tx_open = true;
        }

        /* Bind VSID + TX channel count + calibration keys via VCPM APM SET_CFG. */
        rc = send_vcpm_vsid(rt, vsid);
        if (rc != 0) return rc;
        rc = send_vcpm_tx_channels(rt, vsid, tx_channels_for_voice_route(route));
        if (rc != 0) return rc;
        rc = send_vcpm_cal_keys(rt, vsid, 3u /* wideband / EVS default */);
        if (rc != 0) return rc;

        if (rt->amps) {
            rc = qcom_cs35l41_set_route(rt->amps, cs35_route_for_voice(route));
            if (rc != 0) return rc;
        }

        if (!rt->voice_rx_started) {
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_TUTU_SG_VOICE_RX_DEV);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_TUTU_SG_VOICE_RX_STRM);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_TUTU_SG_VOICE_RX_DEV);
            if (rc != 0) return rc;
            rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_TUTU_SG_VOICE_RX_STRM);
            if (rc != 0) return rc;
            rt->voice_rx_started = true;
        }

        if (want_tx) {
            rt->voice_mic_muted = false;
            rc = set_mic_hw(rt, true, mic_mask_for_voice_route(route));
            if (rc != 0) return rc;
            if (!rt->voice_tx_started) {
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_TUTU_SG_VOICE_TX_DEV);
                if (rc != 0) return rc;
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_PREPARE, QCOM_TUTU_SG_VOICE_TX_STRM);
                if (rc != 0) return rc;
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_TUTU_SG_VOICE_TX_DEV);
                if (rc != 0) return rc;
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_START, QCOM_TUTU_SG_VOICE_TX_STRM);
                if (rc != 0) return rc;
                rt->voice_tx_started = true;
            }
        } else {
            /* Early media: RX-only, TX mic muted and stopped. */
            if (rt->voice_tx_started) {
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_TUTU_SG_VOICE_TX_STRM);
                if (rc != 0) return rc;
                rc = send_graph_cmd(rt, QCOM_AR_OP_GRAPH_STOP, QCOM_TUTU_SG_VOICE_TX_DEV);
                if (rc != 0) return rc;
                rt->voice_tx_started = false;
            }
            rt->voice_mic_muted = true;
            rc = set_mic_hw(rt, false, 0u);
            if (rc != 0) return rc;
        }

        rt->voice_phase = phase;
        return 0;
    }
    default:
        return -1;
    }
}

int qcom_fuxi_audio_voice_set_route(QcomFuxiAudioRt *rt, QcomVoiceRoute route) {
    if (!rt) return -1;
    if (route != QCOM_VOICE_ROUTE_HANDSET && route != QCOM_VOICE_ROUTE_SPEAKERPHONE) return -1;

    rt->voice_route = route;
    if (rt->voice_phase == VOICE_PHASE_IDLE) return 0;

    /* Live mid-call handset <-> speakerphone transition:
     * NEVER close the VCPM voice graph; update GPIO 68 + CS35L41 power/gain +
     * mic channel mask + VCPM TX channel config in place. */
    if (rt->amps) {
        const int rc = qcom_cs35l41_set_route(rt->amps, cs35_route_for_voice(route));
        if (rc != 0) return rc;
    }
    if (rt->voice_phase == VOICE_PHASE_DUPLEX) {
        int rc = send_vcpm_tx_channels(rt, rt->voice_vsid, tx_channels_for_voice_route(route));
        if (rc != 0) return rc;
        if (!rt->voice_mic_muted) {
            rc = set_mic_hw(rt, true, mic_mask_for_voice_route(route));
            if (rc != 0) return rc;
        }
    }
    return 0;
}

int qcom_fuxi_audio_voice_set_mic_mute(QcomFuxiAudioRt *rt, bool muted) {
    if (!rt) return -1;
    rt->voice_mic_muted = muted;
    if (rt->voice_phase != VOICE_PHASE_DUPLEX) return 0;
    return set_mic_hw(rt, !muted, muted ? 0u : mic_mask_for_voice_route(rt->voice_route));
}

void qcom_fuxi_audio_render_period(QcomFuxiAudioRt *rt, const int16_t *ring_src,
                                   uint32_t ring_channels, uint32_t ring_frames,
                                   uint64_t read_pos, uint32_t vol_q15,
                                   int16_t *dst_stereo, uint32_t period_frames) {
    if (!rt || !dst_stereo || period_frames == 0u) return;

    if (rt->voice_phase == VOICE_PHASE_LOCAL_RINGBACK) {
        qcom_voice_ringback_fill_i16(&rt->ringback, dst_stereo, period_frames, 2u);
        return;
    }

    if (!ring_src || ring_frames == 0u || (ring_frames & (ring_frames - 1u)) != 0u ||
        ring_channels == 0u || vol_q15 == 0u) {
        for (uint32_t i = 0u; i < period_frames * 2u; ++i) dst_stereo[i] = 0;
        return;
    }

    const uint32_t mask = ring_frames - 1u;
    const uint32_t gain = vol_q15 > 32768u ? 32768u : vol_q15;
    for (uint32_t f = 0u; f < period_frames; ++f) {
        const uint32_t idx = (uint32_t)((read_pos + f) & mask);
        const int32_t l = ring_src[idx * ring_channels];
        const int32_t r = (ring_channels >= 2u) ? ring_src[idx * ring_channels + 1u] : l;
        dst_stereo[f * 2u + 0u] = (int16_t)((l * (int32_t)gain) >> 15);
        dst_stereo[f * 2u + 1u] = (int16_t)((r * (int32_t)gain) >> 15);
    }
}
