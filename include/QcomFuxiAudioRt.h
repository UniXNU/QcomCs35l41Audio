/* SPDX-License-Identifier: BSD-2-Clause-Patent */
/*
 * Pure-kernel SM8550 (fuxi) AudioReach / GPR / VCPM audio runtime.
 * Coordinates:
 *   - Normal PCM playback (Speaker & Receiver via NativeIOA2Audio shared ring)
 *   - Normal microphone capture (WCD9385 AMIC1/ADC1 -> SWRM_TX2_CH1 via CODEC_DMA_TX3)
 *   - Cellular voice call VCPM routing (IDLE / LOCAL_RINGBACK / EARLY_MEDIA / DUPLEX)
 *     with dual-SIM VSID binding (0x11c05000 / 0x11dc5000) and live mid-call
 *     handset <-> speakerphone switching without dropping the call.
 */
#ifndef QCOM_FUXI_AUDIO_RT_H
#define QCOM_FUXI_AUDIO_RT_H

#include "QcomCs35l41.h"
#include "QcomVoiceRingback.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* GPR & AudioReach APM/VCPM constants (SM8550 Kalama / fuxi) */
#define QCOM_GPR_HEADER_BYTES           24u
#define QCOM_GPR_MAX_PACKET             512u
#define QCOM_GPR_DOMAIN_MODEM           1u
#define QCOM_GPR_DOMAIN_ADSP            2u
#define QCOM_GPR_DOMAIN_APPS            3u

#define QCOM_AR_APM_IID                 1u
#define QCOM_AR_PRM_IID                 2u
#define QCOM_AR_VCPM_IID                4u

#define QCOM_AR_OP_GRAPH_OPEN           0x01001000u
#define QCOM_AR_OP_GRAPH_PREPARE        0x01001001u
#define QCOM_AR_OP_GRAPH_START          0x01001002u
#define QCOM_AR_OP_GRAPH_STOP           0x01001003u
#define QCOM_AR_OP_GRAPH_CLOSE          0x01001004u
#define QCOM_AR_OP_SET_CFG              0x01001006u
#define QCOM_AR_OP_MEM_MAP              0x03001002u
#define QCOM_AR_OP_MEM_UNMAP            0x03001004u
#define QCOM_AR_OP_WRITE                0x04001000u
#define QCOM_AR_OP_READ                 0x04001002u

/* AudioReach VCPM voice call APM SET_CFG parameter IDs */
#define QCOM_VCPM_PID_VSID              0x080011BCu
#define QCOM_VCPM_PID_VOICE_TX_CH       0x08001310u
#define QCOM_VCPM_PID_CAL_KEYS          0x0800116Bu
#define QCOM_VCPM_KEY_VOC_MODE          0x08001166u
#define QCOM_VCPM_KEY_TTY_MODE          0x080011B6u
#define QCOM_VCPM_KEY_VOLUME_STEP       0x08001167u

/* Dual-SIM Qualcomm Voice System IDs (VOICEMMODE1 / VOICEMMODE2) */
#define QCOM_VOICE_VSID_SIM1            0x11C05000u
#define QCOM_VOICE_VSID_SIM2            0x11DC5000u

/* Xiaomi 13 (Tutu) ACDB AudioReach voice topology IDs (from Tutu_acdb_cal.acdb) */
#define QCOM_TUTU_SG_VOICE_TX_DEV       0xB0000039u
#define QCOM_TUTU_SG_VOICE_TX_PP        0xB000003Eu
#define QCOM_TUTU_SG_VOICE_TX_STRM      0xB000003Fu
#define QCOM_TUTU_SG_VOICE_RX_STRM      0xB0000040u
#define QCOM_TUTU_SG_VOICE_RX_PP        0xB0000045u
#define QCOM_TUTU_SG_VOICE_RX_DEV       0xB0000081u

#define QCOM_TUTU_IID_MIC_DMA           0x43AFu     /* CODEC_DMA_SOURCE (0x07001024) */
#define QCOM_TUTU_IID_VOC_ENC           0x41AEu     /* Vocoder encoder in 0xB000003F */
#define QCOM_TUTU_IID_VOC_DEC           0x41B3u     /* Vocoder decoder in 0xB0000040 */
#define QCOM_TUTU_IID_RX_MFC            0x465Bu     /* RX post-processing MFC in 0xB0000045 */
#define QCOM_TUTU_IID_TDM_SINK          0x4293u     /* TDM_SINK (0x07001007) in 0xB0000081 */

/* Normal PCM AudioReach subgraph IDs (aligned with Sm8550AudioReach) */
#define QCOM_AR_SG_PLAY                 0x4001u
#define QCOM_AR_SG_SPEAKER              0x4005u
#define QCOM_AR_SG_CAPTURE              0x4003u
#define QCOM_AR_SG_MIC                  0x4007u

/* WCD9385 / TX Macro microphone channel masks (CODEC_DMA-LPAIF_RXTX-TX-3) */
#define QCOM_FUXI_MIC_MASK_AMIC1        (1u << 0)                /* Handset AMIC1 / SWRM_TX2_CH1 */
#define QCOM_FUXI_MIC_MASK_ENDFIRE      ((1u << 1) | (1u << 3))  /* DEC1 (AMIC1) + DEC3 (AMIC5) */

/* Endpoint mask bits matching NativeIOA2Audio.h */
#define QCOM_FUXI_EP_SPEAKER            (1u << 0)
#define QCOM_FUXI_EP_RECEIVER           (1u << 1)
#define QCOM_FUXI_EP_MIC                (1u << 2)

/* Cellular voice call phases (wired to QcomSdx70Baseband call state) */
typedef enum {
    VOICE_PHASE_IDLE = 0,
    VOICE_PHASE_LOCAL_RINGBACK = 1,
    VOICE_PHASE_EARLY_MEDIA = 2,
    VOICE_PHASE_DUPLEX = 3,
} QcomVoicePhase;

typedef enum {
    QCOM_VOICE_ROUTE_HANDSET = 0,
    QCOM_VOICE_ROUTE_SPEAKERPHONE = 1,
} QcomVoiceRoute;

typedef struct {
    /* Sends an encoded GPR packet over GLINK "adsp_apps". Returns 0 on success. */
    int (*gpr_send)(void *ctx, const uint8_t *pkt, uint32_t len);
    /* Optional WCD9385 / TX-macro microphone path enable/mute hook. */
    int (*mic_set_path)(void *ctx, bool enabled, uint32_t channel_mask);
} QcomFuxiAudioTransportOps;

typedef struct {
    QcomCs35l41Controller *amps;
    QcomFuxiAudioTransportOps transport;
    void *transport_ctx;
    uint32_t gpr_src_port;
    uint32_t gpr_token;

    /* Normal PCM state (driven by NativeIOA2Audio endpoint callbacks) */
    uint32_t active_ep_mask;
    bool pcm_play_open;
    bool pcm_play_started;
    bool pcm_cap_open;
    bool pcm_cap_started;

    /* Cellular voice call VCPM state */
    QcomVoicePhase voice_phase;
    QcomVoiceRoute voice_route;
    uint32_t voice_sim_slot;          /* 0 = SIM1 (0x11c05000), 1 = SIM2 (0x11dc5000) */
    uint32_t voice_vsid;
    bool voice_rx_open;
    bool voice_rx_started;
    bool voice_tx_open;
    bool voice_tx_started;
    bool voice_mic_muted;
    uint32_t active_mic_mask;

    QcomVoiceRingback ringback;
} QcomFuxiAudioRt;

/* Freestanding 128-bit unsigned division (matches kernel-no-compiler-rt need). */
typedef unsigned __int128 qcom_u128;
qcom_u128 qcom_fuxi_udivti3(qcom_u128 n, qcom_u128 d);

/* Resolves SIM slot (0 or 1) to Qualcomm Voice System ID (0x11c05000 or 0x11dc5000). */
static inline uint32_t qcom_fuxi_voice_vsid_for_sim(uint32_t sim_slot) {
    return sim_slot == 0u ? QCOM_VOICE_VSID_SIM1 : QCOM_VOICE_VSID_SIM2;
}

/* AudioReach VCPM & graph GPR packet encoders (freestanding, zero dynamic allocation) */
uint32_t qcom_ar_build_graph_cmd(uint8_t *out, uint32_t cap, uint32_t src_port,
                                 uint32_t token, uint32_t opcode, uint32_t sg_id);
uint32_t qcom_ar_build_vcpm_vsid_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                     uint32_t token, uint32_t vsid);
uint32_t qcom_ar_build_vcpm_tx_channels_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                            uint32_t token, uint32_t vsid, uint32_t tx_channels);
uint32_t qcom_ar_build_vcpm_cal_keys_cfg(uint8_t *out, uint32_t cap, uint32_t src_port,
                                         uint32_t token, uint32_t vsid,
                                         uint32_t voc_mode, uint32_t tty_mode, uint32_t vol_step);

/* Runtime lifecycle */
int qcom_fuxi_audio_rt_init(QcomFuxiAudioRt *rt, QcomCs35l41Controller *amps,
                            const QcomFuxiAudioTransportOps *transport, void *transport_ctx,
                            uint32_t gpr_src_port);

/* NativeIOA2Audio endpoint callback bridge (Speaker / Receiver / Mic) */
int qcom_fuxi_audio_on_endpoint_active(QcomFuxiAudioRt *rt, uint32_t ep_mask, bool running);

/* Cellular voice call VCPM phase & live route controls (for QcomSdx70Baseband callbacks) */
int qcom_fuxi_audio_voice_set_phase(QcomFuxiAudioRt *rt, QcomVoicePhase phase,
                                    uint32_t sim_slot, QcomVoiceRoute route);
int qcom_fuxi_audio_voice_set_route(QcomFuxiAudioRt *rt, QcomVoiceRoute route);
int qcom_fuxi_audio_voice_set_mic_mute(QcomFuxiAudioRt *rt, bool muted);

/* Renders one 48 kHz stereo PCM period: local ringback if active, else scaled ring copy. */
void qcom_fuxi_audio_render_period(QcomFuxiAudioRt *rt, const int16_t *ring_src,
                                   uint32_t ring_channels, uint32_t ring_frames,
                                   uint64_t read_pos, uint32_t vol_q15,
                                   int16_t *dst_stereo, uint32_t period_frames);

#ifdef __cplusplus
}
#endif

#endif /* QCOM_FUXI_AUDIO_RT_H */
