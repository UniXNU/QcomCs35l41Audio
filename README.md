# QcomCs35l41Audio

Pure-kernel SM8550 (`fuxi`) dual Cirrus Logic CS35L41 amplifier and AudioReach/GPR/VCPM audio runtime library (zero userspace CoreAudio HAL plugins).

## Hardware & Routing

- **Amps**: Dual CS35L41 on QUP2 SE0 I2C (`0x00880000`), Secondary MI2S (GPIO 121–124), boost `1000 nH / 15 uF / 4000 mA`.
  - `0x42` (Top / Left / Receiver): RST GPIO 182, IRQ GPIO 98, slot 0.
  - `0x40` (Bottom / Right): RST GPIO 183, IRQ GPIO 99, slot 1.
- **Routes (`QcomCs35l41Route`)**:
  - `EARPIECE_HANDSET`: `TLMM GPIO 68` HIGH, `0x40` off, `0x42` enabled (`DAC_PCM1_SRC = ASPRX1`, `AMP PCM Gain = 13`).
  - `SPEAKER_STEREO` / `SPEAKERPHONE`: `TLMM GPIO 68` LOW, `0x42` + `0x40` enabled (`AMP PCM Gain = 18`).
- **Voice Call VCPM (`QcomFuxiAudioRt`)**:
  - `VOICE_PHASE_LOCAL_RINGBACK`: 48 kHz 450 Hz integer ringback (`QcomVoiceRingback.h`) to earpiece.
  - `VOICE_PHASE_EARLY_MEDIA`: AudioReach RX-only voice graph (mic muted).
  - `VOICE_PHASE_DUPLEX`: Dual-SIM VSID (`0x11c05000` / `0x11dc5000`) via APM `SET_CFG` (`0x080011bc`, `0x08001310`, `0x0800116b`), with live mid-call `handset` (`AMIC1`) ↔ `speakerphone` switching.

## Verification

```bash
./scripts/run_host_tests.sh
python3 tools/extract_acdb_voice.py --verify-tutu <Tutu_acdb_cal.acdb>
```
