# simplelink-small-tts

English text-to-speech for the CC2652R1. Write text to a GATT characteristic over BLE and
the chip synthesizes it in real time, streaming audio to a speaker through a
TLV320AIC3254 codec on a CC3200AUDBOOST.

The engine is a C port of [small-tts](https://github.com/rockyfellr/small-tts), a single-file
Python TTS about 26 KiB including the voice. It was retargeted for the Cortex-M4F and
built on TI's `basic_ble` example, so everything is controlled over BLE.

```
BLE text write to 0xFFF7 (ASCII/UTF-8, <=255 B)
                    →  frontend (G2P)  →  plan  →  predict + spectrum (neural nets)
                    →  synth (source-filter)  →  IMA ADPCM  →  4 KB ring  →  I2S ISR  →  codec  →  speaker
```

Playback starts while rendering is still going. A TI-RTOS producer task encodes 512-byte
ADPCM chunks into a 4 KB ring buffer while the I2S interrupt decodes and plays them, so
synthesis and playback overlap at roughly 1.0x realtime.

## Differences from the original

| | small-tts | this port |
|---|---|---|
| Language | one Python file, 26.5 KiB, no dependencies | C in several modules (`tts/`, ~150 KiB source with weight tables), no malloc |
| Weights | 15,178 parameters, entropy-packed (base-92) in a string, unpacked to floats at runtime | same 15,178 parameters quantized to `int8`; 14.8 KB in flash, no unpack step |
| Output | builds the whole recording in memory | streams 16 kHz mono into an IMA ADPCM (4-bit) ring; a quarter of the staging RAM of 16-bit PCM |
| Memory | any length, all in RAM | static pools for one sentence at a time (up to 768 frames, ~3.8 s, and 192 phones); text longer than that gets truncated |
| Runs on | desktop | CC2652R1 Cortex-M4F, BLE-Stack 5, TI-RTOS |
| API | `speak(text) -> PCM` | `tts_speak()` / `tts_speak_wav()` / `tts_speak_adpcm()`. PCM matches the reference bit for bit; ADPCM is lossy but 4x smaller |

The rest of the algorithm is the same as the reference: dictionary and spelling-to-phones
frontend, duration/pitch network, spectrum network on 5 ms frames, pulse-train and
filtered-noise excitation, 256-point FFT, 40 log bands.

## Memory and performance

Measured on the target (CC2652R1, Release build, tiarmclang -O2). Numbers come from the
linker map and the XDS110 debug output.

### Memory

| | Size | Notes |
|---|---:|---|
| Flash, whole image | 238,952 B (233 KB) | of 352 KB; BLE stack, TI-RTOS, drivers and TTS together |
| SRAM, static | 62,968 B (61.5 KB) | of 80 KB; the rest is the auto-sized OSAL heap |
| TTS engine (`tts/*.o`) | 55.2 KB flash / 37.7 KB RAM | synth, frontend, dicts, spectrum, plan, predict, FFT, weights |
| Weights | 14.8 KB flash, 0 RAM | 15,178 int8 values |
| Audio pipeline + codec + GATT | 7.6 KB flash / 13.0 KB RAM | 4 KB producer stack, 4 KB ring, 10x256 B I2S buffers |
| Free OSAL heap after BLE boot | ~4.9 KB | the heap is tight, which is why the producer stack and ring are static |

Most of the RAM is static pools. `synth.o` alone has ~29 KB of `.bss` (per-frame filter
buffers and phone spans), sized by `TTS_MAX_PITCH` / `TTS_MAX_PHONES` in
[`tts/config.h`](tts/config.h).

### Generation time

Test sentence: "Hello world from the CC2652." That is 42,480 samples, 2,655 ms of audio.

The FFT takes 52-78% of each 5 ms frame, so render speed is mostly FFT speed. The original
radix-2 FFT managed 0.8x realtime (2,978 ms for the test sentence), which is too slow to
keep playback fed; sentences collapsed to their last word. The current radix-4 FFT in
[`tts/fft.c`](tts/fft.c) is self-contained, uses 25% fewer complex multiplies than radix-2,
and matches its results to rounding error. It has not been re-measured on the target yet,
but the pipeline itself checks out: every rendered sample reaches an I2S transaction
(pushed=42480, popped=42480, write-list min depth 10, no underruns).

### BLE memory tuning

The OSAL heap (~13 KB) is shared with everything else, so the BLE stack is trimmed in
SysConfig: `maxConn=1`, `maxPDUNum=3`, `maxPDUSize=69`, `gattNoClient=true` (server only),
legacy advertising, `maxBonds=1`.

## BLE profile: TI TTS Service

Registered at startup. GATT services have no name on the wire, so clients look for UUID
`FFF6`.

| Item | UUID | Properties |
|---|---|---|
| TI TTS SERVICE | `0xFFF6` | primary service |
| TTS Text Input | `0xFFF7` | Write. Send a sentence to speak it, up to 255 bytes per write |
| TTS Status | `0xFFF8` | Read. `0x00` idle, `0x01` synthesizing, `0x03` done. Poll it; there is no notification |

Writing new text while something is playing stops the current utterance: the ADPCM decoder
resets and stale ring data is overwritten.

## Pin configuration (CC3200AUDBOOST)

Same pins as the `i2secho` project. Codec control is on I2C0.

| Function | DIO | SysConfig choice |
|---|---|---|
| I2S SD0 (data) | DIO0 | `DIO0/29 (Header)` |
| I2S SCK | DIO30 | `DIO30/28 (Header)` |
| I2S WS | DIO29 | `DIO29/27 (Header)` |
| I2C SDA | DIO5 | `DIO5/10 (Header)` |
| I2C SCL | DIO4 | `DIO4/9 (Header)` |

I2S runs 16 kHz stereo at interrupt priority 2, with 10 x 256-byte write transactions
prefilled at startup. SD1 is disabled (output only). The XDS110 backchannel UART used for
debug prints (115200) is unaffected.

## IDE, SDK and toolchain

| Component | Version | Notes |
|---|---|---|
| IDE | CCS (Theia) 21.0.0 | |
| SDK | SimpleLink CC13xx/CC26xx SDK 8.32.0.07 | TI-RTOS (SYS/BIOS) 7, BLE-Stack 5, drivers, and the `basic_ble` example |
| Compiler | TI Arm Clang (tiarmclang) | linker PC v3.2.2, Release at -O2 |
| SysConfig | 1.28.0 | ships with CCS; `basic_ble.syscfg` sets up I2S, I2C and the BLE stack |
| Device | CC2652R1 LaunchPad | Cortex-M4F + Cortex-M0, 352 KB flash, 80 KB SRAM |

To build: import the project folder into CCS (Project → Import CCS Projects; the
`.project` / `.cproject` / `.ccsproject` files are included), install SDK 8.32.0.07 and
make sure the project references it, then build Release. SysConfig generates the
I2S/I2C/BLE files at compile time. Flash and debug over the on-board XDS110.

## Usage

1. Build Release in CCS and flash
   `Release/basic_ble_tts_CC26X2R1_LAUNCHXL_tirtos7_ticlang.hex` to the CC2652R1
   LaunchPad. Attach the CC3200AUDBOOST and put a speaker on its output jack.
2. Connect with any BLE central, such as the TI SimpleLink Connect phone app or
   `host_test` on another LaunchPad, and look for service `FFF6`.
3. Write a sentence (UTF-8/ASCII, up to 255 bytes) to `FFF7`.
4. Audio plays while the text renders. Read `FFF8` to check busy/done.

## Source layout

```
basic_ble_tts_CC26X2R1_LAUNCHXL_tirtos7_ticlang/
├── tts/                      # the ported engine
│   ├── frontend.c            #   dictionary + spelling rules -> phone stream
│   ├── plan.c                #   duration/pitch planning (static pools)
│   ├── predict.c             #   duration/pitch network (int8 weights)
│   ├── spectrum.c            #   40-band log spectrum network
│   ├── synth.c               #   source-filter synthesis, streaming renderer
│   ├── fft.c                 #   256-pt radix-4 FFT (self-contained)
│   ├── adpcm.c               #   IMA ADPCM encoder/decoder (4-bit staging)
│   ├── dicts.c               #   word table + spelling rules
│   ├── weights.c             #   15,178 int8 weights (auto-generated)
│   └── tts.c, tts.h          #   public API (PCM / WAV / ADPCM)
├── app/
│   ├── Profiles/tts_profile.c/.h   # TI TTS GATT service (0xFFF6/F7/F8)
│   ├── app_main.c                  # starts TTS at stack-init-done
│   └── app_tts_audio.c             # producer task / ring / I2S decode pipeline
├── AudioCodec.c/.h, TI3254.h       # TLV320AIC3254 codec driver
└── basic_ble.syscfg                # I2S + I2C + BLE configuration
```

Release builds clean with tiarmclang and SysConfig 1.28.0, no errors or warnings.
Playback has been checked end to end on hardware.

## Credits

Ported from small-tts, which is based on Vox Lilt, adapted from the HTS Working Group's
[CMU ARCTIC SLT 1.05](https://hts-engine.sourceforge.net/) voice
([CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)). See
[small-tts/HTS-COPYING.txt](../small-tts/HTS-COPYING.txt) for credits and terms.
The BLE side is TI's `basic_ble` example from the SimpleLink SDK.
