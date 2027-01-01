# simplelink-small-tts

English text-to-speech for the [CC2652R1](https://www.ti.com/product/CC2652R). Write text to a GATT characteristic over BLE and
the chip synthesizes it in real time, streaming audio to a speaker through a TLV320AIC3254
codec on a [CC3200AUDBOOST](https://www.ti.com/tool/CC3200AUDBOOST).

The engine is a C port of [small-tts](https://github.com/rockyfellr/small-tts), a single-file
Python TTS. It was retargeted for the Cortex-M4F and built on TI's `basic_ble` example.

```
BLE text write to 0xFFF7 (ASCII/UTF-8, <=255 B)
                    →  frontend (G2P)  →  plan  →  predict + spectrum (neural nets)
                    →  synth (source-filter)  →  PCM  →  ring  →  I2S ISR  →  codec  →  speaker
```

Playback starts while rendering is still going: a TI-RTOS producer task renders 1 KB chunks
into the ring buffer while the I2S interrupt pulls samples out and plays them.

## Audio format

The app streams uncompressed 8-bit PCM through a 4 KB ring in SRAM (256 ms of jitter
margin), and `main()` enables the instruction cache (VIMS prefetch + cache mode). The
engine still contains the IMA ADPCM encoder/decoder ([`tts/adpcm.c`](tts/adpcm.c)) and the
`tts_render_stream()` API that emits it, but the BLE app path is PCM-only.

The project still defines `CACHE_AS_RAM`, which only declares the 8 KB GPRAM linker
region. Nothing is placed there: with the cache on, that 8 KB is the cache's own SRAM
and the GPRAM region simply stays empty.

## Differences from the original

| | small-tts | this port |
|---|---|---|
| Language | Python, 26.5 KiB | C in several modules, ~150 KiB |
| Weights | 15,178 params, entropy-packed, unpacked at runtime | same params quantized to int8; 14.8 KB in flash |
| Output | whole recording in memory | streams 16 kHz audio into a ring buffer |
| Memory | any length, all in RAM | static pools (up to 768 frames, ~3.8 s) |
| Runs on | desktop | CC2652R1 Cortex-M4F, BLE-Stack 5, TI-RTOS |
| API | `speak(text) -> PCM` | `tts_speak()` / `tts_speak_wav()` / `tts_speak_adpcm()` |

The algorithm is the same as the reference: dictionary and spelling-to-phones frontend,
duration/pitch network, spectrum network, pulse-train and filtered-noise excitation, 256-point
FFT, 40 log bands.

## Memory and performance

Measured on CC2652R1, Release build, tiarmclang -O2:

| | Size | Notes |
|---|---:|---|
| Flash | 233 KB | of 352 KB |
| SRAM static | 61 KB | of 80 KB, includes the 4 KB PCM ring |
| GPRAM | 0 | region declared (`CACHE_AS_RAM`) but unused - the cache owns that SRAM |
| Free SRAM | 15 KB | linker-unused after static allocation |

The FFT takes 52-78% of each 5 ms frame. The code now uses [`tts/fastmath.h`](tts/fastmath.h),
which provides single-precision approximations for transcendentals (8-15 cycles vs 20-40 for
libc `expf()`). The rendered audio is unchanged to the ear.

BLE stack is trimmed in SysConfig: `maxConn=1`, `maxPDUNum=3`, `maxPDUSize=69`, `gattNoClient=true`.

## BLE profile

GATT service UUID `FFF6`:

| Item | UUID | Properties |
|---|---|---|
| TTS Text Input | `0xFFF7` | Write. Up to 255 bytes per write |
| TTS Status | `0xFFF8` | Read. `0x00` idle, `0x01` synthesizing, `0x03` done |

Writing new text while something is playing stops the current utterance.

## Pin configuration (CC3200AUDBOOST)

Same pins as the `i2secho` project:

| Function | DIO |
|---|---|
| I2S SD0 (data) | DIO0 |
| I2S SCK | DIO30 |
| I2S WS | DIO29 |
| I2C SDA | DIO5 |
| I2C SCL | DIO4 |

I2S runs 16 kHz stereo at interrupt priority 2, with 10 x 256-byte write transactions.

## Building

To build: import the project folder into [CCS (Code Composer Studio)](https://www.ti.com/tool/download/CCSTUDIO)
(Project → Import CCS Projects), install [SimpleLink Low-Power F2 SDK 8.32.0.07](https://www.ti.com/tool/download/SIMPLELINK-LOWPOWER-F2-SDK)
and make sure the project references it, then build Release. SysConfig generates the
I2S/I2C/BLE files at compile time. Flash and debug over the on-board XDS110.

The project still defines `CACHE_AS_RAM` in Release (it only declares the GPRAM linker
region, which stays empty) and `main()` enables the instruction cache unconditionally, so
a plain Release build is the ship configuration: PCM audio through a 4 KB SRAM ring with
the cache on.

## Usage

1. Build Release in CCS and flash `Release/basic_ble_tts_CC26X2R1_LAUNCHXL_tirtos7_ticlang.hex`.
   Attach the [CC3200AUDBOOST](https://www.ti.com/tool/CC3200AUDBOOST) to a [CC26X2R1 LaunchPad](https://www.ti.com/tool/LAUNCHXL-CC26X2R1)
   and put a speaker on its output jack.
2. Connect with any BLE central (TI SimpleLink Connect phone app, `host_test` on another LaunchPad)
   and look for service `FFF6`.
3. Write a sentence (UTF-8/ASCII, up to 255 bytes) to `FFF7`.
4. Audio plays while the text renders. Read `FFF8` to check busy/done.

## Source layout

```
├── tts/                      # the ported engine
│   ├── frontend.c            #   dictionary + spelling rules → phone stream
│   ├── plan.c                #   duration/pitch planning
│   ├── predict.c             #   duration/pitch network
│   ├── spectrum.c            #   40-band log spectrum network
│   ├── synth.c               #   source-filter synthesis, streaming renderer
│   ├── fft.c                 #   256-pt radix-4 FFT
│   ├── adpcm.c               #   IMA ADPCM encoder/decoder
│   ├── dicts.c               #   word table + spelling rules
│   ├── weights.c             #   15,178 int8 weights
│   └── tts.c, tts.h          #   public API
├── app/
│   ├── Profiles/tts_profile.c/.h   # TI TTS GATT service
│   ├── app_main.c                  # starts TTS at stack-init-done
│   └── app_tts_audio.c             # producer task / ring / I2S pipeline
├── AudioCodec.c/.h, TI3254.h       # TLV320AIC3254 codec driver
└── basic_ble.syscfg                # I2S + I2C + BLE configuration
```

## Credits

Ported from small-tts, which is based on Vox Lilt, adapted from the HTS Working Group's
[CMU ARCTIC SLT 1.05](https://hts-engine.sourceforge.net/) voice
([CC BY 3.0](https://creativecommons.org/licenses/by/3.0/)). See
[small-tts/HTS-COPYING.txt](../small-tts/HTS-COPYING.txt) for credits and terms.
The BLE side is TI's `basic_ble` example from the SimpleLink SDK.