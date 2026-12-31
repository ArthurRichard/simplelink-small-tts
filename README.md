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
                    →  synth (source-filter)  →  PCM or ADPCM  →  ring  →  I2S ISR  →  codec  →  speaker
```

Playback starts while rendering is still going. A TI-RTOS producer task renders 1 KB chunks
into the ring buffer while the I2S interrupt pulls samples out and plays them, so synthesis
and playback overlap at roughly 1.0x realtime.

## Audio format: PCM or ADPCM

Two independent knobs in [`app/app_tts_audio.c`](app/app_tts_audio.c) choose the codec and
the ring's location. Both default off `CACHE_AS_RAM` — TI's linker preprocessor symbol that
turns the 8 KB instruction cache into general-purpose RAM (GPRAM) at `0x11000000` — so a
plain build behaves exactly as it always did.

| | `TTS_AUDIO_PCM` | default | override |
|---|---|---|---|
| Codec | 1 = 8-bit PCM, 0 = IMA ADPCM | `CACHE_AS_RAM` | `-DTTS_AUDIO_PCM=0` |
| Ring location | 1 = GPRAM, 0 = SRAM | `CACHE_AS_RAM` | `-DTTS_RING_GPRAM=0` |

`TTS_RING_GPRAM` cannot be forced on without `CACHE_AS_RAM`: the linker only declares the
GPRAM region under that guard, and the file `#error`s if you try. The four combinations:

| Format | Ring | Ring size | When |
|---|---|---:|---|
| PCM | GPRAM | 8 KB | **default.** Best quality, and the 8 KB goes back to the SRAM heap |
| PCM | SRAM | 8 KB | devices with SRAM to spare that want the cache on |
| ADPCM | GPRAM | 4 KB | frees 4 KB of SRAM while keeping the cache off |
| ADPCM | SRAM | 4 KB | the cache stays on; default when `CACHE_AS_RAM` is absent |

The ring size follows the codec, not the location: 8-bit PCM stores one byte per sample,
ADPCM packs two samples into a byte. So a PCM ring is 512 ms of audio and an ADPCM ring is
1000 ms.

Two things have to agree for the GPRAM build:

- **`CACHE_AS_RAM` must reach the compiler, the linker *and* `main.c`.** The linker command
  file uses it to declare the `GPRAM` region and the `.gpram_ring` section, and
  [`common/Startup/main.c`](common/Startup/main.c) only leaves VIMS alone when it sees the
  define — otherwise it calls `VIMSConfigure()` and `VIMSModeSet()` at runtime, the cache
  comes back on, and the first ring write faults. This is the single most common way to
  break the GPRAM build.
- **Only the ring buffer goes in GPRAM.** Everything else stays in SRAM, so the OSAL heap
  and the BLE stack keep the space they had before.

### GPRAM and the NV object driver

`nvocmp.c` in the SDK uses `GPRAM_BASE` as an 8 KB scratch buffer for NV reads, searches and
compaction whenever `NVOCMP_RAM_OPTIMIZATION` is *not* defined — which is the default. A
read-only NV page is fine, but a write or compaction landing mid-utterance would scribble
over the ring buffer. If audio ever glitches in step with BLE activity, add
`-DNVOCMP_RAM_OPTIMIZATION` to the compiler; it trades ~500 B of SRAM
(`nvocmp.c`'s `tBuffer[]`) for never touching GPRAM.

### Devices with more RAM do not need any of this

The cache-as-RAM detour exists because the CC2652R1 has only 80 KB of SRAM, and the TTS
engine's static pools leave the BLE heap around 16 KB. GPRAM is the same 8 KB on every device
in the SDK, so it is worth a tenth of SRAM here — and close to nothing elsewhere. SRAM and
flash sizes below are from the SDK's own linker command files:

| Family | Example parts | SRAM | Flash | 8 KB ring as a share of SRAM |
|---|---|---:|---:|---:|
| CC13x2 / CC26x2 | CC2652R1, CC1352R1 | 80 KB | 352 KB | 10% |
| CC13x2x7 / CC26x2x7 | CC1312R7, CC2652P7 | 144 KB | 720 KB | 5.5% |
| CC13x4 / CC26x4 | CC1314R10, CC2674P10 | 256 KB | 1 MB | 3% |

On an x2x7 or x4 part there is no reason to give up the instruction cache. Two ways to build:

- Drop `CACHE_AS_RAM` entirely — ADPCM, 4 KB ring in SRAM, cache on.
- Keep `CACHE_AS_RAM` and add `-DTTS_RING_GPRAM=0` — PCM at full quality, 8 KB ring in SRAM,
  cache off. Only worth it if you want PCM specifically; the cache is off either way.

For PCM *and* the cache you would have to leave `CACHE_AS_RAM` undefined and force
`-DTTS_AUDIO_PCM=1`, which does work — the ring simply lives in SRAM. That is the combination
that the decoupling exists for.

Porting means a device change plus the matching linker command file: this project uses
`cc13x2_cc26x2_app_tirtos7.cmd`, and the SDK ships `cc13x2x7_cc26x2x7_*` and
`cc13x4_cc26x4_*` equivalents. The `CACHE_AS_RAM` guards in the `.cmd` and `main.c` are TI's
rather than mine, so they carry over as-is.

## Differences from the original

| | small-tts | this port |
|---|---|---|
| Language | one Python file, 26.5 KiB, no dependencies | C in several modules (`tts/`, ~150 KiB source with weight tables), no malloc |
| Weights | 15,178 parameters, entropy-packed (base-92) in a string, unpacked to floats at runtime | same 15,178 parameters quantized to `int8`; 14.8 KB in flash, no unpack step |
| Output | builds the whole recording in memory | streams 16 kHz mono audio into a ring buffer as it renders: 8-bit PCM in GPRAM when `CACHE_AS_RAM` is on, IMA ADPCM in SRAM when it is off |
| Memory | any length, all in RAM | static pools for one sentence at a time (up to 768 frames, ~3.8 s, and 192 phones); text longer than that gets truncated |
| Runs on | desktop | CC2652R1 Cortex-M4F, BLE-Stack 5, TI-RTOS |
| API | `speak(text) -> PCM` | `tts_speak()` / `tts_speak_wav()` / `tts_speak_adpcm()`. PCM matches the reference bit for bit |

The rest of the algorithm is the same as the reference: dictionary and spelling-to-phones
frontend, duration/pitch network, spectrum network on 5 ms frames, pulse-train and
filtered-noise excitation, 256-point FFT, 40 log bands.

## Memory and performance

Measured on the target (CC2652R1, Release build, tiarmclang -O2). Numbers come from the
linker map and the XDS110 debug output.

### Memory

Figures below are from the Release linker map with `CACHE_AS_RAM` on (PCM build).

| | Size | Notes |
|---|---:|---|
| Flash, whole image | 238,868 B (233 KB) | of 352 KB; BLE stack, TI-RTOS, drivers and TTS together |
| SRAM, static | 59,384 B (58.0 KB) | of 80 KB; the rest is the auto-sized OSAL heap |
| GPRAM (cache-as-RAM) | 8,192 B (8 KB), all used | the PCM ring buffer, `.gpram_ring` at 0x11000000 |
| TTS engine (`tts/*.o`) | 56.5 KB flash / 38.2 KB RAM | synth, frontend, dicts, spectrum, plan, predict, FFT, ADPCM, weights |
| Weights | 14.8 KB flash, 0 RAM | 15,178 int8 values |
| Audio pipeline + codec + GATT | 7.3 KB flash / 8.6 KB RAM | 4 KB producer stack, 10x256 B I2S buffers (the ring is in GPRAM) |
| Free OSAL heap after BLE boot | 16,168 B (15.8 KB) | `heapStart` 0x2000FCD8 → `heapEnd` 0x20013C00 |

In the ADPCM build the ring is 4 KB smaller and lives in SRAM, so static SRAM rises by
4 KB and the free heap drops by the same amount; GPRAM is unused and the instruction cache
is back on.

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

Fast math: profiling showed that transcendental functions (`expf`, `cosf`, etc.) dominate
render time at ~57% of cycles in the band-mix loop, predictor, and spectrum post-processing.
The code now uses [`tts/fastmath.h`](tts/fastmath.h), which provides single-precision
approximations (~1e-7 relative error, well below int16 PCM quantization) implemented with
polynomial Horner evaluation and bit tricks. On the Cortex-M4F FPU, `fast_expf()` runs in
8-15 cycles vs 20-40 for libc `expf()`, and `fast_sincosf()` computes sin and cos together
in ~40 cycles. The rendered audio is unchanged to the ear.

### BLE memory tuning

The OSAL heap (~16 KB) is shared with everything else, so the BLE stack is trimmed in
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

Writing new text while something is playing stops the current utterance: the decoder state
resets (ADPCM build only) and the ring is re-wound, so stale audio is overwritten.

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

The project ships with `CACHE_AS_RAM` defined in Release, so a plain Release build is the PCM
build with the ring in GPRAM. `CACHE_AS_RAM` is TI's and is set in two places:

- *Build → ARM Compiler → Define symbol* — `CACHE_AS_RAM` (compiler `-D`, reaches `main.c`)
- *Build → ARM Linker → Define symbol* — `CACHE_AS_RAM=1` (linker `--define`, reaches the `.cmd`)

Dropping only one of the two does not give you a clean build either: with only the linker
side set, `main.c` still turns the cache back on and GPRAM becomes unreachable.

To pick a different codec or ring location without touching `CACHE_AS_RAM`, add
`TTS_AUDIO_PCM=0` or `TTS_RING_GPRAM=0` to the compiler defines. See
[Audio format](#audio-format-pcm-or-adpcm).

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
│   ├── adpcm.c               #   IMA ADPCM encoder/decoder (ADPCM build only)
│   ├── dicts.c               #   word table + spelling rules
│   ├── weights.c             #   15,178 int8 weights (auto-generated)
│   └── tts.c, tts.h          #   public API (PCM / WAV / ADPCM)
├── app/
│   ├── Profiles/tts_profile.c/.h   # TI TTS GATT service (0xFFF6/F7/F8)
│   ├── app_main.c                  # starts TTS at stack-init-done
│   └── app_tts_audio.c             # producer task / ring / I2S pipeline; picks PCM vs ADPCM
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
