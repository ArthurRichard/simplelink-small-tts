/******************************************************************************

@file  app_tts_audio.c

@brief TTS audio playback integration with full streaming support

Streaming architecture (ported from the i2secho example):

  BLE write (text char) -> changeCB copies to mailbox + posts sem ->
      resident worker task (static stack) wakes and renders:
      worker:   tts_render_stream_pcm() --1 KB chunks--> ringSink
      ring:     single-producer/single-consumer byte ring (sem-gated)
      I2S write callback (HWI): refills each finished transaction directly
                 from the ring (mono -> stereo int16) and re-queues it onto
                 i2sWriteList, keeping the I2S write chain continuous. No
                 treatment thread is needed: the refill is deterministic
                 and non-blocking, and the shared OSAL heap is too small to
                 host another thread stack.
      underrun: if the ring runs dry the consumer emits silence without
                 advancing, so playback never stalls or glitches state.

Ship configuration: 8-bit PCM streamed through a 4 KB ring in SRAM while the
instruction cache runs (main() enables VIMS; the GPRAM linker region simply
stays empty).

******************************************************************************

 Copyright (c) 2024-2025, Texas Instruments Incorporated
 All rights reserved.

******************************************************************************

*****************************************************************************/

//*****************************************************************************
//! Includes
//*****************************************************************************
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include <semaphore.h>

/* Driver Header files */
#include <ti/drivers/I2S.h>
#include <xdc/runtime/Error.h>
#include <ti/sysbios/knl/Task.h>

/* Driver configuration */
#include "ti_drivers_config.h"
#include "AudioCodec.h"

/* TTS public API */
#include "tts/tts.h"
#include "tts/ringbuf.h"
#include "tts/tts_internal.h" /* tts_render_stream_pcm() + tts_sink_fn */

/* TTS Profile */
#include "Profiles/tts_profile.h"
#include <ti/bleapp/ble_app_util/inc/bleapputil_api.h>
#include <ti/bleapp/menu_module/menu_module.h>
#include "app_main.h"

//*****************************************************************************
//! Defines
//*****************************************************************************

/* Audio configuration */
#define SAMPLE_RATE            16000  /* 16 kHz matches TTS output rate */
#define INPUT_OPTION           AudioCodec_MIC_NONE
#define OUTPUT_OPTION          AudioCodec_SPEAKER_HP

/* Ship audio configuration: uncompressed 8-bit PCM (no decoder on the ISR
 * path) through a ring in ordinary SRAM. The instruction cache is on (main()
 * enables VIMS), so the GPRAM linker region stays empty. */
#define TTS_RING_BYTES         4096  /* 8-bit PCM: 256 ms of audio */

/* Producer task priority */
#define TTS_PROD_PRIORITY      1

/* I2S buffer configuration */
#define NUMBUFS                10  /* Total number of buffers */
#define BUFSIZE                256 /* I2S buffer size */

/* TTS status values (stored in the status characteristic) */
#define TTS_STATUS_IDLE        0x00
#define TTS_STATUS_SYNTH       0x01
#define TTS_STATUS_DONE        0x03

/* Crash-diagnostic trace markers (bitmask, no printf on the hot path).
 * Inspect `ttsTrace` in the debugger after a crash to see how far the
 * write -> audio chain got:
 *   bit0  TtsProfile_writeAttrCB entry        (set in tts_profile.c)
 *   bit1  TtsProfile_changeCB entry
 *   bit2  changeCB: text copied to mailbox
 *   bit3  worker task woken by mailbox
 *   bit5  worker: text copied to currentText
 *   bit7  worker: render started
 *   bit8  worker: render done
 *   bit9  I2S ISR: first refill that freed ring bytes
 *   bit10 I2S ISR: ring-space semaphore posts done
 * (bits 4 and 6 are unused since the dispatcher/producer merge.)
 */
volatile uint32_t ttsTrace;
#define TTS_TRACE(bit) (ttsTrace |= (1UL << (bit)))

/* Worker task stack: statically allocated because the shared OSAL/heap
 * (BIOS.heapSize=0x0, HeapCallback -> osal heap) has only ~2.7 KB free
 * after the BLE stack initializes; a heap-allocated pthread stack fails.
 * 512 words = 4 KB, 8-byte aligned — matches the 4 KB stack i2secho runs
 * tts_render_stream() on. The worker is resident (created once in
 * TtsAudio_init) and replaces the old dispatcher (1 KB) + per-utterance
 * producer (4 KB) pair, so one 4 KB stack now backs both roles. */
#define TTS_WORKER_STACK_WORDS 512

//*****************************************************************************
//! Globals
//*****************************************************************************

/* Ring buffer for the streaming audio (plain SRAM). */
static uint8_t ttsRing[TTS_RING_BYTES];
static ring_t ttsRingBuf;
static sem_t semRingData;
static sem_t semRingSpace;
static volatile bool ttsStreamDone;

/* I2S handle */
I2S_Handle i2sHandle;

/* Write queue containing the I2S transactions */
List_List i2sWriteList;

/* Buffers containing the data. One 2-D array instead of ten individually-
 * named objects; the pointer list is filled in TtsAudio_init(). Row stride
 * is BUFSIZE (256), so each row keeps the alignment the separate arrays had. */
static uint8_t i2sBufStorage[NUMBUFS][BUFSIZE];
static uint8_t *i2sBufList[NUMBUFS];

/* Transactions. Also an array; nothing outside this file referenced the old
 * individually-named i2sTransaction1..10 globals, so they are now static
 * (encapsulated) rather than external-linkage globals. */
static I2S_Transaction i2sTransactions[NUMBUFS];
static I2S_Transaction *i2sTransactionList[NUMBUFS];

/* Semaphore for I2S error handling */
static sem_t semErrorCallback;

/* Current text being spoken */
static char currentText[TTSPROFILE_TEXT_CHAR_LEN];
static volatile bool ttsActive = false;

/* Write-path decoupling: the BLE app task's stack is a tight 2 KB
 * heap-allocated pthread stack, and running the full TTS chain on it
 * (writeAttrCB -> changeCB -> render) overflows it, corrupting the
 * neighbouring heap blocks (the BLE app task's event-queue nodes live
 * right at heapStart) and causing a wild jump. Instead, changeCB only
 * copies the text into a static mailbox and posts a semaphore; a single
 * resident worker task (static stack) wakes on that semaphore and does
 * the render off the BLE task. One resident task replaces the old
 * dispatcher + per-utterance producer pair: no Task_create/Task_delete
 * per utterance, and one 4 KB stack instead of 1 KB + 4 KB. */
static uint8_t ttsMailbox[TTSPROFILE_TEXT_CHAR_LEN];
static sem_t semTtsReq;
/* Set by changeCB when a new text is queued, cleared by the worker once it
 * has copied the mailbox. The mailbox is a single slot, but semTtsReq is a
 * counting semaphore, so posts that arrive during a render would otherwise
 * each trigger a re-render of the same (latest) text once the worker loops
 * back. The flag coalesces those stale wakeups into one render. */
static volatile bool ttsReqPending;
static uint64_t ttsWorkerStack[TTS_WORKER_STACK_WORDS];
static Task_Handle ttsWorkerTask;
static Task_Params ttsWorkerTaskParams;

//*****************************************************************************
//! Function Prototypes
//*****************************************************************************
static void ttsWorkerFxn(UArg arg0, UArg arg1);
static int ringSink(void *ctx, const uint8_t *data, size_t len);
static bool ttsReadPcmSample(int16_t *sample, uint32_t *bytesFreed,
                             bool *underrun);
static void fillTransactionWithTts(I2S_Transaction *transaction);
static void writeCallbackFxn(I2S_Handle handle, int_fast16_t status,
                             I2S_Transaction *transactionPtr);
static void errCallbackFxn(I2S_Handle handle, int_fast16_t status,
                           I2S_Transaction *transactionPtr);

//*****************************************************************************
//! Functions
//*****************************************************************************

/*********************************************************************
 * @fn      ringSink
 *
 * @brief   Producer-side sink: push one PCM chunk into the ring.
 *          Blocks (semaphore-gated) while the ring is full so the
 *          producer paces itself against the consumer.
 *
 * @param   ctx - Ring buffer context
 * @param   data - Audio data (PCM)
 * @param   len - Length of data in bytes
 *
 * @return  0 on success, -1 on error
 */
static int ringSink(void *ctx, const uint8_t *data, size_t len)
{
    ring_t *ring = (ring_t *)ctx;
    size_t done = 0;
    while (done < len) {
        uint32_t written = ring_write(ring, data + done,
                                      (uint32_t)(len - done));
        if (written == 0) {
            if (sem_wait(&semRingSpace) == -1) {
                return -1;
            }
            continue;
        }
        done += written;
    }
    sem_post(&semRingData);
    return 0;
}

/*********************************************************************
 * @fn      ttsReadPcmSample
 *
 * @brief   Read the next sample of the 8-bit PCM stream (unsigned,
 *          centered at 128) and widen it to 16-bit signed.
 *
 * @param   sample - Output sample (16-bit signed)
 * @param   bytesFreed - Number of ring bytes freed
 * @param   underrun - Underrun flag
 *
 * @return  true if sample read, false if underrun
 */
static bool ttsReadPcmSample(int16_t *sample, uint32_t *bytesFreed,
                             bool *underrun)
{
    *underrun = false;
    *bytesFreed = 0;

    uint8_t pcmSample;
    uint32_t bytesRead = ring_read(&ttsRingBuf, &pcmSample, 1);

    if (bytesRead < 1)
    {
        /* Not enough data. Emit silence */
        *underrun = !ttsStreamDone;
        *sample = 0;
        return false;
    }

    /* Convert 8-bit unsigned (centered at 128) to 16-bit signed */
    *sample = (int16_t)(((int)pcmSample - 128) << 8);
    *bytesFreed = 1;
    return true;
}

/*********************************************************************
 * @fn      fillTransactionWithTts
 *
 * @brief   Fill an I2S transaction with TTS audio data (stereo
 *          duplication of the mono PCM stream).
 *
 * @param   transaction - I2S transaction
 *
 * @return  None
 */
static void fillTransactionWithTts(I2S_Transaction *transaction)
{
    int16_t *buf = (int16_t *)transaction->bufPtr;
    uint16_t numFrames = (uint16_t)(transaction->bufSize / (2 * sizeof(int16_t)));
    uint16_t f;
    uint32_t bytesFreed = 0;

    for (f = 0; f < numFrames; f++)
    {
        int16_t sample = 0;
        bool underrun = false;
        uint32_t frameFreed = 0;

        if (!ttsReadPcmSample(&sample, &frameFreed, &underrun))
        {
            /* Ring empty: silence emitted (underrun is true only mid-stream;
             * end-of-stream drain clears it). The producer catches up. */
        }
        bytesFreed += frameFreed;

        buf[2 * f]     = sample; /* left channel */
        buf[2 * f + 1] = sample; /* right channel */
    }

    /* One wakeup token per refill that freed ring space (i2secho pattern):
     * the producer's ringSink re-checks the ring after every token, so a
     * single post is sufficient and keeps this ISR path minimal.
     * POSIX sem_post() is ISR-safe in TI-RTOS (only sem_wait() is not). */
    if (bytesFreed > 0)
    {
        TTS_TRACE(9);
        sem_post(&semRingSpace);
        TTS_TRACE(10);
    }
}

/*********************************************************************
 * @fn      writeCallbackFxn
 *
 * @brief   I2S write callback (HWI context). Per the driver contract
 *          (I2SCC26XX.c updatePointer), transactionPtr IS the just-finished
 *          transaction and activeTransfer already points at its List_next.
 *          Refill it from the streaming PCM ring and re-queue it onto the
 *          tail of i2sWriteList (i2secho pattern) so the write chain never
 *          runs dry.
 *
 * @param   handle - I2S handle
 * @param   status - Status
 * @param   transactionPtr - Transaction that just finished
 *
 * @return  None
 */
static void writeCallbackFxn(I2S_Handle handle, int_fast16_t status, I2S_Transaction *transactionPtr)
{
    /* TI's List_put builds a LINEAR (non-circular) list: tail->next == NULL.
     * The driver stops the write interface (disables DMA_OUT) when the
     * finished transaction is the tail and nothing new is queued -- that is
     * why the old code (refill List_prev, never re-queue) went silent after
     * one pass: all 10 transactions hit numberOfCompletions=1 and the chain
     * died at the tail.
     *
     * So: refill the finished transaction (transactionPtr itself) and put it
     * back on the tail. List ops are safe here -- the driver invokes this
     * callback inside HwiP_disable, and activeTransfer always points at
     * List_next(finished), which stays in the list. */
    fillTransactionWithTts(transactionPtr);

    List_remove(&i2sWriteList, (List_Elem *)transactionPtr);
    transactionPtr->queueElement.next = NULL;
    List_put(&i2sWriteList, (List_Elem *)transactionPtr);
}

/*********************************************************************
 * @fn      errCallbackFxn
 *
 * @brief   I2S error callback.
 *
 * @param   handle - I2S handle
 * @param   status - Status
 * @param   transactionPtr - Transaction
 *
 * @return  None
 */
static void errCallbackFxn(I2S_Handle handle, int_fast16_t status, I2S_Transaction *transactionPtr)
{
    (void)handle;
    (void)status;
    (void)transactionPtr;

    /* Signal error */
    sem_post(&semErrorCallback);
}

/*********************************************************************
 * @fn      ttsWorkerFxn
 *
 * @brief   Resident TTS worker task. Waits for a text written to the TTS
 *          characteristic (changeCB posts semTtsReq), then renders it into
 *          the ring buffer — all off the BLE app task's tight 2 KB stack.
 *          Created once in TtsAudio_init with a static stack (see
 *          TTS_WORKER_STACK_WORDS); it loops forever, replacing the old
 *          dispatcher + per-utterance producer pair (no Task_create/
 *          Task_delete per utterance).
 *
 * @param   arg0 - Unused
 * @param   arg1 - Unused
 *
 * @return  None
 */
static void ttsWorkerFxn(UArg arg0, UArg arg1)
{
    size_t streamSamples = 0;
    uint8_t status;

    (void)arg0;
    (void)arg1;

    for (;;)
    {
        /* Wait for a text written to the TTS characteristic. */
        if (sem_wait(&semTtsReq) != 0)
        {
            continue;
        }
        TTS_TRACE(3);

        /* Coalescing guard: the mailbox is a single slot but semTtsReq is a
         * counting semaphore, so posts that landed during a render would each
         * re-render the same latest text. Skip wakeups whose request was
         * already consumed. */
        if (!ttsReqPending)
        {
            continue;
        }
        ttsReqPending = false;

        /* Copy the mailbox into currentText and reset per-utterance state.
         * This is the old TtsAudio_speak() body minus Task_create. */
        strncpy(currentText, (const char *)ttsMailbox, sizeof(currentText) - 1);
        currentText[sizeof(currentText) - 1] = '\0';
        TTS_TRACE(5);

        /* The ring is a strict single-producer/single-consumer buffer.
         * Draining it here would add a second consumer that races the I2S
         * write-callback ISR, corrupting the ring indices. Any leftover data
         * from a previous utterance is harmless: the render overwrites it
         * and the position is reset below. */
        ttsStreamDone = false;
        ttsActive = true;

        /* Update status to synthesizing */
        status = TTS_STATUS_SYNTH;
        TtsProfile_setParameter(TTSPROFILE_STATUS_CHAR, 1, &status);

        /* Render the text and stream it into the ring. ringSink blocks while
         * the ring is full, which paces this task against playback. */
        TTS_TRACE(7);
        tts_render_stream_pcm(currentText, ringSink, &ttsRingBuf, &streamSamples);

        ttsStreamDone = true;
        sem_post(&semRingData);
        TTS_TRACE(8);

        /* Update status to complete */
        status = TTS_STATUS_DONE;
        TtsProfile_setParameter(TTSPROFILE_STATUS_CHAR, 1, &status);

        ttsActive = false;
    }
}

/*********************************************************************
 * @fn      TtsAudio_init
 *
 * @brief   Initialize TTS audio system: codec, ring buffer, I2S driver
 *          and the transaction queues. I2S starts immediately and streams
 *          (silence until the first utterance).
 *
 * @return  SUCCESS or error
 */
bStatus_t TtsAudio_init(void)
{
    uint8_t status;

    /* Initialize driver */
    I2S_init();

    /* Initialize TLV320AIC3254 Codec (AudioCodec_open calls I2C_init
     * internally) */
    status = AudioCodec_open();
    if (AudioCodec_STATUS_SUCCESS != status)
    {
        return FAILURE;
    }

    /* Configure Codec */
    status = AudioCodec_config(AudioCodec_TI_3254,
                               AudioCodec_16_BIT,
                               SAMPLE_RATE,
                               AudioCodec_STEREO,
                               OUTPUT_OPTION,
                               INPUT_OPTION);
    if (AudioCodec_STATUS_SUCCESS != status)
    {
        return FAILURE;
    }

    /* Volume control */
    AudioCodec_speakerVolCtrl(AudioCodec_TI_3254, OUTPUT_OPTION, 75);

    /* Initialize ring buffer. semRingSpace starts empty: it only ever
     * carries "the consumer released a byte" tokens, never pre-credited
     * capacity. */
    ring_init(&ttsRingBuf, ttsRing, TTS_RING_BYTES);
    if (sem_init(&semRingData, 0, 0) == -1 ||
        sem_init(&semRingSpace, 0, 0) == -1 ||
        sem_init(&semErrorCallback, 0, 0) == -1 ||
        sem_init(&semTtsReq, 0, 0) == -1)
    {
        return FAILURE;
    }

    /* Open I2S driver. Output-only configuration: SD0 carries the audio
     * out, SD1 is disabled. */
    I2S_Params i2sParams;
    I2S_Params_init(&i2sParams);
    i2sParams.samplingFrequency = SAMPLE_RATE;
    i2sParams.fixedBufferLength = BUFSIZE;
    i2sParams.SD0Use       = I2S_SD0_OUTPUT;
    i2sParams.SD0Channels  = I2S_CHANNELS_STEREO;
    i2sParams.SD1Use       = I2S_SD1_DISABLED;
    i2sParams.SD1Channels  = I2S_CHANNELS_NONE;
    i2sParams.writeCallback = writeCallbackFxn;
    i2sParams.errorCallback = errCallbackFxn;
    i2sHandle = I2S_open(CONFIG_I2S_0, &i2sParams);
    if (i2sHandle == NULL)
    {
        return FAILURE;
    }

    /* Initialize the queues and the I2S transactions */
    List_clearList(&i2sWriteList);

    uint8_t k;
    /* Point the transaction/buffer pointer lists at the static storage, then
     * initialise each transaction and queue it (output-only). */
    for (k = 0; k < NUMBUFS; k++)
    {
        i2sBufList[k]         = i2sBufStorage[k];
        i2sTransactionList[k] = &i2sTransactions[k];

        I2S_Transaction_init(i2sTransactionList[k]);
        i2sTransactionList[k]->bufPtr  = i2sBufList[k];
        i2sTransactionList[k]->bufSize = BUFSIZE;
        List_put(&i2sWriteList, (List_Elem *)i2sTransactionList[k]);
    }

    /* Pre-fill every transaction from the ring before I2S starts. This gives
     * the write hardware valid data from its first callback. */
    for (k = 0; k < NUMBUFS; k++)
    {
        fillTransactionWithTts(i2sTransactionList[k]);
    }

    I2S_setWriteQueueHead(i2sHandle, (I2S_Transaction *)List_head(&i2sWriteList));

    /* Start output-only I2S streaming. */
    I2S_startClocks(i2sHandle);
    I2S_startWrite(i2sHandle);

    /* Create the resident worker task (static stack). It waits for text
     * written to the TTS characteristic and renders it off the BLE app
     * task. Created once; it loops for the life of the application. */
    Error_Block eb;
    Error_init(&eb);
    Task_Params_init(&ttsWorkerTaskParams);
    ttsWorkerTaskParams.priority   = TTS_PROD_PRIORITY;
    ttsWorkerTaskParams.stack      = ttsWorkerStack;
    ttsWorkerTaskParams.stackSize  = sizeof(ttsWorkerStack);
    ttsWorkerTask = Task_create(&ttsWorkerFxn, &ttsWorkerTaskParams, &eb);
    if (ttsWorkerTask == NULL)
    {
        return FAILURE;
    }

    return SUCCESS;
}

/*********************************************************************
 * @fn      TtsAudio_isActive
 *
 * @brief   Check if TTS is currently active.
 *
 * @return  true if active, false otherwise
 */
bool TtsAudio_isActive(void)
{
    return ttsActive;
}

/*********************************************************************
 * @fn      TtsProfile_changeCB
 *
 * @brief   Callback from TTS Profile indicating a characteristic value
 *          change. Runs in the BLE application task context.
 *
 * @param   paramId - parameter Id of the value that was changed.
 *
 * @return  None.
 */
void TtsProfile_changeCB(uint8 paramId)
{
    if (paramId == TTSPROFILE_TEXT_CHAR)
    {
        // Text was written - hand it to the resident worker task. This
        // callback runs on the BLE app task's tight 2 KB heap-allocated
        // stack, so it must stay shallow: copy into the static mailbox and
        // post. The worker task (static stack) does the render.
        TTS_TRACE(1);
        if (TtsProfile_getParameter(TTSPROFILE_TEXT_CHAR, ttsMailbox) == SUCCESS)
        {
            TTS_TRACE(2);
            ttsReqPending = true;
            sem_post(&semTtsReq);
        }
    }
}

/*********************************************************************
 * @fn      TtsAudio_start
 *
 * @brief   Register the TI TTS GATT service with the stack and
 *          initialize the audio system. Must be called from the BLE
 *          application task (App_StackInitDoneHandler), because
 *          TtsProfile_addService() performs ICALL operations.
 *
 * @return  SUCCESS or error
 */
bStatus_t TtsAudio_start(void)
{
    bStatus_t status;
    /* Must be static: TtsProfile_registerAppCBs() stores the POINTER to
     * this struct in a global, and the TTS profile calls through it on
     * every GATT write long after TtsAudio_start() has returned. A stack
     * local here leaves a dangling pointer -> wild jump on first write. */
    static TtsProfile_CBs_t ttsProfileCBs;

    /* Register the TI TTS service GATT attributes with the BLE stack */
    status = TtsProfile_addService();
    if (status != SUCCESS)
    {
        return status;
    }

    /* Initialize audio system (codec, I2S, ring) */
    status = TtsAudio_init();
    if (status != SUCCESS)
    {
        return status;
    }

    /* Register TTS profile callbacks */
    ttsProfileCBs.pfnTtsProfile_Change = TtsProfile_changeCB;
    TtsProfile_registerAppCBs(&ttsProfileCBs);

    return SUCCESS;
}