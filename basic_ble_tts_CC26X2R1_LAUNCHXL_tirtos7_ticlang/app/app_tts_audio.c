/******************************************************************************

@file  app_tts_audio.c

@brief TTS audio playback integration with full streaming support

Streaming architecture (ported from the i2secho example):

  BLE write (text char) -> TtsAudio_speak() -> producer task (static stack)
      producer: tts_render_stream() --512-byte IMA ADPCM chunks--> ringSink
      ring:     single-producer/single-consumer byte ring (sem-gated)
      I2S write callback (HWI): refills each finished transaction directly
                 from the ring (ADPCM -> stereo int16) and re-queues it onto
                 i2sWriteList, keeping the I2S write chain continuous. No
                 treatment thread is needed: the refill is deterministic
                 and non-blocking, and the shared OSAL heap is too small to
                 host another thread stack.
      underrun: if the ring runs dry the decoder emits silence without
                 advancing, so playback never stalls or glitches state.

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
#include "tts/adpcm.h"
#include "tts/ringbuf.h"
#include "tts/tts_internal.h" /* tts_render_stream() + tts_sink_fn */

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

/* Ring buffer configuration */
#define TTS_RING_BYTES         4096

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
 *   bit3  dispatcher task woken by mailbox
 *   bit4  TtsAudio_speak entry
 *   bit5  speak: text copied to currentText
 *   bit6  speak: producer task created
 *   bit7  producer: render started
 *   bit8  producer: render done
 *   bit9  I2S ISR: first refill that freed ring bytes
 *   bit10 I2S ISR: ring-space semaphore posts done
 */
volatile uint32_t ttsTrace;
#define TTS_TRACE(bit) (ttsTrace |= (1UL << (bit)))

/* Producer task stack: statically allocated because the shared OSAL/heap
 * (BIOS.heapSize=0x0, HeapCallback -> osal heap) has only ~2.7 KB free
 * after the BLE stack initializes; a heap-allocated pthread stack fails. */
#define TTS_PROD_STACK_WORDS   512   /* 4 KB, 8-byte aligned — matches the
                                      * 4 KB producer stack i2secho runs
                                      * tts_render_stream() on */

//*****************************************************************************
//! Globals
//*****************************************************************************

/* Ring buffer for streaming ADPCM data */
static uint8_t ttsRing[TTS_RING_BYTES];
static ring_t ttsRingBuf;
static sem_t semRingData;
static sem_t semRingSpace;
static volatile bool ttsStreamDone;

/* I2S handle */
I2S_Handle i2sHandle;

/* Write queue containing the I2S transactions */
List_List i2sWriteList;

/* Buffers containing the data */
static uint8_t buf1[BUFSIZE];
static uint8_t buf2[BUFSIZE];
static uint8_t buf3[BUFSIZE];
static uint8_t buf4[BUFSIZE];
static uint8_t buf5[BUFSIZE];
static uint8_t buf6[BUFSIZE];
static uint8_t buf7[BUFSIZE];
static uint8_t buf8[BUFSIZE];
static uint8_t buf9[BUFSIZE];
static uint8_t buf10[BUFSIZE];
static uint8_t *i2sBufList[NUMBUFS] = {buf1, buf2, buf3, buf4, buf5, buf6, buf7, buf8, buf9, buf10};

/* Transactions */
I2S_Transaction i2sTransaction1;
I2S_Transaction i2sTransaction2;
I2S_Transaction i2sTransaction3;
I2S_Transaction i2sTransaction4;
I2S_Transaction i2sTransaction5;
I2S_Transaction i2sTransaction6;
I2S_Transaction i2sTransaction7;
I2S_Transaction i2sTransaction8;
I2S_Transaction i2sTransaction9;
I2S_Transaction i2sTransaction10;
static I2S_Transaction *i2sTransactionList[NUMBUFS] = {&i2sTransaction1,
                                                        &i2sTransaction2,
                                                        &i2sTransaction3,
                                                        &i2sTransaction4,
                                                        &i2sTransaction5,
                                                        &i2sTransaction6,
                                                        &i2sTransaction7,
                                                        &i2sTransaction8,
                                                        &i2sTransaction9,
                                                        &i2sTransaction10};

/* Semaphore for I2S error handling */
static sem_t semErrorCallback;

/* Playback position tracking */
typedef struct {
    uint8_t  curByte;
    uint32_t sampleInByte; /* 0 = high nibble, 1 = low nibble */
    adpcm_state_t dec;
} tts_play_pos_t;

static tts_play_pos_t ttsPlayPos;

/* Current text being spoken */
static char currentText[TTSPROFILE_TEXT_CHAR_LEN];
static volatile bool ttsActive = false;

/* Static producer stack + task object (see TTS_PROD_STACK_WORDS) */
static uint64_t ttsProducerStack[TTS_PROD_STACK_WORDS];
static Task_Handle ttsProducerTask;
static Task_Params ttsProducerTaskParams;

/* Write-path decoupling: the BLE app task's stack is a tight 2 KB
 * heap-allocated pthread stack, and the full chain
 * writeAttrCB -> changeCB -> getParameter -> speak -> Task_create
 * overflows it, corrupting the neighbouring heap blocks (the BLE app
 * task's event-queue nodes live right at heapStart) and causing a wild
 * jump. Instead, changeCB only copies the text into a static mailbox and
 * posts a semaphore; a resident dispatcher task (static stack) calls
 * TtsAudio_speak() off the BLE task. */
static uint8_t ttsMailbox[TTSPROFILE_TEXT_CHAR_LEN];
static sem_t semTtsReq;
#define TTS_DISPATCH_STACK_WORDS 128 /* 1 KB, enough for speak + Task_create */
static uint64_t ttsDispatchStack[TTS_DISPATCH_STACK_WORDS];
static Task_Handle ttsDispatchTask;
static Task_Params ttsDispatchTaskParams;

//*****************************************************************************
//! Function Prototypes
//*****************************************************************************
static void ttsProducerFxn(UArg arg0, UArg arg1);
static void ttsDispatchFxn(UArg arg0, UArg arg1);
static int ringSink(void *ctx, const uint8_t *adpcm, size_t len);
static bool ttsDecodeSample(tts_play_pos_t *pos, int16_t *sample,
                            uint32_t *bytesFreed, bool *underrun);
static void fillTransactionWithTts(I2S_Transaction *transaction,
                                   tts_play_pos_t *pos);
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
 * @brief   Producer-side sink: push one ADPCM chunk into the ring.
 *          Blocks (semaphore-gated) while the ring is full so the
 *          producer paces itself against the consumer.
 *
 * @param   ctx - Ring buffer context
 * @param   adpcm - ADPCM data
 * @param   len - Length of data
 *
 * @return  0 on success, -1 on error
 */
static int ringSink(void *ctx, const uint8_t *adpcm, size_t len)
{
    ring_t *ring = (ring_t *)ctx;
    size_t done = 0;
    while (done < len) {
        uint32_t written = ring_write(ring, adpcm + done,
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
 * @fn      ttsDecodeSample
 *
 * @brief   Decode the next sample of the continuous stream.
 *
 * @param   pos - Playback position
 * @param   sample - Output sample
 * @param   bytesFreed - Number of ring bytes freed
 * @param   underrun - Underrun flag
 *
 * @return  true if sample decoded, false if underrun
 */
static bool ttsDecodeSample(tts_play_pos_t *pos, int16_t *sample,
                            uint32_t *bytesFreed, bool *underrun)
{
    *underrun = false;
    *bytesFreed = 0;

    if (pos->sampleInByte == 0)
    {
        if (ring_read(&ttsRingBuf, &pos->curByte, 1) == 0)
        {
            /* No byte available. Emit silence but do NOT advance the decoder */
            *underrun = !ttsStreamDone;
            *sample = 0;
            return false;
        }
        (*bytesFreed)++;
    }

    *sample = adpcm_dec_sample(&pos->dec, &pos->curByte, pos->sampleInByte);
    pos->sampleInByte ^= 1u;
    return true;
}

/*********************************************************************
 * @fn      fillTransactionWithTts
 *
 * @brief   Fill an I2S transaction with TTS audio data (stereo
 *          duplication of the mono ADPCM stream).
 *
 * @param   transaction - I2S transaction
 * @param   pos - Playback position
 *
 * @return  None
 */
static void fillTransactionWithTts(I2S_Transaction *transaction,
                                   tts_play_pos_t *pos)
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

        /* ttsDecodeSample() zeroes *bytesFreed on entry and reports the bytes
         * IT freed (0 or 1) for this one sample, so it must be handed a
         * scratch variable that we accumulate here. Passing &bytesFreed
         * directly clobbered the running total on every frame: after the loop
         * bytesFreed held only the last frame's count -- and frame 63 is
         * always an odd, non-reading frame (sampleInByte == 1), so it was
         * always 0. The "bytesFreed > 0" test below therefore never fired,
         * semRingSpace was never posted, and the producer deadlocked the
         * first time the ring filled. */
        if (!ttsDecodeSample(pos, &sample, &frameFreed, &underrun))
        {
            /* Ring empty: silence already emitted */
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
 *          Refill it from the streaming ADPCM ring and re-queue it onto the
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
    fillTransactionWithTts(transactionPtr, &ttsPlayPos);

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
 * @fn      ttsProducerFxn
 *
 * @brief   TTS synthesis producer task: renders the text to ADPCM and
 *          streams it into the ring buffer. Created with Task_create()
 *          and a static stack (see TTS_PROD_STACK_WORDS); it deletes
 *          itself when the utterance is done.
 *
 * @param   arg0 - Unused
 * @param   arg1 - Unused (text is read from currentText)
 *
 * @return  None
 */
static void ttsProducerFxn(UArg arg0, UArg arg1)
{
    size_t streamSamples = 0;
    uint8_t status = TTS_STATUS_SYNTH;

    (void)arg0;
    (void)arg1;

    /* Update status to synthesizing */
    TtsProfile_setParameter(TTSPROFILE_STATUS_CHAR, 1, &status);

    /* Render text to ADPCM stream (blocks in ringSink while ring is full) */
    TTS_TRACE(7);
    tts_render_stream(currentText, ringSink, &ttsRingBuf, &streamSamples);

    ttsStreamDone = true;
    sem_post(&semRingData);
    TTS_TRACE(8);

    /* Update status to complete */
    status = TTS_STATUS_DONE;
    TtsProfile_setParameter(TTSPROFILE_STATUS_CHAR, 1, &status);

    ttsActive = false;

    /* Release the task object; the static stack is reused next utterance */
    Task_delete(&ttsProducerTask);
}

/*********************************************************************
 * @fn      TtsAudio_init
 *
 * @brief   Initialize TTS audio system: codec, ring buffer, ADPCM
 *          decoder, I2S driver and the transaction queues. I2S starts
 *          immediately and streams (silence until the first utterance).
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

    /* Initialize ADPCM decoder */
    adpcm_dec_init(&ttsPlayPos.dec);
    ttsPlayPos.curByte = 0;
    ttsPlayPos.sampleInByte = 0;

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
    /* All transactions are stored in the write queue (output-only). */
    for (k = 0; k < NUMBUFS; k++)
    {
        I2S_Transaction_init(i2sTransactionList[k]);
        i2sTransactionList[k]->bufPtr  = i2sBufList[k];
        i2sTransactionList[k]->bufSize = BUFSIZE;
        List_put(&i2sWriteList, (List_Elem *)i2sTransactionList[k]);
    }

    /* Pre-fill every transaction from the streaming ADPCM ring before I2S
     * starts. This gives the write hardware valid data from its first
     * callback. The pre-fill and the write callback share one cursor
     * (ttsPlayPos): the ADPCM decoder state and the ring tail must advance
     * continuously across both, or playback would re-decode bytes the
     * producer has already recycled. */
    for (k = 0; k < NUMBUFS; k++)
    {
        fillTransactionWithTts(i2sTransactionList[k], &ttsPlayPos);
    }

    I2S_setWriteQueueHead(i2sHandle, (I2S_Transaction *)List_head(&i2sWriteList));

    /* Start output-only I2S streaming. */
    I2S_startClocks(i2sHandle);
    I2S_startWrite(i2sHandle);

    /* Create the resident dispatcher task (static stack). It waits for
     * text written to the TTS characteristic and calls TtsAudio_speak()
     * off the BLE app task. */
    Error_Block eb;
    Error_init(&eb);
    Task_Params_init(&ttsDispatchTaskParams);
    ttsDispatchTaskParams.priority   = TTS_PROD_PRIORITY + 1;
    ttsDispatchTaskParams.stack      = ttsDispatchStack;
    ttsDispatchTaskParams.stackSize  = sizeof(ttsDispatchStack);
    ttsDispatchTask = Task_create(&ttsDispatchFxn, &ttsDispatchTaskParams, &eb);
    if (ttsDispatchTask == NULL)
    {
        return FAILURE;
    }

    return SUCCESS;
}

/*********************************************************************
 * @fn      TtsAudio_speak
 *
 * @brief   Start speaking the given text.
 *
 * @param   text - Text to speak
 * @param   length - Length of text
 *
 * @return  SUCCESS or error
 */
bStatus_t TtsAudio_speak(const char *text, uint16_t length)
{
    TTS_TRACE(4);
    if (text == NULL || length == 0 || ttsActive)
    {
        return INVALIDPARAMETER;
    }

    /* Copy text */
    if (length >= sizeof(currentText))
    {
        length = sizeof(currentText) - 1;
    }
    strncpy(currentText, text, length);
    currentText[length] = '\0';
    TTS_TRACE(5);

    /* Reset state */
    ttsStreamDone = false;
    ttsActive = true;

    /* The ring is a strict single-producer/single-consumer buffer.
     * Draining it here would add a second consumer that races the I2S
     * write-callback ISR, corrupting the ring indices. Any leftover data
     * from a previous utterance is harmless: the producer overwrites it
     * and the decoder is reset below. */

    /* Reset the decoder so a new utterance starts from a clean state */
    adpcm_dec_init(&ttsPlayPos.dec);
    ttsPlayPos.curByte = 0;
    ttsPlayPos.sampleInByte = 0;

    /* Create the producer task with a static stack. The shared OSAL heap
     * has only ~2.7 KB free after BLE stack init, so a heap-allocated
     * pthread stack would fail; Task_create() with a user stack costs only
     * a small Task_Struct (statically allocated here). */
    Error_Block eb;
    Error_init(&eb);
    Task_Params_init(&ttsProducerTaskParams);
    ttsProducerTaskParams.priority   = TTS_PROD_PRIORITY;
    ttsProducerTaskParams.stack      = ttsProducerStack;
    ttsProducerTaskParams.stackSize  = sizeof(ttsProducerStack);
    ttsProducerTask = Task_create(&ttsProducerFxn, &ttsProducerTaskParams, &eb);
    if (ttsProducerTask == NULL)
    {
        ttsActive = false;
        return FAILURE;
    }
    TTS_TRACE(6);

    return SUCCESS;
}

/*********************************************************************
 * @fn      ttsDispatchFxn
 *
 * @brief   Resident dispatcher task: waits for a text written to the
 *          TTS characteristic and calls TtsAudio_speak() off the BLE
 *          app task (whose 2 KB heap-allocated stack cannot host the
 *          full write -> speak -> Task_create chain).
 *
 * @param   arg0 - Unused
 * @param   arg1 - Unused
 *
 * @return  None
 */
static void ttsDispatchFxn(UArg arg0, UArg arg1)
{
    (void)arg0;
    (void)arg1;

    for (;;)
    {
        if (sem_wait(&semTtsReq) == 0)
        {
            TTS_TRACE(3);
            /* A second write while an utterance is active is dropped by
             * speak() (ttsActive check); the mailbox may be overwritten
             * in the meantime, which is acceptable for this app. */
            TtsAudio_speak((const char *)ttsMailbox,
                           strlen((const char *)ttsMailbox));
        }
    }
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
        // Text was written - hand it to the dispatcher task. This callback
        // runs on the BLE app task's tight 2 KB heap-allocated stack, so it
        // must stay shallow: copy into the static mailbox and post. The
        // dispatcher task (static stack) calls TtsAudio_speak().
        TTS_TRACE(1);
        if (TtsProfile_getParameter(TTSPROFILE_TEXT_CHAR, ttsMailbox) == SUCCESS)
        {
            TTS_TRACE(2);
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