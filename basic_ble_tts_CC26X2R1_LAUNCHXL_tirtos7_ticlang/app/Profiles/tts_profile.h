/******************************************************************************

 @file  tts_profile.h

 @brief This file contains the TI TTS profile definitions

******************************************************************************

 Copyright (c) 2024-2025, Texas Instruments Incorporated
 All rights reserved.

******************************************************************************

 *****************************************************************************/

#ifndef TTS_PROFILE_H
#define TTS_PROFILE_H

#ifdef __cplusplus
extern "C"
{
#endif

/*********************************************************************
 * INCLUDES
 */
#include <ti/bleapp/ble_app_util/inc/bleapputil_api.h>

/*********************************************************************
 * CONSTANTS
 */

// TTS Profile Service UUID
#define TTSPROFILE_SERV_UUID               0xFFF6

// TTS Text Characteristic UUID (Write)
#define TTSPROFILE_TEXT_CHAR_UUID          0xFFF7

// TTS Status Characteristic UUID (Read/Notify)
#define TTSPROFILE_STATUS_CHAR_UUID        0xFFF8

// Profile Parameters
#define TTSPROFILE_TEXT_CHAR               0  // TTS text input
#define TTSPROFILE_STATUS_CHAR             1  // TTS status

// Length of Text Characteristic in bytes
#define TTSPROFILE_TEXT_CHAR_LEN           256

// Length of Status Characteristic in bytes
#define TTSPROFILE_STATUS_CHAR_LEN         1

/*********************************************************************
 * TYPEDEFS
 */

// Callback when a characteristic value has changed
typedef void (*pfnTtsProfile_Change_t)(uint8 paramID);

typedef struct
{
  pfnTtsProfile_Change_t pfnTtsProfile_Change;  // Called when characteristic value changes
} TtsProfile_CBs_t;

/*********************************************************************
 * API FUNCTIONS
 */

/*********************************************************************
 * @fn      TtsProfile_addService
 *
 * @brief   This function initializes the TTS Server service
 *          by registering GATT attributes with the GATT server.
 *
 * @return  SUCCESS or stack call status
 */
bStatus_t TtsProfile_addService(void);

/*
 * @fn      TtsProfile_registerAppCBs
 *
 * @brief   Registers the application callback function. Only call
 *          this function once.
 *
 * @param   appCallbacks - pointer to application callback.
 *
 * @return  SUCCESS or INVALIDPARAMETER
 */
bStatus_t TtsProfile_registerAppCBs(TtsProfile_CBs_t *appCallbacks);

/*
 * @fn      TtsProfile_setParameter
 *
 * @brief   Set a TTS Profile parameter.
 *
 * @param   param - Profile parameter ID
 * @param   len - length of data to write
 * @param   value - pointer to data to write.
 *
 * @return  SUCCESS or INVALIDPARAMETER
 */
bStatus_t TtsProfile_setParameter(uint8 param, uint8 len, void *value);

/*
 * @fn      TtsProfile_getParameter
 *
 * @brief   Get a TTS Profile parameter.
 *
 * @param   param - Profile parameter ID
 * @param   value - pointer to data to put.
 *
 * @return  SUCCESS or INVALIDPARAMETER
 */
bStatus_t TtsProfile_getParameter(uint8 param, void *value);

#ifdef __cplusplus
}
#endif

#endif // TTS_PROFILE_H