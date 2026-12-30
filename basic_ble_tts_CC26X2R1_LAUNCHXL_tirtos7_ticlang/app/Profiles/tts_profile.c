/******************************************************************************

 @file  tts_profile.c

 @brief This file contains the TI TTS profile implementation

******************************************************************************

 Copyright (c) 2024-2025, Texas Instruments Incorporated
 All rights reserved.

******************************************************************************

 *****************************************************************************/

/*********************************************************************
 * INCLUDES
 */
#include <string.h>
#include <icall.h>
/* This Header file contains all BLE API and icall structure definition */
#include "icall_ble_api.h"

#include "tts_profile.h"

/* Crash-diagnostic trace marker (bitmask defined in app_tts_audio.c):
 * bit0 = writeAttrCB entry. Inspect `ttsTrace` in the debugger. */
extern volatile uint32_t ttsTrace;
#define TTS_TRACE(bit) (ttsTrace |= (1UL << (bit)))

/*********************************************************************
 * GLOBAL VARIABLES
 */
// TTS Profile Service UUID
GATT_BT_UUID(ttsProfile_ServUUID, TTSPROFILE_SERV_UUID);

// Text Characteristic UUID
GATT_BT_UUID(ttsProfile_TextCharUUID, TTSPROFILE_TEXT_CHAR_UUID);

// Status Characteristic UUID
GATT_BT_UUID(ttsProfile_StatusCharUUID, TTSPROFILE_STATUS_CHAR_UUID);

/*********************************************************************
 * LOCAL VARIABLES
 */

static TtsProfile_CBs_t *ttsProfile_appCBs = NULL;

/*********************************************************************
 * Profile Attributes - variables
 */

// TTS Profile Service attribute
static CONST gattAttrType_t ttsProfile_Service = { ATT_BT_UUID_SIZE, ttsProfile_ServUUID };

// TTS Profile Text Characteristic Properties
static uint8 ttsProfile_TextCharProps = GATT_PROP_WRITE;

// Text Characteristic Value
static uint8 ttsProfile_TextChar[TTSPROFILE_TEXT_CHAR_LEN] = { 0 };

// TTS Profile Text Characteristic User Description
static uint8 ttsProfile_TextCharUserDesp[17] = "TTS Text Input";

// TTS Profile Status Characteristic Properties
static uint8 ttsProfile_StatusCharProps = GATT_PROP_READ | GATT_PROP_NOTIFY;

// Status Characteristic Value
static uint8 ttsProfile_StatusChar = 0;

// TTS Profile Status Characteristic Configuration
static gattCharCfg_t *ttsProfile_StatusCharConfig;

// TTS Profile Status Characteristic User Description
static uint8 ttsProfile_StatusCharUserDesp[17] = "TTS Status";

/*********************************************************************
 * Profile Attributes - Table
 */

static gattAttribute_t ttsProfile_attrTbl[] =
{
 /*------------------type-----------------*/ /*-----------permissions-----------*/ /*-----------------pValue----------------*/
   // TTS Profile Service
   GATT_BT_ATT( primaryServiceUUID,           GATT_PERMIT_READ,                      (uint8 *) &ttsProfile_Service ),

   // Text Characteristic Declaration
   GATT_BT_ATT( characterUUID,                GATT_PERMIT_READ,                      &ttsProfile_TextCharProps ),
   // Text Characteristic Value
   GATT_BT_ATT( ttsProfile_TextCharUUID,      GATT_PERMIT_WRITE,                     ttsProfile_TextChar ),
   // Text Characteristic User Description
   GATT_BT_ATT( charUserDescUUID,             GATT_PERMIT_READ,                      ttsProfile_TextCharUserDesp ),

   // Status Characteristic Declaration
   GATT_BT_ATT( characterUUID,                GATT_PERMIT_READ,                      &ttsProfile_StatusCharProps ),
   // Status Characteristic Value
   GATT_BT_ATT( ttsProfile_StatusCharUUID,    GATT_PERMIT_READ,                      &ttsProfile_StatusChar ),
   // Status Characteristic configuration
   GATT_BT_ATT( clientCharCfgUUID,            GATT_PERMIT_READ | GATT_PERMIT_WRITE,  (uint8 *) &ttsProfile_StatusCharConfig ),
   // Status Characteristic User Description
   GATT_BT_ATT( charUserDescUUID,             GATT_PERMIT_READ,                      ttsProfile_StatusCharUserDesp ),
};

/*********************************************************************
 * LOCAL FUNCTIONS
 */
bStatus_t TtsProfile_readAttrCB( uint16_t connHandle,
                                 gattAttribute_t *pAttr,
                                 uint8_t *pValue, uint16_t *pLen,
                                 uint16_t offset, uint16_t maxLen,
                                 uint8_t method );
bStatus_t TtsProfile_writeAttrCB( uint16_t connHandle,
                                  gattAttribute_t *pAttr,
                                  uint8_t *pValue, uint16_t len,
                                  uint16_t offset, uint8_t method );

/*********************************************************************
 * PROFILE CALLBACKS
 */

CONST gattServiceCBs_t ttsProfile_CBs =
{
  TtsProfile_readAttrCB,   // Read callback function pointer
  TtsProfile_writeAttrCB,  // Write callback function pointer
  NULL                     // Authorization callback function pointer
};

/*********************************************************************
 * PUBLIC FUNCTIONS
 */

/*********************************************************************
 * @fn      TtsProfile_addService
 *
 * @brief   This function initializes the TTS Server service
 *          by registering GATT attributes with the GATT server.
 *
 * @return  SUCCESS or stack call status
 */
bStatus_t TtsProfile_addService(void)
{
  uint8 status = SUCCESS;

  // Allocate Client Characteristic Configuration table
  ttsProfile_StatusCharConfig = (gattCharCfg_t *)ICall_malloc(sizeof(gattCharCfg_t) *
                                                               MAX_NUM_BLE_CONNS);
  if (ttsProfile_StatusCharConfig == NULL)
  {
    return (bleMemAllocError);
  }

  // Initialize Client Characteristic Configuration attributes
  GATTServApp_InitCharCfg(LINKDB_CONNHANDLE_INVALID, ttsProfile_StatusCharConfig);

  // Register GATT attribute list and CBs with GATT Server App
  status = GATTServApp_RegisterService(ttsProfile_attrTbl,
                                       GATT_NUM_ATTRS(ttsProfile_attrTbl),
                                       GATT_MAX_ENCRYPT_KEY_SIZE,
                                       &ttsProfile_CBs);

  // Return status value
  return (status);
}

/*********************************************************************
 * @fn      TtsProfile_registerAppCBs
 *
 * @brief   Registers the application callback function. Only call
 *          this function once.
 *
 * @param   appCallbacks - pointer to application callback.
 *
 * @return  SUCCESS or INVALIDPARAMETER
 */
bStatus_t TtsProfile_registerAppCBs(TtsProfile_CBs_t *appCallbacks)
{
  if (appCallbacks)
  {
    ttsProfile_appCBs = appCallbacks;
    return (SUCCESS);
  }
  else
  {
    return (INVALIDPARAMETER);
  }
}

/*********************************************************************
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
bStatus_t TtsProfile_setParameter(uint8 param, uint8 len, void *value)
{
  bStatus_t status = SUCCESS;

  switch (param)
  {
    case TTSPROFILE_TEXT_CHAR:
      // len is uint8, so it can never exceed TTSPROFILE_TEXT_CHAR_LEN (256)
      if (value)
      {
        memset(ttsProfile_TextChar, 0, TTSPROFILE_TEXT_CHAR_LEN);
        memcpy(ttsProfile_TextChar, value, len);
      }
      else
      {
        status = INVALIDPARAMETER;
      }
      break;

    case TTSPROFILE_STATUS_CHAR:
      if (value && len == 1)
      {
        // NOTE: This may be called from a non-BLE thread (the TTS producer
        // thread), so only store the value here. GATT_Notification() is an
        // ICALL function and must not be called outside the BLE app task.
        // Clients poll/read the status characteristic instead.
        ttsProfile_StatusChar = *(uint8_t *)value;
      }
      else
      {
        status = INVALIDPARAMETER;
      }
      break;

    default:
      status = INVALIDPARAMETER;
      break;
  }

  return (status);
}

/*********************************************************************
 * @fn      TtsProfile_getParameter
 *
 * @brief   Get a TTS Profile parameter.
 *
 * @param   param - Profile parameter ID
 * @param   value - pointer to data to put.
 *
 * @return  SUCCESS or INVALIDPARAMETER
 */
bStatus_t TtsProfile_getParameter(uint8 param, void *value)
{
  bStatus_t status = SUCCESS;

  switch (param)
  {
    case TTSPROFILE_TEXT_CHAR:
      if (value)
      {
        memcpy(value, ttsProfile_TextChar, TTSPROFILE_TEXT_CHAR_LEN);
      }
      else
      {
        status = INVALIDPARAMETER;
      }
      break;

    case TTSPROFILE_STATUS_CHAR:
      if (value)
      {
        *(uint8_t *)value = ttsProfile_StatusChar;
      }
      else
      {
        status = INVALIDPARAMETER;
      }
      break;

    default:
      status = INVALIDPARAMETER;
      break;
  }

  return (status);
}

/*********************************************************************
 * @fn      TtsProfile_ReadAttrCB
 *
 * @brief   Read attribute callback.
 *
 * @param   connHandle - connection handle
 * @param   pAttr - attribute pointer
 * @param   pValue - buffer to read into
 * @param   pLen - length pointer
 * @param   offset - offset
 * @param   maxLen - max length
 * @param   method - method
 *
 * @return  SUCCESS or error
 */
bStatus_t TtsProfile_readAttrCB(uint16_t connHandle,
                                gattAttribute_t *pAttr,
                                uint8_t *pValue, uint16_t *pLen,
                                uint16_t offset, uint16_t maxLen,
                                uint8_t method)
{
  bStatus_t status = SUCCESS;

  // Validate offset and length
  if (*pLen > maxLen)
  {
    status = ATT_ERR_INVALID_OFFSET;
  }
  else
  {
    // Read the attribute value
    memcpy(pValue, pAttr->pValue + offset, *pLen);
  }

  return (status);
}

/*********************************************************************
 * @fn      TtsProfile_WriteAttrCB
 *
 * @brief   Write attribute callback.
 *
 * @param   connHandle - connection handle
 * @param   pAttr - attribute pointer
 * @param   pValue - value to write
 * @param   len - length
 * @param   offset - offset
 * @param   method - method
 *
 * @return  SUCCESS or error
 */
bStatus_t TtsProfile_writeAttrCB(uint16_t connHandle,
                                 gattAttribute_t *pAttr,
                                 uint8_t *pValue, uint16_t len,
                                 uint16_t offset, uint8_t method)
{
  bStatus_t status = SUCCESS;

  TTS_TRACE(0);

  // Check if this is the text characteristic
  if (pAttr->pValue == ttsProfile_TextChar)
  {
    // Copy the text value
    if (offset + len <= TTSPROFILE_TEXT_CHAR_LEN)
    {
      memset(ttsProfile_TextChar, 0, TTSPROFILE_TEXT_CHAR_LEN);
      memcpy(ttsProfile_TextChar + offset, pValue, len);

      // Call application callback
      if (ttsProfile_appCBs && ttsProfile_appCBs->pfnTtsProfile_Change)
      {
        ttsProfile_appCBs->pfnTtsProfile_Change(TTSPROFILE_TEXT_CHAR);
      }
    }
    else
    {
      status = ATT_ERR_ATTR_NOT_LONG;
    }
  }
  else
  {
    status = ATT_ERR_WRITE_NOT_PERMITTED;
  }

  return (status);
}