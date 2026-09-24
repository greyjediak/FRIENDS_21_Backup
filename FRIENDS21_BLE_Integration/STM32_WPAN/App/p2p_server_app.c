/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    App/p2p_server_app.c
  * @author  MCD Application Team
  * @brief   Peer to peer Server Application
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "app_common.h"
#include "dbg_trace.h"
#include "ble.h"
#include "p2p_server_app.h"
#include "stm32_seq.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private defines ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
// Notification period. 1000 = 1Hz for bring up, drop to 50 for 20 Hz (one notification per magnetomenter sample)
#define P2PS_APP_NOTIFY_PERIOD_MS 50U
/* USER CODE END PD */

/* Private macros -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */
static uint8_t counter = 0U;
static uint32_t last_send_ms = 0U;
static uint8_t notifications_enabled = 0U;
static uint16_t sequence = 0U;

typedef struct __attribute__((packed))
{
	uint8_t version;
	uint8_t flags;
	uint16_t sequence;
	uint32_t timestamp_ms;

	int16_t s1_x;
	int16_t s1_y;
	int16_t s1_z;

	int16_t s2_x;
	int16_t s2_y;
	int16_t s2_z;
}BleMagPacket;

typedef struct __attribute__((packed))
{
    uint8_t  version;        /* 2 = puff event */
    uint8_t  flags;          /* bit0: 0 = START, 1 = END */
    uint16_t puff_id;
    uint32_t start_ms;
    uint16_t duration_ms;
    uint16_t mod_hz;         /* duty-cycle modulation, 0 if none */
    uint16_t carrier_hz;     /* edges/s, ~20000 if a converter is present */
    uint16_t therm1_raw;
    uint16_t therm2_raw;
    uint16_t reserved;
} BlePuffPacket;
typedef char BlePuffPacket_size_must_be_20[(sizeof(BlePuffPacket) == 20) ? 1 : -1];

static BlePuffPacket pending_puff;
static uint8_t pending_puff_valid = 0U;


// The stock P2P notify characteristic is a fixed 20 bytes (p2p_stm.c).
// If this ever stops being 20, the build breaks here instead of silently sending garbage.
typedef char BleMagPacket_size_must_be_20[
    (sizeof(BleMagPacket) == 20) ? 1 : -1
];

static BleMagPacket latest_sample;
static uint8_t latest_sample_valid = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */
// Writes latest sample
void P2PS_APP_SetMagSample(
		int16_t s1_x,
		int16_t s1_y,
		int16_t s1_z,

		int16_t s2_x,
		int16_t s2_y,
		int16_t s2_z
);

void P2PS_APP_SetPuffEvent(uint8_t is_end, uint16_t puff_id, uint32_t start_ms,
                           uint16_t duration_ms, uint16_t mod_hz, uint16_t carrier_hz,
                           uint16_t t1, uint16_t t2);

/* USER CODE END PFP */

/* Functions Definition ------------------------------------------------------*/
void P2PS_STM_App_Notification(P2PS_STM_App_Notification_evt_t *pNotification)
{
/* USER CODE BEGIN P2PS_STM_App_Notification_1 */

/* USER CODE END P2PS_STM_App_Notification_1 */
  switch(pNotification->P2P_Evt_Opcode)
  {
/* USER CODE BEGIN P2PS_STM_App_Notification_P2P_Evt_Opcode */

/* USER CODE END P2PS_STM_App_Notification_P2P_Evt_Opcode */

    case P2PS_STM__NOTIFY_ENABLED_EVT:
/* USER CODE BEGIN P2PS_STM__NOTIFY_ENABLED_EVT */
    	notifications_enabled = 1U;
/* USER CODE END P2PS_STM__NOTIFY_ENABLED_EVT */
      break;

    case P2PS_STM_NOTIFY_DISABLED_EVT:
/* USER CODE BEGIN P2PS_STM_NOTIFY_DISABLED_EVT */
    	notifications_enabled = 0U;
/* USER CODE END P2PS_STM_NOTIFY_DISABLED_EVT */
      break;

    case P2PS_STM_WRITE_EVT:
/* USER CODE BEGIN P2PS_STM_WRITE_EVT */

/* USER CODE END P2PS_STM_WRITE_EVT */
      break;

    default:
/* USER CODE BEGIN P2PS_STM_App_Notification_default */

/* USER CODE END P2PS_STM_App_Notification_default */
      break;
  }
/* USER CODE BEGIN P2PS_STM_App_Notification_2 */

/* USER CODE END P2PS_STM_App_Notification_2 */
  return;
}

void P2PS_APP_Notification(P2PS_APP_ConnHandle_Not_evt_t *pNotification)
{
/* USER CODE BEGIN P2PS_APP_Notification_1 */

/* USER CODE END P2PS_APP_Notification_1 */
  switch(pNotification->P2P_Evt_Opcode)
  {
/* USER CODE BEGIN P2PS_APP_Notification_P2P_Evt_Opcode */

/* USER CODE END P2PS_APP_Notification_P2P_Evt_Opcode */
  case PEER_CONN_HANDLE_EVT :
/* USER CODE BEGIN PEER_CONN_HANDLE_EVT */

/* USER CODE END PEER_CONN_HANDLE_EVT */
    break;

    case PEER_DISCON_HANDLE_EVT :
/* USER CODE BEGIN PEER_DISCON_HANDLE_EVT */
notifications_enabled = 0U;
latest_sample_valid = 0U;
/* USER CODE END PEER_DISCON_HANDLE_EVT */
    break;

    default:
/* USER CODE BEGIN P2PS_APP_Notification_default */

/* USER CODE END P2PS_APP_Notification_default */
      break;
  }
/* USER CODE BEGIN P2PS_APP_Notification_2 */

/* USER CODE END P2PS_APP_Notification_2 */
  return;
}

void P2PS_APP_Init(void)
{
/* USER CODE BEGIN P2PS_APP_Init */

/* USER CODE END P2PS_APP_Init */
  return;
}

/* USER CODE BEGIN FD */
void P2PS_APP_Process(void)
{
    uint32_t now_ms = HAL_GetTick();
    if (notifications_enabled == 0U) { return; }

    if (pending_puff_valid != 0U)
    {
        if (P2PS_STM_App_Update_Char(P2P_NOTIFY_CHAR_UUID, (uint8_t *)&pending_puff) == BLE_STATUS_SUCCESS)
        {
            pending_puff_valid = 0U;
        }
        return;   /* one notification per pass; mag sample goes next time */
    }

    if (latest_sample_valid == 0U) { return; }
    if ((uint32_t)(now_ms - last_send_ms) < P2PS_APP_NOTIFY_PERIOD_MS) { return; }

  latest_sample.sequence = sequence;

	tBleStatus status = P2PS_STM_App_Update_Char(P2P_NOTIFY_CHAR_UUID, (uint8_t *)&latest_sample);

	if (status == BLE_STATUS_SUCCESS)
  // Advance only on success. If CPU2's TX pool was full, we leave
  // last_send_ms alone so the next loop pass retries immediately
  // instead of dropping the sample.
	{
		sequence++;
    last_send_ms = now_ms;
	}
}

void P2PS_APP_SetMagSample(int16_t s1_x, int16_t s1_y, int16_t s1_z, int16_t s2_x, int16_t s2_y, int16_t s2_z) {
  latest_sample.version = 1U;
  latest_sample.flags = 0U;
  latest_sample.timestamp_ms = HAL_GetTick();
  latest_sample.s1_x = s1_x;
  latest_sample.s1_y = s1_y;
  latest_sample.s1_z = s1_z;
  latest_sample.s2_x = s2_x;
  latest_sample.s2_y = s2_y;
  latest_sample.s2_z = s2_z;
  
  latest_sample_valid = 1U;
}

void P2PS_APP_SetPuffEvent(uint8_t is_end, uint16_t puff_id, uint32_t start_ms,
                           uint16_t duration_ms, uint16_t mod_hz, uint16_t carrier_hz,
                           uint16_t t1, uint16_t t2)
{
    pending_puff.version     = 2U;
    pending_puff.flags       = is_end ? 1U : 0U;
    pending_puff.puff_id     = puff_id;
    pending_puff.start_ms    = start_ms;
    pending_puff.duration_ms = duration_ms;
    pending_puff.mod_hz      = mod_hz;
    pending_puff.carrier_hz  = carrier_hz;
    pending_puff.therm1_raw  = t1;
    pending_puff.therm2_raw  = t2;
    pending_puff.reserved    = 0U;
    pending_puff_valid = 1U;
}

/* USER CODE END FD */

/*************************************************************
 *
 * LOCAL FUNCTIONS
 *
 *************************************************************/
/* USER CODE BEGIN FD_LOCAL_FUNCTIONS*/


/* USER CODE END FD_LOCAL_FUNCTIONS*/
