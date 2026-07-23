/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usb_device.c
  * @version        : v3.0_Cube
  * @brief          : This file implements the USB Device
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

#include "usb_device.h"
#include "usbd_core.h"
#include "usbd_desc.h"
#include "usbd_cdc.h"
#include "usbd_cdc_if.h"
#include "usbd_msc.h"
#include "usbd_storage_if.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/* USER CODE BEGIN PFP */
/* Private function prototypes -----------------------------------------------*/

/* USER CODE END PFP */

extern void Error_Handler(void);
/* USB Device Core handle declaration. */
USBD_HandleTypeDef hUsbDeviceFS;
extern USBD_DescriptorsTypeDef CDC_Desc;

/*
 * -- Insert your variables declaration here --
 */
/* USER CODE BEGIN 0 */
static USB_DeviceModeTypeDef usb_device_mode = USB_DEVICE_MODE_CDC;
static volatile uint8_t usb_msc_ejected = 0U;
static volatile uint8_t usb_switch_to_cdc_pending = 0U;
/* 0=no message, 1=SCSI eject triggered restore, 2=disconnect timeout triggered restore */
static volatile uint8_t usb_cdc_restore_reason = 0U;
/* Suspend-based disconnect detection: track whether MSC was ever fully configured */
static uint32_t msc_suspend_detect_ms = 0U;
static uint8_t msc_was_configured = 0U;

static uint8_t USB_Device_InitClass(USB_DeviceModeTypeDef mode)
{
  if (mode == USB_DEVICE_MODE_MSC) {
    if (USBD_Init(&hUsbDeviceFS, &CDC_Desc, DEVICE_FS) != USBD_OK) {
      return 0U;
    }
    if (USBD_RegisterClass(&hUsbDeviceFS, &USBD_MSC) != USBD_OK) {
      return 0U;
    }
    if (USBD_MSC_RegisterStorage(&hUsbDeviceFS, &USBD_Storage_Interface_fops_FS) != USBD_OK) {
      return 0U;
    }
  } else {
    if (USBD_Init(&hUsbDeviceFS, &CDC_Desc, DEVICE_FS) != USBD_OK) {
      return 0U;
    }
    if (USBD_RegisterClass(&hUsbDeviceFS, &USBD_CDC) != USBD_OK) {
      return 0U;
    }
    if (USBD_CDC_RegisterInterface(&hUsbDeviceFS, &USBD_Interface_fops_FS) != USBD_OK) {
      return 0U;
    }
  }

  if (USBD_Start(&hUsbDeviceFS) != USBD_OK) {
    return 0U;
  }

  return 1U;
}

/* USER CODE END 0 */

/*
 * -- Insert your external function declaration here --
 */
/* USER CODE BEGIN 1 */

/* USER CODE END 1 */

/**
  * Init USB device Library, add supported class and start the library
  * @retval None
  */
void MX_USB_Device_Init(void)
{
  /* USER CODE BEGIN USB_Device_Init_PreTreatment */

  /* USER CODE END USB_Device_Init_PreTreatment */

  /* Init Device Library, add supported class and start the library. */
  if (USB_Device_InitClass(usb_device_mode) == 0U) {
    Error_Handler();
  }
  /* USER CODE BEGIN USB_Device_Init_PostTreatment */

  /* USER CODE END USB_Device_Init_PostTreatment */
}

void USB_Device_SetMode(USB_DeviceModeTypeDef mode)
{
  usb_device_mode = mode;
  if (mode == USB_DEVICE_MODE_CDC) {
    usb_msc_ejected = 0U;
    usb_switch_to_cdc_pending = 0U;
  }
}

USB_DeviceModeTypeDef USB_Device_GetMode(void)
{
  return usb_device_mode;
}

uint8_t USB_Device_SwitchToMSC(void)
{
  usb_device_mode = USB_DEVICE_MODE_MSC;
  usb_msc_ejected = 0U;
  usb_switch_to_cdc_pending = 0U;
  usb_cdc_restore_reason = 0U;
  msc_suspend_detect_ms = 0U;
  msc_was_configured = 0U;
  (void)USBD_Stop(&hUsbDeviceFS);
  (void)USBD_DeInit(&hUsbDeviceFS);
  HAL_Delay(250U);
  if (USB_Device_InitClass(USB_DEVICE_MODE_MSC) != 0U) {
    return 1U;
  }

  usb_device_mode = USB_DEVICE_MODE_CDC;
  (void)USBD_DeInit(&hUsbDeviceFS);
  HAL_Delay(100U);
  return USB_Device_InitClass(USB_DEVICE_MODE_CDC);
}

void USB_Device_NotifyMSCEjected(void)
{
  if (usb_device_mode == USB_DEVICE_MODE_MSC) {
    usb_msc_ejected = 1U;
  }
}

void USB_Device_NotifyDisconnected(void)
{
  if (usb_device_mode == USB_DEVICE_MODE_MSC) {
    usb_msc_ejected = 0U;
    usb_switch_to_cdc_pending = 1U;
  }
}

void USB_Device_Service(void)
{
  /* Path 1: host sent SCSI START STOP UNIT eject — switch immediately */
  if (usb_msc_ejected != 0U) {
    usb_msc_ejected = 0U;
    usb_switch_to_cdc_pending = 1U;
    usb_cdc_restore_reason = 1U;
  }

  /* Path 2: physical disconnect fallback — bus stays suspended > 5 s after
   * MSC was at least once fully enumerated; guards against premature trigger
   * before the host has seen the MSC device for the first time */
  if ((usb_device_mode == USB_DEVICE_MODE_MSC) && (usb_switch_to_cdc_pending == 0U)) {
    if (hUsbDeviceFS.dev_state == USBD_STATE_CONFIGURED) {
      msc_was_configured = 1U;
      msc_suspend_detect_ms = 0U;
    } else if ((msc_was_configured != 0U) && (hUsbDeviceFS.dev_state == USBD_STATE_SUSPENDED)) {
      if (msc_suspend_detect_ms == 0U) {
        msc_suspend_detect_ms = HAL_GetTick();
        if (msc_suspend_detect_ms == 0U) {
          msc_suspend_detect_ms = 1U;
        }
      } else if ((HAL_GetTick() - msc_suspend_detect_ms) >= 5000U) {
        msc_suspend_detect_ms = 0U;
        usb_switch_to_cdc_pending = 1U;
        usb_cdc_restore_reason = 2U;
      }
    } else {
      msc_suspend_detect_ms = 0U;
    }
  }

  if (usb_switch_to_cdc_pending != 0U) {
    usb_switch_to_cdc_pending = 0U;
    usb_msc_ejected = 0U;
    msc_suspend_detect_ms = 0U;
    msc_was_configured = 0U;
    usb_device_mode = USB_DEVICE_MODE_CDC;
    (void)USBD_Stop(&hUsbDeviceFS);
    (void)USBD_DeInit(&hUsbDeviceFS);
    HAL_Delay(100U);
    if (USB_Device_InitClass(USB_DEVICE_MODE_CDC) == 0U) {
      usb_cdc_restore_reason = 0U;  /* Init failed; suppress restored message */
    }
  }
}

/* Returns 0 if no message is ready, 1 if restored after SCSI eject,
 * 2 if restored after physical disconnect timeout. */
uint8_t USB_Device_TakeCDCRestoredMessage(void)
{
  if (usb_cdc_restore_reason == 0U) {
    return 0U;
  }
  if ((usb_device_mode != USB_DEVICE_MODE_CDC) || (hUsbDeviceFS.dev_state != USBD_STATE_CONFIGURED)) {
    return 0U;
  }
  uint8_t reason = usb_cdc_restore_reason;
  usb_cdc_restore_reason = 0U;
  return reason;
}

/**
  * @}
  */

/**
  * @}
  */

