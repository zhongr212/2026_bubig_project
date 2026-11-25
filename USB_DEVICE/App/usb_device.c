/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usb_device.c
  * @version        : v1.0_Cube
  * @brief          : This file implements the USB Device
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "usbd_conf.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Keep the USB pull-up disconnected long enough for a host that still has
 * the previous device instance cached to detect a real detach/attach cycle
 * after an MCU power reset. */
#define USB_STARTUP_DISCONNECT_DELAY_MS 200U
#define USB_ENUMERATION_TIMEOUT_MS      2000U
#define USB_RECOVERY_DISCONNECT_MS      150U

/* USER CODE BEGIN PV */
/* Private variables ---------------------------------------------------------*/

/* USER CODE END PV */

/* USER CODE BEGIN PFP */
/* Private function prototypes -----------------------------------------------*/

/* USER CODE END PFP */

/* USB Device Core handle declaration. */
USBD_HandleTypeDef hUsbDeviceHS;

/* Recovery state is advanced by USB_Device_Process() from a FreeRTOS task,
 * never from the OTG interrupt handler. */
static uint32_t usb_monitor_tick;
static uint32_t usb_monitor_setup_count;
static uint32_t usb_monitor_reset_count;
static uint8_t usb_monitor_recovering;
static uint32_t usb_monitor_recovery_tick;
volatile uint32_t usb_recovery_count;

/*
 * -- Insert your variables declaration here --
 */
/* USER CODE BEGIN 0 */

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
void MX_USB_DEVICE_Init(void)
{
  /* USER CODE BEGIN USB_DEVICE_Init_PreTreatment */

  /* USER CODE END USB_DEVICE_Init_PreTreatment */

  /* Init Device Library, add supported class and start the library. */
  if (USBD_Init(&hUsbDeviceHS, &HS_Desc, DEVICE_HS) != USBD_OK)
  {
    Error_Handler();
  }
  if (USBD_RegisterClass(&hUsbDeviceHS, &USBD_CDC) != USBD_OK)
  {
    Error_Handler();
  }
  if (USBD_CDC_RegisterInterface(&hUsbDeviceHS, &USBD_Interface_fops_HS) != USBD_OK)
  {
    Error_Handler();
  }

  /* USBD_Init() leaves the device disconnected.  Delay before asserting the
   * pull-up so a cable that stayed plugged in during a power cycle is seen by
   * the host as a fresh USB attachment. */
  HAL_Delay(USB_STARTUP_DISCONNECT_DELAY_MS);

  if (USBD_Start(&hUsbDeviceHS) != USBD_OK)
  {
    Error_Handler();
  }

  usb_monitor_tick = HAL_GetTick();
  usb_monitor_setup_count = usb_setup_count;
  usb_monitor_reset_count = usb_reset_count;
  usb_monitor_recovering = 0U;
  usb_monitor_recovery_tick = 0U;

  /* USER CODE BEGIN USB_DEVICE_Init_PostTreatment */
  HAL_PWREx_EnableUSBVoltageDetector();

  /* USER CODE END USB_DEVICE_Init_PostTreatment */
}

void USB_Device_Process(void)
{
  uint32_t now = HAL_GetTick();

  if (usb_monitor_recovering != 0U)
  {
    if ((uint32_t)(now - usb_monitor_recovery_tick) >= USB_RECOVERY_DISCONNECT_MS)
    {
      /* The previous stop left the pull-up disabled.  Starting the low-level
       * driver asserts it again and lets the host detect a new attachment. */
      (void)USBD_Start(&hUsbDeviceHS);
      usb_monitor_recovering = 0U;
      usb_monitor_tick = now;
      usb_monitor_setup_count = usb_setup_count;
      usb_monitor_reset_count = usb_reset_count;
    }
    return;
  }

  /* A configured or suspended device is already under host control. */
  if ((hUsbDeviceHS.dev_state == USBD_STATE_CONFIGURED) ||
      (hUsbDeviceHS.dev_state == USBD_STATE_SUSPENDED))
  {
    usb_monitor_tick = now;
    usb_monitor_setup_count = usb_setup_count;
    usb_monitor_reset_count = usb_reset_count;
    return;
  }

  if (hUsbDeviceHS.dev_state != USBD_STATE_DEFAULT)
  {
    usb_monitor_tick = now;
    usb_monitor_setup_count = usb_setup_count;
    usb_monitor_reset_count = usb_reset_count;
    return;
  }

  /* Any host transaction proves that the link is alive; restart the timeout. */
  if ((usb_setup_count != usb_monitor_setup_count) ||
      (usb_reset_count != usb_monitor_reset_count))
  {
    usb_monitor_tick = now;
    usb_monitor_setup_count = usb_setup_count;
    usb_monitor_reset_count = usb_reset_count;
    return;
  }

  if ((uint32_t)(now - usb_monitor_tick) < USB_ENUMERATION_TIMEOUT_MS)
  {
    return;
  }

  /* Host startup can be later than the MCU startup.  Repeating a clean
   * detach/attach makes the device visible when the host becomes ready. */
  if (USBD_Stop(&hUsbDeviceHS) == USBD_OK)
  {
    usb_recovery_count++;
    usb_monitor_recovering = 1U;
    usb_monitor_recovery_tick = now;
  }
  else
  {
    usb_monitor_tick = now;
  }
}

/**
  * @}
  */

/**
  * @}
  */

