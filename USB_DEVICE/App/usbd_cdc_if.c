/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : usbd_cdc_if.c
  * @brief          : USB CDC application interface.
  ******************************************************************************
  */
/* USER CODE END Header */

#include "usbd_cdc_if.h"
#include "Detect.h"
#include "stm32h7xx_hal.h"
#include <string.h>

#define CDC_TX_TIMEOUT_MS 250U

/* USB packet buffers; protocol frame assembly is owned by Detect.c. */
uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];
uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

/* CDC ACM line coding is required by some hosts even though the wire protocol
 * is binary and does not use a UART baud rate. */
static uint8_t cdc_line_coding[7] =
{
  0x00U, 0xC2U, 0x01U, 0x00U, /* 115200 baud, little-endian */
  0x00U,                       /* 1 stop bit */
  0x00U,                       /* no parity */
  0x08U                        /* 8 data bits */
};

/* Time at which the current bulk-IN transfer was started.  If the host has
 * not polled the endpoint for too long, the USB class can otherwise remain
 * busy forever because no transmit-complete callback is generated. */
static uint32_t cdc_tx_start_tick;

extern USBD_HandleTypeDef hUsbDeviceHS;

static int8_t CDC_Init_HS(void);
static int8_t CDC_DeInit_HS(void);
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t *pbuf, uint16_t length);
static int8_t CDC_Receive_HS(uint8_t *pbuf, uint32_t *length);
static int8_t CDC_TransmitCplt_HS(uint8_t *pbuf, uint32_t *length, uint8_t epnum);

/* Registered by MX_USB_DEVICE_Init(); the USB stack invokes these callbacks. */
USBD_CDC_ItfTypeDef USBD_Interface_fops_HS =
{
  CDC_Init_HS,
  CDC_DeInit_HS,
  CDC_Control_HS,
  CDC_Receive_HS,
  CDC_TransmitCplt_HS
};

/* Called when the host configures the CDC interface. */
static int8_t CDC_Init_HS(void)
{
  cdc_tx_start_tick = 0U;
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, UserTxBufferHS, 0U);
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
  return USBD_OK;
}

static int8_t CDC_DeInit_HS(void)
{
  cdc_tx_start_tick = 0U;
  return USBD_OK;
}

/* Handle the CDC ACM requests used while a host opens the virtual COM port. */
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
  switch (cmd)
  {
    case CDC_SET_LINE_CODING:
      if ((pbuf != NULL) && (length >= (uint16_t)sizeof(cdc_line_coding)))
      {
        for (uint16_t i = 0U; i < (uint16_t)sizeof(cdc_line_coding); ++i)
        {
          cdc_line_coding[i] = pbuf[i];
        }
      }
      break;

    case CDC_GET_LINE_CODING:
      if ((pbuf != NULL) && (length >= (uint16_t)sizeof(cdc_line_coding)))
      {
        for (uint16_t i = 0U; i < (uint16_t)sizeof(cdc_line_coding); ++i)
        {
          pbuf[i] = cdc_line_coding[i];
        }
      }
      break;

    case CDC_SET_CONTROL_LINE_STATE:
      /* No modem-control behavior is needed by the binary protocol. */
      break;

    default:
      /* The remaining CDC ACM requests are not needed by this protocol. */
      break;
  }

  return USBD_OK;
}

/* Called on each USB OUT packet; packet boundaries are not frame boundaries. */
static int8_t CDC_Receive_HS(uint8_t *pbuf, uint32_t *length)
{
  if ((pbuf != NULL) && (length != NULL) && (*length != 0U))
  {
    Detect_RxEnqueueFromISR(pbuf, *length);
  }

  /* Re-arm after the received packet has been copied to the task queue. */
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
  USBD_CDC_ReceivePacket(&hUsbDeviceHS);
  return USBD_OK;
}

/* Copy one complete frame before starting the asynchronous USB IN transfer. */
uint8_t CDC_Transmit_HS(uint8_t *pbuf, uint16_t length)
{
  USBD_CDC_HandleTypeDef *hcdc;

  if ((pbuf == NULL) || (length == 0U) || (length > APP_TX_DATA_SIZE))
  {
    return USBD_FAIL;
  }

  hcdc = (USBD_CDC_HandleTypeDef *)hUsbDeviceHS.pClassData;
  if (hcdc == NULL)
  {
    return USBD_FAIL;
  }
  if (hUsbDeviceHS.dev_state != USBD_STATE_CONFIGURED)
  {
    return USBD_BUSY;
  }
  /* The previous transfer still owns UserTxBufferHS while TxState is set. */
  if (hcdc->TxState != 0U)
  {
    if ((uint32_t)(HAL_GetTick() - cdc_tx_start_tick) < CDC_TX_TIMEOUT_MS)
    {
      return USBD_BUSY;
    }

    /* Host-side CDC may not issue IN tokens until the application opens the
     * port.  Abort the stale transfer so a later call can try again. */
    if (hUsbDeviceHS.pData != NULL)
    {
      (void)HAL_PCD_EP_Abort((PCD_HandleTypeDef *)hUsbDeviceHS.pData, CDC_IN_EP);
    }
    hcdc->TxState = 0U;
  }

  memcpy(UserTxBufferHS, pbuf, length);
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, UserTxBufferHS, length);
  {
    uint8_t status = USBD_CDC_TransmitPacket(&hUsbDeviceHS);
    if (status == USBD_OK)
    {
      cdc_tx_start_tick = HAL_GetTick();
    }
    else
    {
      cdc_tx_start_tick = 0U;
    }
    return status;
  }
}

/* The CDC class clears TxState before calling this completion hook. */
static int8_t CDC_TransmitCplt_HS(uint8_t *pbuf, uint32_t *length, uint8_t epnum)
{
  UNUSED(pbuf);
  UNUSED(length);
  UNUSED(epnum);
  return USBD_OK;
}
