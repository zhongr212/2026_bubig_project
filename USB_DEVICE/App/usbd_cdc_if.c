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
#include <string.h>

/* USB packet buffers; protocol frame assembly is owned by Detect.c. */
uint8_t UserRxBufferHS[APP_RX_DATA_SIZE];
uint8_t UserTxBufferHS[APP_TX_DATA_SIZE];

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
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, UserTxBufferHS, 0U);
  USBD_CDC_SetRxBuffer(&hUsbDeviceHS, UserRxBufferHS);
  return USBD_OK;
}

static int8_t CDC_DeInit_HS(void)
{
  return USBD_OK;
}

/* Virtual COM line settings do not change the binary protocol framing. */
static int8_t CDC_Control_HS(uint8_t cmd, uint8_t *pbuf, uint16_t length)
{
  UNUSED(cmd);
  UNUSED(pbuf);
  UNUSED(length);
  return USBD_OK;
}

/* Called on each USB OUT packet; packet boundaries are not frame boundaries. */
static int8_t CDC_Receive_HS(uint8_t *pbuf, uint32_t *length)
{
  if ((pbuf != NULL) && (length != NULL) && (*length != 0U))
  {
    rec_data(pbuf, (uint16_t)*length);
  }

  /* Re-arm the OUT endpoint after Detect has consumed this byte chunk. */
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
  /* The previous transfer still owns UserTxBufferHS while TxState is set. */
  if (hcdc->TxState != 0U)
  {
    return USBD_BUSY;
  }

  memcpy(UserTxBufferHS, pbuf, length);
  USBD_CDC_SetTxBuffer(&hUsbDeviceHS, UserTxBufferHS, length);
  return USBD_CDC_TransmitPacket(&hUsbDeviceHS);
}

/* The CDC class clears TxState before calling this completion hook. */
static int8_t CDC_TransmitCplt_HS(uint8_t *pbuf, uint32_t *length, uint8_t epnum)
{
  UNUSED(pbuf);
  UNUSED(length);
  UNUSED(epnum);
  return USBD_OK;
}
