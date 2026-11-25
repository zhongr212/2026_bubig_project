#ifndef __DETECT_H
#define __DETECT_H

#include <stdint.h>
#include <stddef.h>
#include <string.h>

/* Infantry binary protocol over USB CDC. These are wire lengths, not sizeof
 * the C structures below: the compiler may insert padding between fields. */
#define HEAD          0xA5u   /* Start byte in both directions. */
#define AVP_CRC_INIT        0xFFFFu
#define AVP_CRC_POLY        0x8408u /* Bitwise equivalent of the DJI CRC16 table. */

#define SEND_DATA_NUM   19u   /* MCU -> vision: infantry feedback. */
#define REC_DATA_NUM    28u   /* Vision -> MCU: infantry command. */



#define AVP_DOWN_RX_CAP       128u  /* Accumulates fragmented CDC data. */

/* Logical fields; Send_Init() writes the packed 19-byte wire frame explicitly. */
typedef struct {
    uint8_t  header;               /* 0: 0xA5 */
    float    yaw;                  /* 1-4: small yaw, rad */
    float    pitch;                /* 5-8: pitch, rad */
    float    yaw_speed;            /* 9-12: small yaw rate, rad/s */
    float    pitch_speed;          /* 13-16: pitch rate, rad/s */
    uint16_t checksum;             /* 17-18: DJI CRC16, little-endian */
} send_data;



/* Logical fields; Receive_Task() decodes the packed 28-byte wire frame. */
typedef struct {
    uint8_t  header;               /* 0: 0xA5 */
    float    yaw_angle;            /* 1-4: target yaw, rad */
    float    yaw_speed;            /* 5-8: yaw reference rate, rad/s */
    float    yaw_acc;              /* 9-12: yaw reference acceleration, rad/s^2 */
    float    pitch_angle;          /* 13-16: target pitch, rad */
    float    pitch_speed;          /* 17-20: pitch reference rate, rad/s */
    float    pitch_acc;            /* 21-24: pitch reference acceleration, rad/s^2 */
    uint8_t  fire_enable;          /* 25: 0=idle, 1=track, 2=fire */
    uint16_t checksum;             /* 26-27: DJI CRC16, little-endian */
} receive_data;




/* Persistent parser state across CDC packets; one call emits at most one frame. */
typedef struct {
    uint8_t  buf[AVP_DOWN_RX_CAP];
    size_t   len;                 /* Bytes currently buffered. */
    size_t   frame_len;           /* Fixed infantry command length: 28. */
    uint32_t frames_ok;
    uint32_t frames_bad_crc;
} receice_sta;

int crc_check(const uint8_t *frame, size_t len);


extern uint8_t PC_TRAN_MultiRx_Buf[2][REC_DATA_NUM];
/* Initialize before USB starts; the CDC interrupt only queues received bytes. */
uint8_t Detect_RxQueueInit(void);
void Detect_RxEnqueueFromISR(const uint8_t *chunk, uint32_t length);
extern volatile uint32_t cdc_rx_queue_drop_count;
/* FreeRTOS task periodically sends the infantry feedback frame. */
void Detect_Task(void const *argument);
#endif
