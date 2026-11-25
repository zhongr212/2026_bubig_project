#include "Detect.h"
#include "Magazine_task.h"
#include "Control_Gaimbal_task.h"
#include "bsp_uart.h"
#include "cmsis_os.h"
#include "FreeRTOS.h"
#include "queue.h"
#include "CRC.h"
#include "usart.h"
#include "usbd_cdc_if.h"

__attribute__((section (".RAM_D1"))) uint8_t PC_TRAN_MultiRx_Buf[2][REC_DATA_NUM];

#define DETECT_RX_QUEUE_LENGTH 16U

typedef struct {
    uint16_t length;
    uint8_t data[CDC_DATA_FS_MAX_PACKET_SIZE];
} detect_rx_chunk_t;

static StaticQueue_t detect_rx_queue_control;
static union {
    uint64_t alignment;
    uint8_t bytes[DETECT_RX_QUEUE_LENGTH * sizeof(detect_rx_chunk_t)];
} detect_rx_queue_storage;
static QueueHandle_t detect_rx_queue;
volatile uint32_t cdc_rx_queue_drop_count;

uint8_t send[SEND_DATA_NUM];       
uint8_t receive[REC_DATA_NUM];
receice_sta rx;

uint8_t Detect_RxQueueInit(void)
{
    if (detect_rx_queue == NULL) {
        detect_rx_queue = xQueueCreateStatic(
            DETECT_RX_QUEUE_LENGTH,
            sizeof(detect_rx_chunk_t),
            detect_rx_queue_storage.bytes,
            &detect_rx_queue_control);
    }

    return (detect_rx_queue != NULL) ? 1U : 0U;
}

/* Keep the USB interrupt short: copy one packet into a static RTOS queue. */
void Detect_RxEnqueueFromISR(const uint8_t *chunk, uint32_t length)
{
    detect_rx_chunk_t queued_chunk;
    BaseType_t higher_priority_task_woken = pdFALSE;

    if ((chunk == NULL) || (length == 0U) ||
        (length > CDC_DATA_FS_MAX_PACKET_SIZE) || (detect_rx_queue == NULL)) {
        cdc_rx_queue_drop_count++;
        return;
    }

    queued_chunk.length = (uint16_t)length;
    for (uint32_t i = 0U; i < length; ++i) {
        queued_chunk.data[i] = chunk[i];
    }

    if (xQueueSendFromISR(detect_rx_queue, &queued_chunk,
                          &higher_priority_task_woken) != pdPASS) {
        cdc_rx_queue_drop_count++;
    }

    portYIELD_FROM_ISR(higher_priority_task_woken);
}



/* Decode little-endian float bits from a packed frame without struct casts. */
static uint32_t avp_unaligned_u32(const uint8_t *p)
{
    uint32_t v;
    memcpy(&v, p, sizeof(v));
    return v;
}

static float avp_unaligned_f32(const uint8_t *p)
{
    uint32_t bits = avp_unaligned_u32(p);
    float    v;
    memcpy(&v, &bits, sizeof(v));
    return v;
}


#define AVP_RD_F32(buf, off) avp_unaligned_f32((const uint8_t *)(buf) + (off))
/* The checksum is exactly two bytes, including at the end of a 28-byte frame. */
#define AVP_RD_U16(buf, off) ((uint16_t)((buf)[(off)] | ((uint16_t)(buf)[(off) + 1u] << 8)))






/* CRC covers header through the byte before checksum; append it little-endian. */
static unsigned int Fomat_set(void *frame, size_t len)
{
    uint8_t *p = (uint8_t *)frame;
    uint16_t crc;

    p[0] = HEAD;
    crc  = Get_CRC16_Check_Sum(p, len - 2u,AVP_CRC_INIT);
    p[len - 2u] = (uint8_t)(crc & 0xFFu);
    p[len - 1u] = (uint8_t)((crc >> 8) & 0xFFu);
    return len;
}


/* MCU -> vision: 0xA5, four little-endian floats, then CRC16 (19 bytes). */
static void avp_store_f32(uint8_t *p, float value)
{
    const unsigned char *bytes = (const unsigned char *)&value;

    for (size_t i = 0u; i < sizeof(float); ++i) {
        p[i] = bytes[i];
    }
}

size_t Send_Init(uint8_t out[SEND_DATA_NUM],
                       float yaw, float pitch, float yaw_speed, float pitch_speed)
{
           
		
		out[0] = HEAD;

    avp_store_f32(&out[1],  yaw);
    avp_store_f32(&out[5],  pitch);
    avp_store_f32(&out[9],  yaw_speed);
    avp_store_f32(&out[13], pitch_speed);

    out[17] = 0;
    out[18] = 0;
		

    return Fomat_set(out, SEND_DATA_NUM);
}





/* Decode one aligned infantry command after checking its 28-byte CRC16. */
int Receive_Task(uint8_t *buf, size_t len, receive_data *out)
{
    size_t off = 0u;

    if (buf == NULL || out == NULL || len != REC_DATA_NUM) {
        return 0;
    }
    if (!Verify_CRC16_Check_Sum(buf, len)) {         
        return 0;
    }
    out->header      = buf[off];            off += 1u;   /* 0  */
    out->yaw_angle   = AVP_RD_F32(buf, off); off += 4u;  /* 1  */
    out->yaw_speed   = AVP_RD_F32(buf, off); off += 4u;  /* 5  */
    out->yaw_acc     = AVP_RD_F32(buf, off); off += 4u;  /* 9  */
    out->pitch_angle = AVP_RD_F32(buf, off); off += 4u;  /* 13 */
    out->pitch_speed = AVP_RD_F32(buf, off); off += 4u;  /* 17 */
    out->pitch_acc   = AVP_RD_F32(buf, off); off += 4u;  /* 21 */
    out->fire_enable = buf[off];            off += 1u;   /* 25 */
    out->checksum    = AVP_RD_U16(buf, off);             /* 26 */
    return 1;
}





/* Clear buffered bytes and set the fixed command frame length. */
void receive_init(receice_sta *rx, size_t frame_len)
{
    if (rx == NULL) {
        return;
    }
    memset(rx, 0, sizeof(*rx));
    rx->frame_len = frame_len;
}

/* CDC is a byte stream: accumulate chunks, find 0xA5, then validate a frame. */
int exam_rece_data(receice_sta *rx, const uint8_t *data, size_t n, uint8_t *out)
{
    size_t i, skip;

    if (rx == NULL || out == NULL) {
        return 0;
    }
    if (n > sizeof(rx->buf) - rx->len) {      
        rx->len = 0u;
        return 0;
    }
    if (data != NULL && n > 0u) {
        memcpy(rx->buf + rx->len, data, n);
        rx->len += n;
    }

    for (;;) {
        if (rx->len == 0u) {
            return 0;
        }
        
        /* Discard bytes before the next possible frame header. */
        if (rx->buf[0] != HEAD) {
            for (i = 1u; i < rx->len && rx->buf[i] != HEAD; ++i) { }
            skip = i;
            if (skip < rx->len) {
                memmove(rx->buf, rx->buf + skip, rx->len - skip);
            }
            rx->len -= skip;
            if (rx->len == 0u) {
                return 0;
            }
        }
        /* Keep partial frames for the next CDC callback. */
        if (rx->len < rx->frame_len) {         
            return 0;
        }
        if (Verify_CRC16_Check_Sum(rx->buf, rx->frame_len)) { 
            memcpy(out, rx->buf, rx->frame_len);
            rx->frames_ok++;
            memmove(rx->buf, rx->buf + rx->frame_len, rx->len - rx->frame_len);
            rx->len -= rx->frame_len;
            return 1;                          
        }
       
        /* A bad CRC invalidates this header; search again one byte later. */
        rx->frames_bad_crc++;
        memmove(rx->buf, rx->buf + 1u, rx->len - 1u);
        rx->len -= 1u;
    }
}


#define SEND_PERIOD_MS   10u /* 100 Hz feedback to the vision program. */



/* fire_enable follows the protocol: 0=idle, 1=track, 2=fire. */
static void apply_target(float yaw_angle, float yaw_speed, float yaw_acc,
                         float pitch_angle, float pitch_speed, float pitch_acc,
                         uint8_t fire_enable)
{
    taskENTER_CRITICAL();
    Control_Gimbal_Info.upper_data.yaw_angle = yaw_angle; 
		Control_Gimbal_Info.upper_data.yaw_speed = yaw_speed; 
		Control_Gimbal_Info.upper_data.yaw_acc = yaw_acc;
    Control_Gimbal_Info.upper_data.pitch_angle = pitch_angle;
		Control_Gimbal_Info.upper_data.pitch_speed = pitch_speed;
		Control_Gimbal_Info.upper_data.pitch_acc = pitch_acc;
		Control_Magazine_Info.fire_enable = fire_enable;
    taskEXIT_CRITICAL();
}


/* Values placed on the wire must already use rad and rad/s. */
static void read_gimbal_state(float *yaw, float *pitch,
                              float *yaw_speed, float *pitch_speed)
{
    *yaw = Control_Gimbal_Info.Measure.Yaw_IMU_Angle; *pitch = Control_Gimbal_Info.Measure.Pitch_Motor_Angle;
    *yaw_speed =Control_Gimbal_Info.Measure.Yaw_Motor_Gyro; *pitch_speed = Control_Gimbal_Info.Measure.Pitch_Motor_Gyro;

}



static void process_received_frame(void)
{
    receive_data d;

    if (Receive_Task(receive, sizeof(receive), &d) != 0) {
        apply_target(d.yaw_angle, d.yaw_speed, d.yaw_acc,
                     d.pitch_angle, d.pitch_speed, d.pitch_acc,
                     d.fire_enable);
    }
}

static void process_received_chunk(const detect_rx_chunk_t *chunk)
{
    if (exam_rece_data(&rx, chunk->data, chunk->length, receive) != 0) {
        do {
            process_received_frame();
        } while (exam_rece_data(&rx, NULL, 0U, receive) != 0);
    }
}

/* Format and queue one infantry feedback frame every SEND_PERIOD_MS. */
void Detect_Task(void const *argument)
{
    (void)argument;

    TickType_t send_period = pdMS_TO_TICKS(SEND_PERIOD_MS);
    TickType_t send_tick;

    if (send_period == 0U) {
        send_period = 1U;
    }

    receive_init(&rx, sizeof(receive));
    memset(send, 0, sizeof(send));
    send_tick = xTaskGetTickCount();

    for (;;) {
        detect_rx_chunk_t chunk;
        TickType_t now = xTaskGetTickCount();
        TickType_t elapsed = (TickType_t)(now - send_tick);
        TickType_t wait_ticks = (elapsed < send_period) ? (send_period - elapsed) : 0U;

        if (xQueueReceive(detect_rx_queue, &chunk, wait_ticks) == pdTRUE) {
            UBaseType_t pending = uxQueueMessagesWaiting(detect_rx_queue);

            process_received_chunk(&chunk);
            for (UBaseType_t i = 0U; i < pending; ++i) {
                if (xQueueReceive(detect_rx_queue, &chunk, 0U) != pdTRUE) {
                    break;
                }
                process_received_chunk(&chunk);
            }
        }

        now = xTaskGetTickCount();
        if ((TickType_t)(now - send_tick) >= send_period) {
            float yaw, pitch, yaw_speed, pitch_speed;
            size_t len;

            send_tick = now;
            read_gimbal_state(&yaw, &pitch, &yaw_speed, &pitch_speed);
            len = Send_Init(send, yaw, pitch, yaw_speed, pitch_speed);
            (void)CDC_Transmit_HS(send, (uint16_t)len);
        }
    }
}
