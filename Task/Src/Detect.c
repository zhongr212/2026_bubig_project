#include "Detect.h"
#include "Magazine_task.h"
#include "Control_Gaimbal_task.h"
#include "bsp_uart.h"
#include "cmsis_os.h"
#include "CRC.h"
#include "usart.h"
#include "usbd_cdc_if.h"

__attribute__((section (".RAM_D1"))) uint8_t PC_TRAN_MultiRx_Buf[2][REC_DATA_NUM];


uint8_t send[SEND_DATA_NUM];       
uint8_t receive[REC_DATA_NUM];
receice_sta rx;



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
size_t Send_Init(uint8_t out[SEND_DATA_NUM],
                       float yaw, float pitch, float yaw_speed, float pitch_speed)
{
           
		
		out[0] = HEAD;

    memcpy(&out[1],  &yaw,        sizeof(float));
    memcpy(&out[5],  &pitch,      sizeof(float));
    memcpy(&out[9],  &yaw_speed,  sizeof(float));
    memcpy(&out[13], &pitch_speed, sizeof(float));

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
    Control_Gimbal_Info.upper_data.yaw_angle = yaw_angle; 
		Control_Gimbal_Info.upper_data.yaw_speed = yaw_speed; 
		Control_Gimbal_Info.upper_data.yaw_acc = yaw_acc;
    Control_Gimbal_Info.upper_data.pitch_angle = pitch_angle;
		Control_Gimbal_Info.upper_data.pitch_speed = pitch_speed;
		Control_Gimbal_Info.upper_data.pitch_acc = pitch_acc;
		Control_Magazine_Info.fire_enable = fire_enable;
}


/* Values placed on the wire must already use rad and rad/s. */
static void read_gimbal_state(float *yaw, float *pitch,
                              float *yaw_speed, float *pitch_speed)
{
    *yaw = Control_Gimbal_Info.Measure.Yaw_IMU_Angle; *pitch = Control_Gimbal_Info.Measure.Pitch_Motor_Angle;
    *yaw_speed =Control_Gimbal_Info.Measure.Yaw_Motor_Gyro; *pitch_speed = Control_Gimbal_Info.Measure.Pitch_Motor_Gyro;

}



/* CDC_Receive_HS() passes chunks here; each call processes at most one frame. */
void rec_data(uint8_t* chunk,uint16_t leng)//cdc接收处理函数
{
 if (exam_rece_data(&rx, chunk, leng, receive) != 0) {

      receive_data d;
     if (Receive_Task(receive, sizeof(receive), &d) != 0) {//检查数据
         apply_target(d.yaw_angle, d.yaw_speed, d.yaw_acc,
                             d.pitch_angle, d.pitch_speed, d.pitch_acc,
                              d.fire_enable);//将数据传入对应结构体
       }

      }
}

/* Format and queue one infantry feedback frame every SEND_PERIOD_MS. */
void Detect_Task(void const *argument)
{
    (void)argument;

		receive_init(&rx, sizeof(receive));  //数值初始化为0       
    memset(send, 0, sizeof(send));

    uint32_t send_tick = osKernelSysTick();         
    uint32_t loop_tick = osKernelSysTick();        

    for (;;) {
        
        
            uint32_t now = osKernelSysTick();

            if ((now - send_tick) >= SEND_PERIOD_MS)
            {
                float yaw, pitch, yaw_speed, pitch_speed;
                size_t len;

                send_tick = now;

                read_gimbal_state(&yaw, &pitch, &yaw_speed, &pitch_speed);//传初值

                len = Send_Init(send, yaw, pitch, yaw_speed, pitch_speed);//组合发送帧

                (void)CDC_Transmit_HS(send, (uint16_t)len);//发送函数
            }
        

        /***********************一个保证定时发送的程序*****************************************/
        
            uint32_t elapsed = osKernelSysTick() - loop_tick;

            osDelay((elapsed < SEND_PERIOD_MS) ? (SEND_PERIOD_MS - elapsed) : 1u);
            loop_tick = osKernelSysTick();
        
    }
}
