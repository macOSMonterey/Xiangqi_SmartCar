#include "referee.h"
#include "string.h"
#include "stdio.h"
#include "CRC8_CRC16.h"
#include "protocol.h"
#include "usart.h"
#include "Decision.h"

frame_header_struct_t referee_receive_header;
frame_header_struct_t referee_send_header;

REMOTE_t remote;
FEEDBACK_t feedback;
static uint8_t referee_tx_seq = 0U;

void init_referee_struct_data(void)
{
    memset(&referee_receive_header, 0, sizeof(frame_header_struct_t));
    memset(&referee_send_header, 0, sizeof(frame_header_struct_t));
    memset(&remote, 0, sizeof(REMOTE_t));
    memset(&feedback, 0, sizeof(FEEDBACK_t));
}

void referee_data_solve(uint8_t *frame)
{
    uint16_t cmd_id = 0;

    uint8_t index = 0;

    memcpy(&referee_receive_header, frame, sizeof(frame_header_struct_t));

    index += sizeof(frame_header_struct_t);

    memcpy(&cmd_id, frame + index, sizeof(uint16_t));
    index += sizeof(uint16_t);

    switch (cmd_id)
    {
        case REMOTE_CMD_ID:
        {
            memcpy(&remote, frame + index, sizeof(REMOTE_t));
            Decision_SetTarget(remote.x, remote.y, remote.yaw);
        }
        break;
        case FEEDBACK_CMD_ID:
        {
            memcpy(&feedback, frame + index, sizeof(FEEDBACK_t));
        }
        break;

        default:
        {
            break;
        }
    }
}

void Get_REMOTE(float *x, float *y, float *yaw)
{
    *x = remote.x;
    *y = remote.y;
    *yaw = remote.yaw;
}

void Get_FEEDBACK(float *x, float *y, float *yaw)
{
    *x = feedback.x;
    *y = feedback.y;
    *yaw = feedback.yaw;
}

uint8_t Referee_SendFeedback(float x_cm,
                             float y_cm,
                             float yaw_rad)
{
    uint8_t frame[REF_PROTOCOL_FRAME_MAX_SIZE];
    FEEDBACK_t report;
    uint16_t cmd_id = FEEDBACK_CMD_ID;
    uint16_t payload_len = sizeof(report);
    uint16_t frame_len;

    report.x = x_cm;
    report.y = y_cm;
    report.yaw = yaw_rad;

    frame[0] = HEADER_SOF;
    frame[1] = (uint8_t)(payload_len & 0xFFU);
    frame[2] = (uint8_t)(payload_len >> 8);
    frame[3] = ++referee_tx_seq;
    frame[4] = 0U;

    append_CRC8_check_sum(frame, REF_PROTOCOL_HEADER_SIZE);

    memcpy(frame + REF_PROTOCOL_HEADER_SIZE,
           &cmd_id,
           sizeof(cmd_id));

    memcpy(frame + REF_PROTOCOL_HEADER_SIZE + sizeof(cmd_id),
           &report,
           payload_len);

    frame_len = REF_PROTOCOL_HEADER_SIZE +
                sizeof(cmd_id) +
                payload_len +
                REF_PROTOCOL_CRC16_SIZE;

    append_CRC16_check_sum(frame, frame_len);

    return (HAL_UART_Transmit(&huart1,
                              frame,
                              frame_len,
                              100U) == HAL_OK) ? 1U : 0U;
}
