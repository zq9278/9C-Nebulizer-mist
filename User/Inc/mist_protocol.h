#ifndef __MIST_PROTOCOL_H__
#define __MIST_PROTOCOL_H__

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define MIST_FRAME_SOF0               0xAAu
#define MIST_FRAME_SOF1               0x55u
#define MIST_FRAME_EOF0               0x0Du
#define MIST_FRAME_EOF1               0x0Au

#define MIST_FRAME_TYPE_CMD           0x31u
#define MIST_FRAME_TYPE_ACK           0x32u
#define MIST_FRAME_TYPE_NACK          0x33u
#define MIST_FRAME_TYPE_STATUS        0x34u
#define MIST_FRAME_TYPE_FAULT         0x35u

#define MIST_CMD_PING                 0x40u
#define MIST_CMD_SET_LEVEL            0x41u
#define MIST_CMD_START                0x42u
#define MIST_CMD_STOP                 0x43u
#define MIST_CMD_GET_STATUS           0x44u

#define MIST_LEVEL_OFF                0u
#define MIST_LEVEL_LOW                1u
#define MIST_LEVEL_MID                2u
#define MIST_LEVEL_HIGH               3u

#define MIST_ERR_OK                   0x00u
#define MIST_ERR_UNKNOWN_CMD          0x01u
#define MIST_ERR_INVALID_LEN          0x02u
#define MIST_ERR_INVALID_LEVEL        0x03u
#define MIST_ERR_BUSY                 0x04u
#define MIST_ERR_NOT_READY            0x05u
#define MIST_ERR_INTERNAL_ERROR       0x06u
#define MIST_ERR_SAFETY_LOCKED        0x07u
#define MIST_ERR_UNSUPPORTED          0x08u
#define MIST_ERR_BAD_STATE            0x09u

#define MIST_FAULT_NONE               0x0000u
#define MIST_FAULT_DRIVER_OVERCURRENT 0x0001u
#define MIST_FAULT_DRIVER_OVERTEMP    0x0002u
#define MIST_FAULT_ATOMIZER_OPEN      0x0003u
#define MIST_FAULT_ATOMIZER_SHORT     0x0004u
#define MIST_FAULT_STARTUP_FAILED     0x0005u
#define MIST_FAULT_UNDERVOLTAGE       0x0006u
#define MIST_FAULT_OVERVOLTAGE        0x0007u
#define MIST_FAULT_MCU_INTERNAL       0x0008u
#define MIST_FAULT_LOW_WATER          0x0009u

typedef struct {
  uint8_t (*set_level)(uint8_t level);
  uint8_t (*start)(void);
  uint8_t (*stop)(void);
  uint8_t (*get_running)(void);
  uint8_t (*get_actual_level)(void);
  uint16_t (*get_fault_code)(void);
} mist_protocol_ops_t;

void MistProtocol_Init(const mist_protocol_ops_t *ops);
void MistProtocol_Process(void);
void MistProtocol_Reset(void);
void MistProtocol_RequestAsyncFaultReport(void);
void MistProtocol_SendLinkProbe(void);
bool MistProtocol_HasHostActivity(void);
uint32_t MistProtocol_GetLastRxTick(void);

#ifdef __cplusplus
}
#endif

#endif /* __MIST_PROTOCOL_H__ */
