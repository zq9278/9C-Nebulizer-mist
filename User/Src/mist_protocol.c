#include "mist_protocol.h"

#ifndef MIST_HOST_TEST
#include "main.h"
#include "usart.h"
#endif

#include <string.h>

#define MIST_MAX_PAYLOAD_SIZE      32u
#define MIST_MAX_FRAME_SIZE        (MIST_MAX_PAYLOAD_SIZE + 11u)
#define MIST_FRAME_MIN_SIZE        11u
#define MIST_UART_TX_TIMEOUT_MS    25u

typedef struct {
  uint16_t frame_id;
  uint8_t type;
  uint16_t payload_len;
  uint8_t payload[MIST_MAX_PAYLOAD_SIZE];
} mist_rx_frame_t;

typedef struct {
  uint8_t buffer[MIST_MAX_FRAME_SIZE];
  uint16_t index;
  uint16_t expected_len;
} mist_parser_t;

typedef struct {
  bool valid;
  uint8_t cmd_id;
  uint8_t seq;
  uint16_t length;
  uint8_t frame[MIST_MAX_FRAME_SIZE];
} mist_response_cache_t;

static const mist_protocol_ops_t *g_mist_ops;
static mist_parser_t g_mist_parser;
static mist_response_cache_t g_mist_cache;
static uint16_t g_mist_last_fault_reported;
static bool g_mist_fault_report_pending;
static bool g_mist_has_rx_activity;
static uint32_t g_mist_last_rx_tick;

static uint16_t mist_crc16_modbus(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFu;

  for (uint16_t i = 0u; i < len; ++i)
  {
    crc ^= data[i];
    for (uint8_t bit = 0u; bit < 8u; ++bit)
    {
      if ((crc & 0x0001u) != 0u)
      {
        crc = (uint16_t)((crc >> 1) ^ 0xA001u);
      }
      else
      {
        crc >>= 1;
      }
    }
  }

  return crc;
}

static void mist_reset_parser(void)
{
  g_mist_parser.index = 0u;
  g_mist_parser.expected_len = 0u;
}

static uint8_t mist_level_is_valid(uint8_t level)
{
  return (uint8_t)(level <= MIST_LEVEL_HIGH);
}

static uint16_t mist_build_frame(uint16_t frame_id,
                                 uint8_t type,
                                 const uint8_t *payload,
                                 uint16_t payload_len,
                                 uint8_t *out_frame)
{
  uint16_t index = 0u;
  uint16_t crc;

  out_frame[index++] = MIST_FRAME_SOF0;
  out_frame[index++] = MIST_FRAME_SOF1;
  out_frame[index++] = (uint8_t)(frame_id & 0xFFu);
  out_frame[index++] = (uint8_t)((frame_id >> 8) & 0xFFu);
  out_frame[index++] = type;
  out_frame[index++] = (uint8_t)(payload_len & 0xFFu);
  out_frame[index++] = (uint8_t)((payload_len >> 8) & 0xFFu);

  if ((payload_len > 0u) && (payload != NULL))
  {
    memcpy(&out_frame[index], payload, payload_len);
    index = (uint16_t)(index + payload_len);
  }

  crc = mist_crc16_modbus(&out_frame[2], (uint16_t)(5u + payload_len));
  out_frame[index++] = (uint8_t)(crc & 0xFFu);
  out_frame[index++] = (uint8_t)((crc >> 8) & 0xFFu);
  out_frame[index++] = MIST_FRAME_EOF0;
  out_frame[index++] = MIST_FRAME_EOF1;

  return index;
}

static HAL_StatusTypeDef mist_send_frame(uint16_t frame_id,
                                         uint8_t type,
                                         const uint8_t *payload,
                                         uint16_t payload_len,
                                         uint8_t cmd_id,
                                         uint8_t seq,
                                         uint8_t cache_response)
{
  uint8_t frame[MIST_MAX_FRAME_SIZE];
  uint16_t frame_len = mist_build_frame(frame_id, type, payload, payload_len, frame);
  HAL_StatusTypeDef status = UART_AppTransmit(frame, frame_len, MIST_UART_TX_TIMEOUT_MS);

  if ((cache_response != 0u) && (status == HAL_OK))
  {
    g_mist_cache.valid = true;
    g_mist_cache.cmd_id = cmd_id;
    g_mist_cache.seq = seq;
    g_mist_cache.length = frame_len;
    memcpy(g_mist_cache.frame, frame, frame_len);
  }

  return status;
}

static void mist_send_ack(uint16_t frame_id, uint8_t cmd_id, uint8_t seq)
{
  uint8_t payload[3];

  payload[0] = cmd_id;
  payload[1] = seq;
  payload[2] = MIST_ERR_OK;
  (void)mist_send_frame(frame_id, MIST_FRAME_TYPE_ACK, payload, sizeof(payload), cmd_id, seq, 1u);
}

static void mist_send_nack(uint16_t frame_id, uint8_t cmd_id, uint8_t seq, uint8_t error_code)
{
  uint8_t payload[3];

  payload[0] = cmd_id;
  payload[1] = seq;
  payload[2] = error_code;
  (void)mist_send_frame(frame_id, MIST_FRAME_TYPE_NACK, payload, sizeof(payload), cmd_id, seq, 1u);
}

static void mist_send_status(uint16_t frame_id, uint8_t cmd_id, uint8_t seq)
{
  uint8_t payload[5];
  uint16_t fault_code = g_mist_ops->get_fault_code();

  payload[0] = cmd_id;
  payload[1] = seq;
  payload[2] = g_mist_ops->get_running();
  payload[3] = g_mist_ops->get_actual_level();
  payload[4] = (uint8_t)(fault_code & 0xFFu);
  (void)mist_send_frame(frame_id, MIST_FRAME_TYPE_STATUS, payload, sizeof(payload), cmd_id, seq, 1u);
}

static void mist_send_fault_async(uint16_t fault_code)
{
  uint8_t payload[4];

  payload[0] = MIST_CMD_GET_STATUS;
  payload[1] = 0x00u;
  payload[2] = (uint8_t)(fault_code & 0xFFu);
  payload[3] = (uint8_t)((fault_code >> 8) & 0xFFu);
  if (mist_send_frame(0u, MIST_FRAME_TYPE_FAULT, payload, sizeof(payload), 0u, 0u, 0u) == HAL_OK)
  {
    g_mist_last_fault_reported = fault_code;
  }
}

static void mist_handle_command(const mist_rx_frame_t *frame)
{
  uint8_t cmd_id;
  uint8_t seq;
  uint8_t error_code = MIST_ERR_OK;
  uint8_t level = MIST_LEVEL_OFF;

  g_mist_has_rx_activity = true;
  g_mist_last_rx_tick = HAL_GetTick();

  if ((frame->type != MIST_FRAME_TYPE_CMD) || (frame->payload_len < 2u))
  {
    return;
  }

  cmd_id = frame->payload[0];
  seq = frame->payload[1];

  if (g_mist_cache.valid && (g_mist_cache.cmd_id == cmd_id) && (g_mist_cache.seq == seq))
  {
    (void)UART_AppTransmit(g_mist_cache.frame, g_mist_cache.length, MIST_UART_TX_TIMEOUT_MS);
    return;
  }

  switch (cmd_id)
  {
    case MIST_CMD_PING:
      if (frame->payload_len != 2u)
      {
        mist_send_nack(frame->frame_id, cmd_id, seq, MIST_ERR_INVALID_LEN);
      }
      else
      {
        mist_send_ack(frame->frame_id, cmd_id, seq);
      }
      break;

    case MIST_CMD_SET_LEVEL:
      if (frame->payload_len != 3u)
      {
        mist_send_nack(frame->frame_id, cmd_id, seq, MIST_ERR_INVALID_LEN);
        break;
      }

      level = frame->payload[2];
      if (mist_level_is_valid(level) == 0u)
      {
        mist_send_nack(frame->frame_id, cmd_id, seq, MIST_ERR_INVALID_LEVEL);
        break;
      }

      error_code = g_mist_ops->set_level(level);
      if (error_code == MIST_ERR_OK)
      {
        mist_send_ack(frame->frame_id, cmd_id, seq);
      }
      else
      {
        mist_send_nack(frame->frame_id, cmd_id, seq, error_code);
      }
      break;

    case MIST_CMD_START:
      if (frame->payload_len != 2u)
      {
        mist_send_nack(frame->frame_id, cmd_id, seq, MIST_ERR_INVALID_LEN);
        break;
      }

      error_code = g_mist_ops->start();
      if (error_code == MIST_ERR_OK)
      {
        mist_send_ack(frame->frame_id, cmd_id, seq);
      }
      else
      {
        mist_send_nack(frame->frame_id, cmd_id, seq, error_code);
      }
      break;

    case MIST_CMD_STOP:
      if (frame->payload_len != 2u)
      {
        mist_send_nack(frame->frame_id, cmd_id, seq, MIST_ERR_INVALID_LEN);
        break;
      }

      (void)g_mist_ops->stop();
      mist_send_ack(frame->frame_id, cmd_id, seq);
      break;

    case MIST_CMD_GET_STATUS:
      if (frame->payload_len != 2u)
      {
        mist_send_nack(frame->frame_id, cmd_id, seq, MIST_ERR_INVALID_LEN);
      }
      else
      {
        mist_send_status(frame->frame_id, cmd_id, seq);
      }
      break;

    default:
      mist_send_nack(frame->frame_id, cmd_id, seq, MIST_ERR_UNKNOWN_CMD);
      break;
  }
}

/*
 * Shift past a false SOF / corrupt frame header to recover any valid frame
 * already buffered inside g_mist_parser.buffer (iterative, zero recursion).
 */
static void mist_shift_to_next_sof(void)
{
  for (uint16_t pos = 1u; pos < g_mist_parser.index; ++pos)
  {
    if (g_mist_parser.buffer[pos] != MIST_FRAME_SOF0)
    {
      continue;
    }

    if ((pos + 1u) < g_mist_parser.index)
    {
      if (g_mist_parser.buffer[pos + 1u] == MIST_FRAME_SOF1)
      {
        uint16_t remain = (uint16_t)(g_mist_parser.index - pos);
        memmove(g_mist_parser.buffer, &g_mist_parser.buffer[pos], remain);
        g_mist_parser.index = remain;
        g_mist_parser.expected_len = 0u;
        return;
      }
    }
    else
    {
      /* Trailing 0xAA might be the start of the next frame's AA 55 header. */
      g_mist_parser.buffer[0] = MIST_FRAME_SOF0;
      g_mist_parser.index = 1u;
      g_mist_parser.expected_len = 0u;
      return;
    }
  }

  mist_reset_parser();
}

static uint8_t mist_try_extract_buffer(mist_rx_frame_t *frame)
{
  while (g_mist_parser.index >= 7u)
  {
    uint16_t payload_len = (uint16_t)g_mist_parser.buffer[5] |
                           ((uint16_t)g_mist_parser.buffer[6] << 8);
    if (payload_len > MIST_MAX_PAYLOAD_SIZE)
    {
      mist_shift_to_next_sof();
      continue;
    }

    g_mist_parser.expected_len = (uint16_t)(MIST_FRAME_MIN_SIZE + payload_len);
    if (g_mist_parser.index < g_mist_parser.expected_len)
    {
      return 0u;
    }

    if ((g_mist_parser.buffer[g_mist_parser.expected_len - 2u] != MIST_FRAME_EOF0) ||
        (g_mist_parser.buffer[g_mist_parser.expected_len - 1u] != MIST_FRAME_EOF1))
    {
      mist_shift_to_next_sof();
      continue;
    }

    uint16_t crc_index = (uint16_t)(7u + payload_len);
    uint16_t crc_expected = (uint16_t)g_mist_parser.buffer[crc_index] |
                            ((uint16_t)g_mist_parser.buffer[crc_index + 1u] << 8);
    uint16_t crc_actual = mist_crc16_modbus(&g_mist_parser.buffer[2],
                                            (uint16_t)(5u + payload_len));

    if (crc_expected != crc_actual)
    {
      mist_shift_to_next_sof();
      continue;
    }

    frame->frame_id = (uint16_t)g_mist_parser.buffer[2] |
                      ((uint16_t)g_mist_parser.buffer[3] << 8);
    frame->type = g_mist_parser.buffer[4];
    frame->payload_len = payload_len;
    if (payload_len > 0u)
    {
      memcpy(frame->payload, &g_mist_parser.buffer[7], payload_len);
    }

    uint16_t consumed = g_mist_parser.expected_len;
    if (g_mist_parser.index > consumed)
    {
      uint16_t remain = (uint16_t)(g_mist_parser.index - consumed);
      memmove(g_mist_parser.buffer, &g_mist_parser.buffer[consumed], remain);
      g_mist_parser.index = remain;
      g_mist_parser.expected_len = 0u;
      /* Re-align leftover bytes if they do not immediately start with AA 55. */
      if ((g_mist_parser.index >= 2u) &&
          ((g_mist_parser.buffer[0] != MIST_FRAME_SOF0) ||
           (g_mist_parser.buffer[1] != MIST_FRAME_SOF1)))
      {
        mist_shift_to_next_sof();
      }
      else if ((g_mist_parser.index == 1u) && (g_mist_parser.buffer[0] != MIST_FRAME_SOF0))
      {
        mist_reset_parser();
      }
    }
    else
    {
      mist_reset_parser();
    }

    return 1u;
  }

  return 0u;
}

static uint8_t mist_parse_byte(uint8_t byte, mist_rx_frame_t *frame)
{
  if (g_mist_parser.index == 0u)
  {
    if (byte == MIST_FRAME_SOF0)
    {
      g_mist_parser.buffer[g_mist_parser.index++] = byte;
    }
    return 0u;
  }

  if (g_mist_parser.index == 1u)
  {
    if (byte == MIST_FRAME_SOF1)
    {
      g_mist_parser.buffer[g_mist_parser.index++] = byte;
    }
    else if (byte == MIST_FRAME_SOF0)
    {
      g_mist_parser.buffer[0] = MIST_FRAME_SOF0;
      g_mist_parser.index = 1u;
    }
    else
    {
      mist_reset_parser();
    }
    return 0u;
  }

  if (g_mist_parser.index >= MIST_MAX_FRAME_SIZE)
  {
    mist_shift_to_next_sof();
    if (g_mist_parser.index >= MIST_MAX_FRAME_SIZE)
    {
      mist_reset_parser();
      return 0u;
    }
  }

  g_mist_parser.buffer[g_mist_parser.index++] = byte;
  return mist_try_extract_buffer(frame);
}

void MistProtocol_Init(const mist_protocol_ops_t *ops)
{
  g_mist_ops = ops;
  MistProtocol_Reset();
}

void MistProtocol_Reset(void)
{
  memset(&g_mist_parser, 0, sizeof(g_mist_parser));
  memset(&g_mist_cache, 0, sizeof(g_mist_cache));
  g_mist_last_fault_reported = MIST_FAULT_NONE;
  g_mist_fault_report_pending = false;
  g_mist_has_rx_activity = false;
  g_mist_last_rx_tick = 0u;
}

void MistProtocol_RequestAsyncFaultReport(void)
{
  g_mist_fault_report_pending = true;
}

void MistProtocol_SendLinkProbe(void)
{
  mist_send_ack(0u, MIST_CMD_PING, 0u);
}

bool MistProtocol_HasHostActivity(void)
{
  return g_mist_has_rx_activity;
}

uint32_t MistProtocol_GetLastRxTick(void)
{
  return g_mist_last_rx_tick;
}

void MistProtocol_Process(void)
{
  uint8_t byte;
  mist_rx_frame_t frame;
  uint16_t current_fault;

  if (g_mist_ops == NULL)
  {
    return;
  }

  while (UART_AppReadByte(&byte))
  {
    if (mist_parse_byte(byte, &frame) != 0u)
    {
      mist_handle_command(&frame);
      while (mist_try_extract_buffer(&frame) != 0u)
      {
        mist_handle_command(&frame);
      }
    }
  }

  current_fault = g_mist_ops->get_fault_code();
  if ((current_fault == MIST_FAULT_NONE) && g_mist_fault_report_pending)
  {
    mist_send_fault_async(current_fault);
    g_mist_fault_report_pending = false;
    g_mist_last_fault_reported = MIST_FAULT_NONE;
  }
  else if (current_fault == MIST_FAULT_NONE)
  {
    g_mist_last_fault_reported = MIST_FAULT_NONE;
    g_mist_fault_report_pending = false;
  }
  else if (g_mist_fault_report_pending || (current_fault != g_mist_last_fault_reported))
  {
    mist_send_fault_async(current_fault);
    if (current_fault == g_mist_last_fault_reported)
    {
      g_mist_fault_report_pending = false;
    }
  }
}
