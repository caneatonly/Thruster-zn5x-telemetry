#include "zn5x.h"

#include "stm32f1xx_hal.h"

#include <stdio.h>
#include <string.h>

typedef enum
{
  ZN5X_WAIT_ADDR = 0,
  ZN5X_WAIT_FUNC,
  ZN5X_READ_LEN,
  ZN5X_READ_PAYLOAD,
  ZN5X_READ_CRC_LO,
  ZN5X_READ_CRC_HI
} ZN5X_ParseState;

typedef struct
{
  ZN5X_ParseState state;
  uint8_t addr;
  uint8_t func;
  uint8_t len;
  uint8_t payload[ZN5X_MAX_PAYLOAD_LEN];
  uint8_t payload_index;
  uint8_t crc_lo;
  uint8_t crc_hi;
  uint32_t last_byte_ms;
} ZN5X_Parser;

static ZN5X_Parser g_parser;
static ZN5X_Sample g_latest;
static bool g_has_valid = false;
static uint32_t g_frame_ok_cnt = 0U;
static uint32_t g_frame_err_cnt = 0U;

static void zn5x_parser_reset(void)
{
  g_parser.state = ZN5X_WAIT_ADDR;
  g_parser.addr = 0U;
  g_parser.func = 0U;
  g_parser.len = 0U;
  g_parser.payload_index = 0U;
  g_parser.crc_lo = 0U;
  g_parser.crc_hi = 0U;
  g_parser.last_byte_ms = 0U;
}

static uint16_t zn5x_u16_be(const uint8_t *p)
{
  return (uint16_t)(((uint16_t)p[0] << 8) | p[1]);
}

/* CDAB: [A B][C D] -> [C D A B] */
static int32_t zn5x_cdab_i32(uint16_t reg_hi, uint16_t reg_lo)
{
  uint8_t a = (uint8_t)(reg_hi >> 8);
  uint8_t b = (uint8_t)(reg_hi & 0xFFU);
  uint8_t c = (uint8_t)(reg_lo >> 8);
  uint8_t d = (uint8_t)(reg_lo & 0xFFU);

  uint32_t u = ((uint32_t)c << 24) | ((uint32_t)d << 16) |
               ((uint32_t)a << 8) | (uint32_t)b;
  return (int32_t)u;
}

static void zn5x_record_error(void)
{
  g_frame_err_cnt++;
}

static uint16_t zn5x_modbus_crc16(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;

  for (uint16_t i = 0U; i < len; i++)
  {
    crc ^= data[i];
    for (uint8_t j = 0U; j < 8U; j++)
    {
      if ((crc & 0x0001U) != 0U)
      {
        crc = (uint16_t)((crc >> 1) ^ 0xA001U);
      }
      else
      {
        crc >>= 1;
      }
    }
  }

  return crc;
}

static bool zn5x_crc_ok(void)
{
  uint8_t buf[3U + ZN5X_MAX_PAYLOAD_LEN];
  uint16_t calc_crc;
  uint16_t recv_crc;
  uint16_t n;

  buf[0] = g_parser.addr;
  buf[1] = g_parser.func;
  buf[2] = g_parser.len;
  if (g_parser.len > 0U)
  {
    memcpy(&buf[3], g_parser.payload, g_parser.len);
  }

  n = (uint16_t)(3U + g_parser.len);
  calc_crc = zn5x_modbus_crc16(buf, n);
  recv_crc = (uint16_t)g_parser.crc_lo | ((uint16_t)g_parser.crc_hi << 8);

  return (calc_crc == recv_crc);
}

static void zn5x_process_frame(uint32_t now_ms)
{
  uint16_t regs[11];

  if (g_parser.len != ZN5X_EXPECTED_LEN)
  {
    zn5x_record_error();
    return;
  }

  for (uint8_t i = 0U; i < 11U; i++)
  {
    regs[i] = zn5x_u16_be(&g_parser.payload[2U * i]);
  }

  g_frame_ok_cnt++;

  g_latest.timestamp_ms = now_ms;
  g_latest.addr = g_parser.addr;
  g_latest.func = g_parser.func;

  g_latest.gross_raw = zn5x_cdab_i32(regs[0], regs[1]);
  g_latest.net_raw = zn5x_cdab_i32(regs[2], regs[3]);
  g_latest.peak_raw = zn5x_cdab_i32(regs[4], regs[5]);
  g_latest.adc_raw = zn5x_cdab_i32(regs[6], regs[7]);

  g_latest.decimal_pos = regs[8];
  g_latest.unit = regs[9];
  g_latest.status = regs[10];

  g_latest.valid = true;
  g_latest.frame_ok_cnt = g_frame_ok_cnt;
  g_latest.frame_err_cnt = g_frame_err_cnt;
  g_has_valid = true;
}

static uint32_t zn5x_irq_save(void)
{
  uint32_t primask = __get_PRIMASK();
  __disable_irq();
  return primask;
}

static void zn5x_irq_restore(uint32_t primask)
{
  if ((primask & 1U) == 0U)
  {
    __enable_irq();
  }
}

void zn5x_init(void)
{
  uint32_t primask = zn5x_irq_save();
  memset(&g_latest, 0, sizeof(g_latest));
  g_has_valid = false;
  g_frame_ok_cnt = 0U;
  g_frame_err_cnt = 0U;
  zn5x_parser_reset();
  zn5x_irq_restore(primask);
}

void zn5x_feed_byte(uint8_t b, uint32_t now_ms)
{
  switch (g_parser.state)
  {
    case ZN5X_WAIT_ADDR:
      g_parser.addr = b;
      g_parser.state = ZN5X_WAIT_FUNC;
      g_parser.last_byte_ms = now_ms;
      break;

    case ZN5X_WAIT_FUNC:
      if (b == ZN5X_MODBUS_FUNC_READ_HOLDING)
      {
        g_parser.func = b;
        g_parser.state = ZN5X_READ_LEN;
        g_parser.last_byte_ms = now_ms;
      }
      else
      {
        /* sliding re-sync: current byte may be next frame addr */
        g_parser.addr = b;
        g_parser.last_byte_ms = now_ms;
      }
      break;

    case ZN5X_READ_LEN:
      g_parser.len = b;
      g_parser.payload_index = 0U;
      g_parser.last_byte_ms = now_ms;

      if ((g_parser.len == 0U) || (g_parser.len > ZN5X_MAX_PAYLOAD_LEN))
      {
        zn5x_record_error();
        /* sliding re-sync: current byte may be next frame addr */
        g_parser.addr = b;
        g_parser.state = ZN5X_WAIT_FUNC;
      }
      else
      {
        g_parser.state = ZN5X_READ_PAYLOAD;
      }
      break;

    case ZN5X_READ_PAYLOAD:
      g_parser.payload[g_parser.payload_index++] = b;
      g_parser.last_byte_ms = now_ms;

      if (g_parser.payload_index >= g_parser.len)
      {
        g_parser.state = ZN5X_READ_CRC_LO;
      }
      break;

    case ZN5X_READ_CRC_LO:
      g_parser.crc_lo = b;
      g_parser.last_byte_ms = now_ms;
      g_parser.state = ZN5X_READ_CRC_HI;
      break;

    case ZN5X_READ_CRC_HI:
      g_parser.crc_hi = b;
      g_parser.last_byte_ms = now_ms;
      if (zn5x_crc_ok())
      {
        zn5x_process_frame(now_ms);
      }
      else
      {
        zn5x_record_error();
      }
      zn5x_parser_reset();
      break;

    default:
      zn5x_parser_reset();
      break;
  }
}

void zn5x_poll_timeout(uint32_t now_ms)
{
  if (g_parser.state == ZN5X_WAIT_ADDR)
  {
    return;
  }

  if ((now_ms - g_parser.last_byte_ms) > ZN5X_FRAME_TIMEOUT_MS)
  {
    zn5x_record_error();
    zn5x_parser_reset();
  }
}

bool zn5x_get_latest(ZN5X_Sample *out)
{
  bool valid_snapshot;
  uint32_t primask;

  if (out == NULL)
  {
    return false;
  }

  primask = zn5x_irq_save();
  *out = g_latest;
  out->frame_ok_cnt = g_frame_ok_cnt;
  out->frame_err_cnt = g_frame_err_cnt;
  out->valid = g_has_valid;
  valid_snapshot = g_has_valid;
  zn5x_irq_restore(primask);

  return valid_snapshot;
}

static uint32_t zn5x_pow10_u32(uint16_t n)
{
  static const uint32_t k_pow10[] = {
    1U, 10U, 100U, 1000U, 10000U,
    100000U, 1000000U, 10000000U, 100000000U, 1000000000U
  };

  if (n > 9U)
  {
    return 1U;
  }
  return k_pow10[n];
}

bool zn5x_format_net(const ZN5X_Sample *s, char *buf, size_t n)
{
  uint16_t decimals;
  uint32_t scale;
  uint32_t abs_raw;
  uint32_t integer_part;
  uint32_t frac_part;
  bool neg;
  int len;

  if ((s == NULL) || (buf == NULL) || (n == 0U) || (!s->valid))
  {
    return false;
  }

  decimals = s->decimal_pos;
  if (decimals > 9U)
  {
    decimals = 0U;
  }

  neg = (s->net_raw < 0);
  if (neg)
  {
    abs_raw = (uint32_t)(-(int64_t)s->net_raw);
  }
  else
  {
    abs_raw = (uint32_t)s->net_raw;
  }

  scale = zn5x_pow10_u32(decimals);
  integer_part = abs_raw / scale;
  frac_part = abs_raw % scale;

  if (decimals == 0U)
  {
    len = snprintf(buf, n, "%s%lu", neg ? "-" : "", (unsigned long)integer_part);
  }
  else
  {
    char frac_buf[16];
    (void)snprintf(frac_buf, sizeof(frac_buf), "%0*lu", (int)decimals,
                   (unsigned long)frac_part);
    len = snprintf(buf, n, "%s%lu.%s", neg ? "-" : "",
                   (unsigned long)integer_part, frac_buf);
  }

  if ((len < 0) || ((size_t)len >= n))
  {
    return false;
  }

  return true;
}
