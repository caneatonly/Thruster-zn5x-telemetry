#ifndef __ZN5X_H__
#define __ZN5X_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#define ZN5X_FRAME_HEADER_0 0xEAU
#define ZN5X_FRAME_HEADER_1 0x97U
#define ZN5X_EXPECTED_LEN 22U
#define ZN5X_MAX_PAYLOAD_LEN 64U
#define ZN5X_FRAME_TIMEOUT_MS 20U

typedef struct
{
  uint32_t timestamp_ms;

  int32_t gross_raw;
  int32_t net_raw;
  int32_t peak_raw;
  int32_t adc_raw;

  uint16_t decimal_pos;
  uint16_t unit;
  uint16_t status;

  uint8_t addr;
  uint8_t func;

  bool valid;
  uint32_t frame_ok_cnt;
  uint32_t frame_err_cnt;
} ZN5X_Sample;

void zn5x_init(void);
void zn5x_feed_byte(uint8_t b, uint32_t now_ms);
void zn5x_poll_timeout(uint32_t now_ms);
bool zn5x_get_latest(ZN5X_Sample *out);
bool zn5x_format_net(const ZN5X_Sample *s, char *buf, size_t n);

#ifdef __cplusplus
}
#endif

#endif /* __ZN5X_H__ */
