#ifndef STREAM_TRANSPORT_BLE
#define STREAM_TRANSPORT_BLE 1 /* 0: UART; 1: BLE */
#endif

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/uart.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/util.h>

#include <inttypes.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <bluetooth/services/nus.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>
#include <zephyr/bluetooth/hci_vs.h>
#include <zephyr/sys/atomic.h>

#include "ads1298.h"

#define LOG_MODULE_NAME ads_spi
LOG_MODULE_REGISTER(LOG_MODULE_NAME, LOG_LEVEL_INF);

#define SLEEP_TIME_MS 1000
#define DEBOUNCE_TIME_MS 200
#define NUM_BUTTONS 4
#define NUM_LEDS 4
#define BRIGHTNESS_STEPS 5
#define BRIGHTNESS_PREVIEW_MS 300

#define BUTTON_NODE(n) DT_ALIAS(sw##n)
#define LED_NODE(n) DT_ALIAS(ledext##n)

static int led_brightness_levels[NUM_LEDS][BRIGHTNESS_STEPS] = {
    {255, 192, 128, 64, 0}, // LED 1
    {255, 192, 128, 64, 0}, // LED 2
    {255, 192, 128, 64, 0}, // LED 3
    {255, 192, 128, 64, 0}  // LED 4
};

static int current_led = -1; // no LED lit initially
static int current_brightness[NUM_LEDS] = {0};
static bool increase_brightness = true;
static uint32_t last_press_time = 0;
static int brightness_target_led = 0; /* Used when current_led is dark (-1) */

struct button {
  const struct gpio_dt_spec spec;
  struct gpio_callback callback;
};

static struct button buttons[NUM_BUTTONS] = {
    {GPIO_DT_SPEC_GET_OR(BUTTON_NODE(0), gpios, {0})},
    {GPIO_DT_SPEC_GET_OR(BUTTON_NODE(1), gpios, {0})},
    {GPIO_DT_SPEC_GET_OR(BUTTON_NODE(2), gpios, {0})},
    {GPIO_DT_SPEC_GET_OR(BUTTON_NODE(3), gpios, {0})},
};

static struct gpio_dt_spec leds[NUM_LEDS] = {
    GPIO_DT_SPEC_GET_OR(LED_NODE(0), gpios, {0}),
    GPIO_DT_SPEC_GET_OR(LED_NODE(1), gpios, {0}),
    GPIO_DT_SPEC_GET_OR(LED_NODE(2), gpios, {0}),
    GPIO_DT_SPEC_GET_OR(LED_NODE(3), gpios, {0}),
};

/* ================= Global state ================= */
static atomic_t g_streaming = ATOMIC_INIT(0);
static struct k_work stream_on_work;
static struct k_work stream_off_work;
static struct k_work remote_btn1_work;
static struct k_work remote_btn4_work;

/* ================= Devicetree bindings ================= */
#define MY_SPI_MASTER DT_NODELABEL(my_spi_master)
#define MY_SPI_MASTER_CS_DT_SPEC                                               \
  SPI_CS_GPIOS_DT_SPEC_GET(DT_NODELABEL(reg_my_spi_master))

/* ================= GPIO pins ================= */
#define ADS_GPIO_PORT1_NODE DT_NODELABEL(gpio1)
#define ADS_PIN_PWRS 0  /* P1.00: PWDN+RESET */
#define ADS_PIN_START 1 /* P1.01: START */
#define ADS_PIN_DRDY 10 /* P1.10: DRDY */

/* ================= PPK2 / logic-trace GPIOs =================
 * Expose internal states on P0.00..P0.03 so you can align PPK2 power
 * traces with system activity.
 *
 * P1.02 STREAMING_EN     : g_streaming == 1
 * P1.03 BLE_CONNECTED    : BLE connection established
 * P1.04 TX_ACTIVE        : High during BLE transmission active (streaming on)
 * P1.05 LED_STEP_PULSE   : Toggles on each BTN1 press
 */
#define PPK_GPIO_NODE DT_NODELABEL(gpio1)
#define PPK_PIN_STREAMING_EN 2
#define PPK_PIN_BLE_CONNECTED 3
#define PPK_PIN_TX_ACTIVE 4
#define PPK_PIN_LED_STEP_PULSE 5

static const struct device *ppk_gpio;

static inline void ppk_gpio_set(uint32_t pin, int value) {
  if (!ppk_gpio) {
    return;
  }
  gpio_pin_set(ppk_gpio, pin, value);
}

static inline void ppk_gpio_toggle(uint32_t pin) {
  if (!ppk_gpio) {
    return;
  }
  gpio_pin_toggle(ppk_gpio, pin);
}

static void ppk_gpio_init(void) {
  ppk_gpio = DEVICE_DT_GET(PPK_GPIO_NODE);
  if (!device_is_ready(ppk_gpio)) {
    ppk_gpio = NULL;
    LOG_ERR("PPK GPIO0 not ready");
    return;
  }

  /* Standard drive strength (low power) */
  (void)gpio_pin_configure(ppk_gpio, PPK_PIN_STREAMING_EN,
                           GPIO_OUTPUT_INACTIVE);
  (void)gpio_pin_configure(ppk_gpio, PPK_PIN_BLE_CONNECTED,
                           GPIO_OUTPUT_INACTIVE);
  (void)gpio_pin_configure(ppk_gpio, PPK_PIN_TX_ACTIVE, GPIO_OUTPUT_INACTIVE);
  (void)gpio_pin_configure(ppk_gpio, PPK_PIN_LED_STEP_PULSE,
                           GPIO_OUTPUT_INACTIVE);

  ppk_gpio_set(PPK_PIN_STREAMING_EN, 0);
  ppk_gpio_set(PPK_PIN_BLE_CONNECTED, 0);
  ppk_gpio_set(PPK_PIN_TX_ACTIVE, 0);
  ppk_gpio_set(PPK_PIN_LED_STEP_PULSE, 0);
}

/* ================= SPI setup ================= */
static const struct device *spi_dev;
static struct spi_config spi_cfg = {
    .operation = SPI_WORD_SET(8) | SPI_TRANSFER_MSB | SPI_MODE_CPHA,
    .frequency = 7000000,
    .slave = 0,
    .cs = {.gpio = MY_SPI_MASTER_CS_DT_SPEC, .delay = 0},
};

/* ================= GPIO devices ================= */
static const struct device *gpio1;

#define FRAME_BYTES 27 /* RDATAC: 3(status) + 8*3 */

/* ================= DRDY interrupt ================= */
static struct gpio_callback drdy_cb;
static struct k_sem drdy_sem;

/* ================= Diagnostic Counters ================= */
static atomic_t g_frame_drops =
    ATOMIC_INIT(0); /* Frames dropped due to queue full */
static atomic_t g_ble_busy =
    ATOMIC_INIT(0); /* BLE send busy/backpressure events */
static atomic_t g_total_samples = ATOMIC_INIT(0); /* Total samples captured */

/* ================= LED switch ================= */
static bool chase_running = false;

#define DRDY_PER_LED_STEP 4
static volatile uint8_t drdy_div = 0;

static int chase_seq[5] = {0, 1, 2, 3, -1};
static volatile uint8_t chase_pos = 0;

static atomic_t g_ch7only = ATOMIC_INIT(0);
static uint8_t ch7_seq_pos = 0;
static const int ch7_led_seq[6] = {0, 1, 2, 3, -1, -1};

/* ============= START + TIME ============= */
#define CTRL_MAGIC 0xA55AF00Du
#define CTRL_TYPE_SYNC 0x53 /* 'S'：Start */
#define CTRL_TYPE_TIME 0x54 /* 'T'：Time */
#define PROTO_VERSION 2
#define PHASE_NA 0xFF /* CH7-only */
#define HB_INTERVAL_MS 1000
#define REMOTE_CMD_BTN1 0x01
#define REMOTE_CMD_BTN4 0x04

static volatile uint8_t g_phase_sample =
    PHASE_NA; /* phase stamped for the *current* sample */

static inline uint8_t get_led_phase(void) {
  if (chase_running) {
    int idx = chase_seq[chase_pos]; /* 0..3 or -1 */
    return (uint8_t)((idx >= 0) ? idx : 4);
  }

  if (atomic_get(&g_ch7only)) {
    int idx = current_led; /* 0..3 or -1=dark */
    return (uint8_t)((idx >= 0) ? idx : 4);
  }

  return PHASE_NA;
}

static inline void turn_on_led_isr(int led_index) {
  if (led_index >= 0 && led_index < NUM_LEDS) {
    brightness_target_led = led_index;
  }
  // dark all
  for (int i = 0; i < NUM_LEDS; i++) {
    gpio_pin_set(leds[i].port, leds[i].pin, 1);
  }
  // LED selected on
  if (led_index >= 0 && led_index < NUM_LEDS) {
    gpio_pin_set(leds[led_index].port, leds[led_index].pin, 0);
  }
}

static void drdy_isr(const struct device *port, struct gpio_callback *cb,
                     uint32_t pins) {
  ARG_UNUSED(port);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);

  /* Latch CURRENT phase BEFORE switching LED */
  g_phase_sample = get_led_phase();

  /* Trigger sampling first (sample thread will read ADS frame) */
  k_sem_give(&drdy_sem);

  /* Switch LED AFTER latching phase (prepare for next cycle) */
  if (chase_running) {
    drdy_div++;
    if (drdy_div >= DRDY_PER_LED_STEP) { /* 4 DRDY = 1 LED step */
      drdy_div = 0u;
      chase_pos = (chase_pos + 1) % 5;
      int idx = chase_seq[chase_pos];
      turn_on_led_isr(idx);
    }
  }
}

/* ======== Common streaming constants for UART + BLE ======== */
#define STREAM_N_CHANNELS 4
#define STREAM_FRAME_BYTES (STREAM_N_CHANNELS * 3 + 1) /* +1 for phase byte */

/* ================= SENT ================= */
typedef struct {
  int32_t ch[STREAM_N_CHANNELS];
  uint8_t phase; /* Current LED phase (0-4) for robust demux */
} samp_t;

K_MSGQ_DEFINE(tx_q, sizeof(samp_t), 4096, 4);
static atomic_t g_need_sync = ATOMIC_INIT(0);

/* ================= ADS1298 SPI  ================= */
static int ads_spi_write_bytes(const uint8_t *buf, size_t len) {
  struct spi_buf txb = {.buf = (void *)buf, .len = len};
  struct spi_buf_set tx = {.buffers = &txb, .count = 1};
  return spi_write(spi_dev, &spi_cfg, &tx);
}
static int ads_spi_txrx(const uint8_t *tx_buf, size_t tx_len, uint8_t *rx_buf,
                        size_t rx_len) {
  struct spi_buf txb[2] = {{.buf = (void *)tx_buf, .len = tx_len},
                           {.buf = NULL, .len = rx_len}};
  struct spi_buf rxb[2] = {{.buf = NULL, .len = tx_len},
                           {.buf = rx_buf, .len = rx_len}};
  struct spi_buf_set tx = {.buffers = txb, .count = 2};
  struct spi_buf_set rx = {.buffers = rxb, .count = 2};
  return spi_transceive(spi_dev, &spi_cfg, &tx, &rx);
}
static inline void udelay(uint32_t us) { k_busy_wait(us); }
static int ads_cmd(uint8_t cmd) { return ads_spi_write_bytes(&cmd, 1); }
static int ads_rreg(uint8_t addr, uint8_t *data, size_t n) {
  uint8_t op[2] = {(uint8_t)(CMD_RREG | (addr & 0x1F)), (uint8_t)(n - 1)};
  return ads_spi_txrx(op, sizeof(op), data, n);
}
static int ads_wreg(uint8_t addr, const uint8_t *data, size_t n) {
  uint8_t op[2] = {(uint8_t)(CMD_WREG | (addr & 0x1F)), (uint8_t)(n - 1)};
  struct spi_buf txv[2] = {{.buf = op, .len = sizeof(op)},
                           {.buf = (void *)data, .len = n}};
  struct spi_buf_set tx = {.buffers = txv, .count = 2};
  return spi_write(spi_dev, &spi_cfg, &tx);
}

static inline void append_s24be(uint8_t *buf, volatile size_t *p_off,
                                size_t buf_sz, int32_t s) {
  uint32_t u24 = (uint32_t)s & 0xFFFFFFu;
  if (*p_off + 3 > buf_sz)
    return;
  buf[(*p_off) + 0] = (uint8_t)((u24 >> 16) & 0xFF);
  buf[(*p_off) + 1] = (uint8_t)((u24 >> 8) & 0xFF);
  buf[(*p_off) + 2] = (uint8_t)(u24 & 0xFF);
  *p_off += 3;
}

/* ================= Bring-up steps ================= */
static int ads_reset_sequence(void) {
  int err;
  err = gpio_pin_set(gpio1, ADS_PIN_PWRS, 0);
  if (err)
    return err;
  k_msleep(5);
  err = gpio_pin_set(gpio1, ADS_PIN_PWRS, 1);
  if (err)
    return err;
  k_msleep(5);
  err = ads_cmd(CMD_RESET);
  if (err)
    return err;
  udelay(50);
  return 0;
}

static int ads_read_id(uint8_t *out_id) {
  int err = ads_cmd(CMD_SDATAC);
  if (err)
    return err;
  udelay(10);
  return ads_rreg(REG_ID, out_id, 1);
}

static int ads_config_ch(void) {
  uint8_t ch_cfg[8] = {
      (uint8_t)(PD_n | SHORTED),            /* CH1 */
      (uint8_t)(PD_n | SHORTED),            /* CH2 */
      (uint8_t)(PD_n | SHORTED),            /* CH3 */
      (uint8_t)(PD_n | SHORTED),            /* CH4 */
      (uint8_t)(GAIN_1X | ELECTRODE_INPUT), /* CH5 */
      (uint8_t)(GAIN_1X | ELECTRODE_INPUT), /* CH6 */
      (uint8_t)(GAIN_1X | ELECTRODE_INPUT), /* CH7 */
      (uint8_t)(GAIN_1X | ELECTRODE_INPUT)  /* CH8 */
  };
  return ads_wreg(CH1SET, ch_cfg, 8);
}

static int ads_basic_global_config(void) {
  int err;
  uint8_t cfg1 = SPS_4k; /* 4 kSPS */
  err = ads_wreg(CONFIG1, &cfg1, 1);
  if (err)
    return err;
  uint8_t cfg3 = CONFIG3_const | PD_REFBUF | VREF_4V;
  err = ads_wreg(CONFIG3, &cfg3, 1);
  if (err)
    return err;
  return 0;
}

/* ================= RDATAC  ================= */
static inline int32_t parse24(const uint8_t *d) {
  int32_t raw = ((int32_t)d[0] << 16) | ((int32_t)d[1] << 8) | d[2];
  return (raw << 8) >> 8;
}

static int ads_read_frame_rdatac(uint8_t *rx27) {
  uint8_t zeros[FRAME_BYTES] = {0};
  struct spi_buf txb = {.buf = zeros, .len = FRAME_BYTES};
  struct spi_buf rxb = {.buf = rx27, .len = FRAME_BYTES};
  struct spi_buf_set tx = {.buffers = &txb, .count = 1};
  struct spi_buf_set rx = {.buffers = &rxb, .count = 1};
  return spi_transceive(spi_dev, &spi_cfg, &tx, &rx);
}

/* ================= Capture thread ================= */
static void ads_capture_thread(void *p1, void *p2, void *p3) {
  ARG_UNUSED(p1);
  ARG_UNUSED(p2);
  ARG_UNUSED(p3);
  uint8_t frame[FRAME_BYTES];

  while (1) {
    if (k_sem_take(&drdy_sem, K_MSEC(2)) != 0) {
      continue;
    }
    if (!atomic_get(&g_streaming)) {
      continue;
    }
    if (ads_read_frame_rdatac(frame) != 0) {
      continue;
    }

    int32_t ch5 = parse24(&frame[3 + 4 * 3]); /* CH5 */
    int32_t ch6 = parse24(&frame[3 + 5 * 3]); /* CH6 */
    int32_t ch7 = parse24(&frame[3 + 6 * 3]); /* CH7 */
    int32_t ch8 = parse24(&frame[3 + 7 * 3]); /* CH8 */

    /* Note: In BTN1 mode we now keep CH5/6 active (PD channels). */

    samp_t s;
    s.ch[0] = ch5;
    s.ch[1] = ch6;
    s.ch[2] = ch7;
    s.ch[3] = ch8;
    s.phase = g_phase_sample; /* Record current LED phase for robust demux */

    /* Track total samples captured */
    atomic_inc(&g_total_samples);

    /* Try to enqueue, count drops if queue is full */
    int rc = k_msgq_put(&tx_q, &s, K_NO_WAIT);
    if (rc != 0) {
      atomic_inc(&g_frame_drops);
    }
  }
}

/* Same UART & BLE  */
#define STREAM_TX_BUF_SZ 1024

/* ============= BLE Batching Threshold (EMI vs Latency Balance) =============
 * Frame size: 13 bytes (4 channels × 3 bytes + 1 phase byte)
 * Formula: threshold ÷ 13 = number of frames buffered before TX
 *
 * Test values for STREAM_TX_FLUSH_THRESHOLD:
 *   13   = 1 frame   (~0.25ms @ 4kSPS) - Min latency, max EMI, highest TX rate
 *   130  = 10 frames (~2.5ms @ 4kSPS)  - Balanced
 *   260  = 20 frames (~5ms @ 4kSPS)    - Good balance
 *   481  = 37 frames (~9.25ms @ 4kSPS) - Current, EMI optimized (was 240)
 *   650  = 50 frames (~12.5ms @ 4kSPS) - Lower EMI, higher latency
 *
 * Idle flush timeout: Max wait time before forcing TX if threshold not reached
 */
#define STREAM_TX_FLUSH_THRESHOLD 481 // 37 frames (~9.25ms @ 4kSPS)
#define STREAM_TX_IDLE_FLUSH_MS 10    // 10ms max wait (was 0ms for immediate)

/* ================= UART ================= */
#if !STREAM_TRANSPORT_BLE
#define TX_BUF_SZ STREAM_TX_BUF_SZ
#define TX_FLUSH_THRESHOLD STREAM_TX_FLUSH_THRESHOLD
#define TX_IDLE_FLUSH_MS STREAM_TX_IDLE_FLUSH_MS

static const struct device *uart_dev;
static uint8_t tx_buf[2][TX_BUF_SZ];
static volatile size_t tx_off = 0;
static volatile int tx_idx = 0;
static struct k_sem tx_sem;

static void uart_cb(const struct device *dev, struct uart_event *evt,
                    void *user_data) {
  ARG_UNUSED(dev);
  ARG_UNUSED(user_data);
  switch (evt->type) {
  case UART_TX_DONE:
  case UART_TX_ABORTED:
    k_sem_give(&tx_sem);
    break;
  default:
    break;
  }
}

static inline void tx_flush_blocking(const struct device *ud) {
  if (tx_off == 0)
    return;
  k_sem_take(&tx_sem, K_FOREVER);
  (void)uart_tx(ud, tx_buf[tx_idx], tx_off, SYS_FOREVER_MS);
  tx_idx ^= 1;
  tx_off = 0;
}

static inline void uart_emit_ctrl(const struct device *ud,
                                  uint8_t (*buf)[TX_BUF_SZ],
                                  volatile size_t *p_off, volatile int *p_idx,
                                  size_t buf_sz, uint8_t type,
                                  const uint8_t *payload, uint8_t plen) {
  const uint8_t hdr[6] = {0xA5, 0x5A, 0xF0, 0x0D, type, plen};
  size_t need = sizeof(hdr) + (size_t)plen;

  if (*p_off + need > buf_sz) {
    tx_flush_blocking(ud);
  }

  memcpy(&buf[*p_idx][*p_off], hdr, sizeof(hdr));
  *p_off += sizeof(hdr);

  if (plen && payload) {
    memcpy(&buf[*p_idx][*p_off], payload, plen);
    *p_off += plen;
  }
}

static inline void uart_emit_sync_pkt(const struct device *ud) {
  uint8_t payload[3] = {PROTO_VERSION, STREAM_N_CHANNELS, get_led_phase()};
  uart_emit_ctrl(ud, tx_buf, &tx_off, &tx_idx, TX_BUF_SZ, CTRL_TYPE_SYNC,
                 payload, sizeof(payload));
}

#define UART_FRAME_BYTES STREAM_FRAME_BYTES

static inline void ensure_frame_boundary_uart(const struct device *ud) {
  if (tx_off % UART_FRAME_BYTES != 0) {
    tx_flush_blocking(ud);
  }
}

static void uart_tx_thread(void *p1, void *p2, void *p3) {
  const struct device *ud = (const struct device *)p1;
  ARG_UNUSED(p2);
  ARG_UNUSED(p3);

  if (!device_is_ready(ud)) {
    LOG_ERR("uart not ready");
    return;
  }

  uart_callback_set(ud, uart_cb, NULL);
  k_sem_init(&tx_sem, 1, 1);

  uint32_t last_fill_ms = k_uptime_get_32();
  uint32_t last_hb_ms = k_uptime_get_32();
  uint32_t last_sync_ms = k_uptime_get_32(); /* For periodic SYNC */
  uint32_t tx_frame_count = 0;

  samp_t sample;

  for (;;) {
    if (atomic_cas(&g_need_sync, 1, 0)) {
      tx_flush_blocking(ud);
      uart_emit_sync_pkt(ud);
      tx_flush_blocking(ud);
    }

    if (k_msgq_get(&tx_q, &sample, K_MSEC(TX_IDLE_FLUSH_MS)) == 0) {
      if (tx_off + STREAM_FRAME_BYTES > TX_BUF_SZ) {
        tx_flush_blocking(ud);
      }

      for (int i = 0; i < STREAM_N_CHANNELS; ++i) {
        append_s24be(tx_buf[tx_idx], &tx_off, TX_BUF_SZ, sample.ch[i]);
      }

      /* Append phase byte so STREAM_FRAME_BYTES=13 is real */
      if (tx_off < TX_BUF_SZ) {
        tx_buf[tx_idx][tx_off++] = sample.phase;
      }

      tx_frame_count++;

      uint32_t now_ms = k_uptime_get_32();
      if ((now_ms - last_hb_ms) >= HB_INTERVAL_MS && atomic_get(&g_streaming)) {
        ensure_frame_boundary_uart(ud);

        uint32_t fc = tx_frame_count;
        uint32_t now = now_ms;
        uint8_t ph = get_led_phase();

        uint8_t pl[9];
        memcpy(&pl[0], &now, 4);
        memcpy(&pl[4], &fc, 4);
        pl[8] = ph;

        uart_emit_ctrl(ud, tx_buf, &tx_off, &tx_idx, TX_BUF_SZ, CTRL_TYPE_TIME,
                       pl, sizeof(pl));
        last_hb_ms = now;
      }

/* Periodic SYNC packet (10 second interval) */
#define SYNC_INTERVAL_MS 10000
      if ((now_ms - last_sync_ms) >= SYNC_INTERVAL_MS &&
          atomic_get(&g_streaming)) {
        tx_flush_blocking(ud);
        uart_emit_sync_pkt(ud);
        tx_flush_blocking(ud);
        last_sync_ms = now_ms;
        LOG_DBG("Periodic SYNC sent (UART)");
      }

      last_fill_ms = k_uptime_get_32();
      if (tx_off >= TX_FLUSH_THRESHOLD) {
        tx_flush_blocking(ud);
      }

    } else {
      uint32_t now = k_uptime_get_32();
      if (tx_off > 0 && (now - last_fill_ms) >= TX_IDLE_FLUSH_MS) {
        tx_flush_blocking(ud);
      }
    }
  }
}
#endif

/* ================= BLE ================= */
#if STREAM_TRANSPORT_BLE

static inline const char *phy2str(uint8_t phy) {
  switch (phy) {
  case BT_GAP_LE_PHY_1M:
    return "1M";
  case BT_GAP_LE_PHY_2M:
    return "2M";
  case BT_GAP_LE_PHY_CODED:
    return "CODED";
  default:
    return "?";
  }
}

/* ================= PHY update ================= */
static void phy_updated_cb(struct bt_conn *conn,
                           struct bt_conn_le_phy_info *info) {
  ARG_UNUSED(conn);
  LOG_DBG("PHY: TX=%s RX=%s", phy2str(info->tx_phy), phy2str(info->rx_phy));
}

static void le_param_updated_cb(struct bt_conn *conn, uint16_t interval,
                                uint16_t latency, uint16_t timeout) {
  ARG_UNUSED(conn);
  ARG_UNUSED(latency);
  ARG_UNUSED(timeout);

  /* Log interval to verify relay control (integer math for picolibc) */
  uint32_t interval_ms_x10 = (interval * 125) / 10; /* x0.1ms units */
  LOG_DBG("BLE interval: %u units (%u.%u ms)", interval, interval_ms_x10 / 10,
          interval_ms_x10 % 10);

  if (interval > 12) {
    LOG_WRN("  Interval too large for 4kSPS!");
  }
}

BT_CONN_CB_DEFINE(_phy_cbs_) = {
    .le_phy_updated = phy_updated_cb,
    .le_param_updated = le_param_updated_cb,
};

static atomic_t g_blebusy = ATOMIC_INIT(0);
static struct bt_conn *current_conn;
static K_SEM_DEFINE(ble_ready, 0, 1);
static size_t ble_payload_max = 20;

static void mtu_xchg_cb(struct bt_conn *conn, uint8_t err,
                        struct bt_gatt_exchange_params *params) {
  if (err) {
    LOG_WRN("MTU exchange failed (%u)", err);
    return;
  }
  uint16_t mtu = bt_gatt_get_mtu(conn);
  ble_payload_max = (mtu > 3) ? (mtu - 3) : 20;
  /* MTU exchange complete: %u bytes (silent) */
}

static struct bt_gatt_exchange_params g_mtu_params = {
    .func = mtu_xchg_cb,
};

static void nus_rx_cb(struct bt_conn *conn, const uint8_t *data, uint16_t len) {
  ARG_UNUSED(conn);

  if (!data || len == 0) {
    return;
  }

  for (uint16_t i = 0; i < len; ++i) {
    switch (data[i]) {
    case REMOTE_CMD_BTN1:
      (void)k_work_submit(&remote_btn1_work);
      LOG_DBG("Remote CMD 0x%02x -> BTN1", data[i]);
      break;
    case REMOTE_CMD_BTN4:
      (void)k_work_submit(&remote_btn4_work);
      LOG_DBG("Remote CMD 0x%02x -> BTN4", data[i]);
      break;
    default:
      LOG_WRN("Unknown remote cmd 0x%02x (len=%u)", data[i], len);
      break;
    }
  }
}
static struct bt_nus_cb nus_cbs = {
    .received = nus_rx_cb,
};

static const struct bt_data ad[] = {
    BT_DATA_BYTES(BT_DATA_FLAGS, (BT_LE_AD_GENERAL | BT_LE_AD_NO_BREDR)),
    BT_DATA(BT_DATA_NAME_COMPLETE, CONFIG_BT_DEVICE_NAME,
            sizeof(CONFIG_BT_DEVICE_NAME) - 1),
};

static const struct bt_data sd[] = {
    BT_DATA_BYTES(BT_DATA_UUID128_ALL, BT_UUID_NUS_VAL),
};

static void ble_connected(struct bt_conn *conn, uint8_t err) {
  if (err) {
    LOG_ERR("BLE conn failed (%u)", err);
    return;
  }

  current_conn = bt_conn_ref(conn);
  ppk_gpio_set(PPK_PIN_BLE_CONNECTED, 1);

  uint16_t mtu = bt_gatt_get_mtu(conn);
  ble_payload_max = (mtu > 3) ? (mtu - 3) : 20;

  (void)bt_gatt_exchange_mtu(conn, &g_mtu_params);

  /* Request 2M PHY for higher throughput */
  struct bt_conn_le_phy_param phy = {
      .options = 0,
      .pref_tx_phy = BT_GAP_LE_PHY_2M,
      .pref_rx_phy = BT_GAP_LE_PHY_2M,
  };
  (void)bt_conn_le_phy_update(conn, &phy);

  /* TX power: -8dBm set via CONFIG in prj.conf (EMI mitigation for 5m range) */

  /* Let Central (relay) control connection interval - peripheral does not
   * request */
  /* Interval will be set by relay to 7 units (8.75ms) for EMI mitigation */

  LOG_DBG("BLE connected");
  k_sem_give(&ble_ready);
}

static void ble_disconnected(struct bt_conn *conn, uint8_t reason) {
  ARG_UNUSED(conn);
  LOG_DBG("BLE disconnected (%u)", reason);
  ppk_gpio_set(PPK_PIN_BLE_CONNECTED, 0);
  if (current_conn) {
    bt_conn_unref(current_conn);
    current_conn = NULL;
  }
  ble_payload_max = 20;

  int err =
      bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
  if (err && err != -EALREADY) {
    LOG_ERR("re-adv failed err=%d", err);
  }
}

BT_CONN_CB_DEFINE(_conn_cbs) = {
    .connected = ble_connected,
    .disconnected = ble_disconnected,
};

#if defined(CONFIG_BT_USER_DATA_LEN_UPDATE)
static void dle_cb(struct bt_conn *conn,
                   struct bt_conn_le_data_len_info *info) {
  /* DLE updated (silent) */
}
BT_CONN_CB_DEFINE(_dle_cbs) = {
    .le_data_len_updated = dle_cb,
};
#endif

static void mtu_updated(struct bt_conn *conn, uint16_t tx, uint16_t rx) {
  ARG_UNUSED(tx);
  ble_payload_max = (rx > 3) ? (rx - 3) : 20;
  /* ATT MTU updated (silent) */
}

static struct bt_gatt_cb gatt_cbs = {
    .att_mtu_updated = mtu_updated,
};

static int ble_start(void) {
  int err = bt_enable(NULL);
  if (err) {
    LOG_ERR("bt_enable err=%d", err);
    return err;
  }
  bt_gatt_cb_register(&gatt_cbs);

  err = bt_nus_init(&nus_cbs);
  if (err) {
    LOG_ERR("bt_nus_init err=%d", err);
    return err;
  }

  err = bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
  if (err == -EALREADY) {
    (void)bt_le_adv_stop();
    err =
        bt_le_adv_start(BT_LE_ADV_CONN, ad, ARRAY_SIZE(ad), sd, ARRAY_SIZE(sd));
  }
  if (err) {
    LOG_ERR("bt_le_adv_start err=%d", err);
    return err;
  }

  LOG_DBG("Advertising started");
  return 0;
}

#define BLE_CHUNK_BUF_SZ STREAM_TX_BUF_SZ
#define BLE_IDLE_FLUSH_MS STREAM_TX_IDLE_FLUSH_MS

static uint8_t tx_buf[2][BLE_CHUNK_BUF_SZ];
static volatile size_t tx_off = 0;
static volatile int tx_idx = 0;

#define BLE_FRAME_BYTES STREAM_FRAME_BYTES

static void ble_flush_blocking(uint8_t buf[][BLE_CHUNK_BUF_SZ],
                               volatile size_t *p_off, volatile int *p_idx) {
  if (!current_conn || *p_off == 0) {
    *p_off = 0;
    return;
  }

  size_t sent = 0;
  while (sent < *p_off) {
    size_t chunk = *p_off - sent;
    if (chunk > ble_payload_max) {
      chunk = ble_payload_max;
    }
    int err = bt_nus_send(current_conn, &buf[*p_idx][sent], (uint16_t)chunk);

    if (err == -ENOTCONN || err == -EPIPE) {
      *p_off = 0;
      return;
    } else if (err == -ENOMEM || err == -EAGAIN) {
      atomic_inc(&g_blebusy);
      k_sleep(K_USEC(100)); /* Reduced from 300us for faster retry */
      continue;
    } else if (err == -EINVAL) {
      /* -EINVAL during connection setup (CCCD not enabled yet), expected */
      k_sleep(K_USEC(500));
      continue;
    } else if (err) {
      LOG_WRN("bt_nus_send err=%d", err);
      k_sleep(K_MSEC(1));
      continue;
    }
    sent += chunk;
  }

  *p_idx ^= 1;
  *p_off = 0;
}

static inline void ble_emit_ctrl(uint8_t buf[][BLE_CHUNK_BUF_SZ],
                                 volatile size_t *p_off, volatile int *p_idx,
                                 uint8_t type, const uint8_t *pl, uint8_t len) {
  size_t need = 4 + 1 + 1 + len;
  if (*p_off + need > BLE_CHUNK_BUF_SZ) {
    ble_flush_blocking(buf, p_off, p_idx);
  }
  uint8_t *p = &buf[*p_idx][*p_off];
  p[0] = (uint8_t)((CTRL_MAGIC >> 24) & 0xFF);
  p[1] = (uint8_t)((CTRL_MAGIC >> 16) & 0xFF);
  p[2] = (uint8_t)((CTRL_MAGIC >> 8) & 0xFF);
  p[3] = (uint8_t)(CTRL_MAGIC & 0xFF);
  p[4] = type;
  p[5] = len;
  for (uint8_t i = 0; i < len; ++i)
    p[6 + i] = pl[i];
  *p_off += need;
}

static inline void ble_emit_sync_pkt(void) {
  uint8_t payload[3] = {PROTO_VERSION, STREAM_N_CHANNELS, get_led_phase()};
  ble_emit_ctrl(tx_buf, &tx_off, &tx_idx, CTRL_TYPE_SYNC, payload,
                sizeof(payload));
}

static inline void ensure_frame_boundary_ble(void) {
  if (tx_off % BLE_FRAME_BYTES != 0) {
    ble_flush_blocking(tx_buf, &tx_off, &tx_idx);
  }
}

static void ble_tx_thread(void *p1, void *p2, void *p3) {
  ARG_UNUSED(p1);
  ARG_UNUSED(p2);
  ARG_UNUSED(p3);

  if (!current_conn) {
    k_sem_take(&ble_ready, K_FOREVER);
  }

  uint32_t last_fill_ms = k_uptime_get_32();
  uint32_t last_hb_ms = k_uptime_get_32();
  uint32_t last_sync_ms = k_uptime_get_32(); /* For periodic SYNC */
  uint32_t tx_frame_count = 0;

  samp_t sample;

  for (;;) {
    if (atomic_cas(&g_need_sync, 1, 0)) {
      ble_flush_blocking(tx_buf, &tx_off, &tx_idx);
      ble_emit_sync_pkt();
      ble_flush_blocking(tx_buf, &tx_off, &tx_idx);
    }

    if (k_msgq_get(&tx_q, &sample, K_MSEC(BLE_IDLE_FLUSH_MS)) == 0) {
      if (tx_off + STREAM_FRAME_BYTES > BLE_CHUNK_BUF_SZ) {
        ble_flush_blocking(tx_buf, &tx_off, &tx_idx);
      }
      for (int i = 0; i < STREAM_N_CHANNELS; ++i) {
        append_s24be(tx_buf[tx_idx], &tx_off, BLE_CHUNK_BUF_SZ, sample.ch[i]);
      }

      /* CRITICAL FIX: Append phase byte to match STREAM_FRAME_BYTES=13
       * This fixes flush alignment and reduces EMI peak jitter */
      tx_buf[tx_idx][tx_off++] = sample.phase;

      tx_frame_count++;

      uint32_t now_ms = k_uptime_get_32();
      uint8_t ph = get_led_phase();

      /* Heartbeat TIME packet (1 second interval) */
      if ((now_ms - last_hb_ms) >= HB_INTERVAL_MS && atomic_get(&g_streaming)) {
        ensure_frame_boundary_ble();

        uint32_t fc = tx_frame_count;
        uint32_t now = now_ms;

        /* Get diagnostic stats */
        uint32_t q_used = k_msgq_num_used_get(&tx_q);
        uint32_t total_drops = (uint32_t)atomic_get(&g_frame_drops);
        uint32_t total_busy = (uint32_t)atomic_get(&g_ble_busy);
        uint32_t total_samp = (uint32_t)atomic_get(&g_total_samples);

        /* Log diagnostics every second */
        LOG_DBG("TX: q=%u/%u drop=%u busy=%u samp=%u", q_used, 4096,
                total_drops, total_busy, total_samp);

        uint8_t pl[9];
        memcpy(&pl[0], &now, 4);
        memcpy(&pl[4], &fc, 4);
        pl[8] = ph;

        ble_emit_ctrl(tx_buf, &tx_off, &tx_idx, CTRL_TYPE_TIME, pl, sizeof(pl));
        last_hb_ms = now;
      }

/* Periodic SYNC packet (10 second interval) */
#define SYNC_INTERVAL_MS 10000
      if ((now_ms - last_sync_ms) >= SYNC_INTERVAL_MS &&
          atomic_get(&g_streaming)) {
        ble_flush_blocking(tx_buf, &tx_off, &tx_idx);
        ble_emit_sync_pkt();
        ble_flush_blocking(tx_buf, &tx_off, &tx_idx);
        last_sync_ms = now_ms;
        LOG_DBG("Periodic SYNC sent (BLE)");
      }

      last_fill_ms = k_uptime_get_32();
      if (tx_off >= STREAM_TX_FLUSH_THRESHOLD) {
        ble_flush_blocking(tx_buf, &tx_off, &tx_idx);
      }

    } else {
      uint32_t now = k_uptime_get_32();
      if (tx_off > 0 && (now - last_fill_ms) >= BLE_IDLE_FLUSH_MS) {
        ble_flush_blocking(tx_buf, &tx_off, &tx_idx);
      }
    }

    if (!current_conn) {
      tx_off = 0;
      tx_idx = 0;
      k_sem_take(&ble_ready, K_FOREVER);
    }
  }
}
#endif /* STREAM_TRANSPORT_BLE */

/* ================= main ================= */
#define ADS_THREAD_STACK 4096
K_THREAD_STACK_DEFINE(ads_stack, ADS_THREAD_STACK);

#if STREAM_TRANSPORT_BLE
#define BLE_THREAD_STACK 8192
K_THREAD_STACK_DEFINE(ble_stack, BLE_THREAD_STACK);
static struct k_thread ads_tid, ble_tid;
#else
#define UART_THREAD_STACK 2048
K_THREAD_STACK_DEFINE(uart_stack, UART_THREAD_STACK);
static struct k_thread ads_tid, uart_tid;
#endif

/* ===== SHDN & SPI ===== */
/* ===== SHDN moved from DT to C ===== */
#define SHDN_GPIO_NODE DT_NODELABEL(gpio1) /* Port: P1 */
#define SHDN_GPIO_PIN 11                   /* Pin:  P1.11 */
#define SHDN_ACTIVE_LOW 1                  /* 1=active-low */

static const struct device *shdn_dev;

static inline int shdn_level_enable(void) { return SHDN_ACTIVE_LOW ? 1 : 0; }
static inline int shdn_level_disable(void) { return SHDN_ACTIVE_LOW ? 0 : 1; }

static void shdn_init(void) {
  shdn_dev = DEVICE_DT_GET(SHDN_GPIO_NODE);
  if (!device_is_ready(shdn_dev)) {
    LOG_ERR("SHDN port not ready!");
    return;
  }
  (void)gpio_pin_configure(shdn_dev, SHDN_GPIO_PIN, GPIO_OUTPUT);
  gpio_pin_set(shdn_dev, SHDN_GPIO_PIN, shdn_level_enable());
}

static void set_shdn(bool enable) {
  gpio_pin_set(shdn_dev, SHDN_GPIO_PIN,
               enable ? shdn_level_enable() : shdn_level_disable());
}

#define SPI_AD8403 DT_NODELABEL(spi_ad8403)
static const struct device *spi_ad8403;

static void spi_init(void) {
  spi_ad8403 = DEVICE_DT_GET(SPI_AD8403);
  if (!device_is_ready(spi_ad8403)) {
    LOG_ERR("SPI master device not ready!");
  }
}

static struct spi_config spi_ad8403_cfg = {
    .frequency = 4000000,
    .operation = SPI_OP_MODE_MASTER | SPI_WORD_SET(8) | SPI_TRANSFER_MSB,
    .slave = 0,
    .cs =
        {
            .gpio = SPI_CS_GPIOS_DT_SPEC_GET(DT_NODELABEL(spi_cs_ad8403)),
            .delay = 0,
        },
};

static struct k_mutex spi_lock;

static int set_pot(int led_idx, int value) {
  if (led_idx < 0 || led_idx >= NUM_LEDS)
    return -EINVAL;

  uint16_t data = ((led_idx & 0x03) << 8) | (value & 0xFF);
  uint8_t tx_buffer[2] = {(uint8_t)(data >> 8), (uint8_t)(data & 0xFF)};

  const struct spi_buf tx_buf = {.buf = tx_buffer, .len = sizeof(tx_buffer)};
  const struct spi_buf_set tx = {.buffers = &tx_buf, .count = 1};

  k_mutex_lock(&spi_lock, K_FOREVER);
  int err = spi_write(spi_ad8403, &spi_ad8403_cfg, &tx);
  k_mutex_unlock(&spi_lock);

  if (err) {
    LOG_ERR("SPI write error: %d", err);
    return err;
  }
  return 0;
}

/* ===== LED control ===== */
static void turn_on_led(int led_index) {
  if (led_index >= 0 && led_index < NUM_LEDS) {
    brightness_target_led = led_index;
  }
  for (int i = 0; i < NUM_LEDS; i++) {
    int level = (led_index >= 0 && i == led_index) ? 0 : 1; // led_index<0
    gpio_pin_set(leds[i].port, leds[i].pin, level);
  }
}

/* ===== Brightness ===== */
static struct k_work brightness_work;
static struct k_work_delayable brightness_preview_off_work;

static void brightness_preview_off_handler(struct k_work *work) {
  ARG_UNUSED(work);
  if (!atomic_get(&g_streaming) && !atomic_get(&g_ch7only) && !chase_running) {
    turn_on_led(-1);
  }
}

static void brightness_work_handler(struct k_work *work) {
  ARG_UNUSED(work);

  if (chase_running) {
    LOG_DBG("Brightness ignored: chase running");
    return;
  }

  /* In CH7-only mode, 'current LED' is the meaning of brightness. */
  if (atomic_get(&g_ch7only) && current_led < 0) {
    LOG_DBG("Brightness ignored: CH7-only in DARK phase");
    return;
  }

  int target_led = (current_led >= 0 && current_led < NUM_LEDS)
                       ? current_led
                       : brightness_target_led;
  if (target_led < 0 || target_led >= NUM_LEDS) {
    target_led = 0;
  }

  if (increase_brightness) {
    current_brightness[target_led] =
        (current_brightness[target_led] + 1) % BRIGHTNESS_STEPS;
  } else {
    current_brightness[target_led] =
        (current_brightness[target_led] - 1 + BRIGHTNESS_STEPS) %
        BRIGHTNESS_STEPS;
  }

  int step = current_brightness[target_led];
  int val = led_brightness_levels[target_led][step];
  int err = set_pot(target_led, val);
  if (err) {
    LOG_ERR("set_pot LED%d err=%d", target_led + 1, err);
  }

  LOG_DBG("Brightness: LED%d step=%d val=%d (stream=%d ch7=%d chase=%d)",
          target_led + 1, step, val, (int)atomic_get(&g_streaming),
          (int)atomic_get(&g_ch7only), chase_running ? 1 : 0);

  /* Idle preview: briefly light the target LED so the change is visible */
  if (!atomic_get(&g_streaming) && !atomic_get(&g_ch7only) && !chase_running) {
    turn_on_led(target_led);
    (void)k_work_reschedule(&brightness_preview_off_work,
                            K_MSEC(BRIGHTNESS_PREVIEW_MS));
  }
}

/* ===== Button ===== */
static int drdy_irq_enable(bool en) {
  return gpio_pin_interrupt_configure(
      gpio1, ADS_PIN_DRDY, en ? GPIO_INT_EDGE_FALLING : GPIO_INT_DISABLE);
}

static void handle_btn4_action(void) {
  bool going_active = !atomic_get(&g_streaming);

  if (going_active) {
    /* BTN4 mode: LED chase streaming */
    atomic_set(&g_ch7only, 0);
    drdy_div = 0;
    chase_pos = 0;
    chase_running = true;
    current_led = chase_seq[chase_pos];
    turn_on_led_isr(current_led);

    k_msgq_purge(&tx_q);
    k_work_submit(&stream_on_work);
    LOG_DBG("STREAM ON");
  } else {
    chase_running = false;
    current_led = -1;
    turn_on_led_isr(current_led);
    ppk_gpio_set(PPK_PIN_LED_STEP_PULSE, 0);

    k_msgq_purge(&tx_q);
    k_work_submit(&stream_off_work);
    atomic_set(&g_ch7only, 0);
    LOG_DBG("STREAM OFF");
  }
}

static void handle_btn1_action(void) {
  if (chase_running) {
    return;
  }

  if (!atomic_get(&g_ch7only) && !atomic_get(&g_streaming)) {
    ch7_seq_pos = 0;
    atomic_set(&g_ch7only, 1);

    current_led = ch7_led_seq[ch7_seq_pos];
    turn_on_led(current_led);
    ppk_gpio_toggle(PPK_PIN_LED_STEP_PULSE);
    k_msgq_purge(&tx_q);
    k_work_submit(&stream_on_work);
    LOG_DBG("CH7-only START (LED1)");
  } else if (atomic_get(&g_ch7only)) {
    ch7_seq_pos++;
    if (ch7_seq_pos <= 4) {
      current_led = ch7_led_seq[ch7_seq_pos];
      turn_on_led(current_led);
      ppk_gpio_toggle(PPK_PIN_LED_STEP_PULSE);
      atomic_set(&g_need_sync, 1);
      LOG_DBG("CH7-only LED step -> %d (SYNC triggered)", current_led);
    } else {
      current_led = -1;
      turn_on_led(current_led);
      ppk_gpio_set(PPK_PIN_LED_STEP_PULSE, 0);

      k_msgq_purge(&tx_q);
      k_work_submit(&stream_off_work);
      atomic_set(&g_ch7only, 0);
      LOG_DBG("CH7-only STOP");
    }
  }
}

static void remote_btn1_work_handler(struct k_work *work) {
  ARG_UNUSED(work);
  handle_btn1_action();
}

static void remote_btn4_work_handler(struct k_work *work) {
  ARG_UNUSED(work);
  handle_btn4_action();
}

static void button_pressed(const struct device *dev, struct gpio_callback *cb,
                           uint32_t pins) {
  uint32_t now = k_uptime_get_32();
  if (now - last_press_time < DEBOUNCE_TIME_MS)
    return;
  last_press_time = now;

  if (pins & BIT(buttons[3].spec.pin)) {
    handle_btn4_action();
    return;
  }

  /* —— CH7-only —— */
  if (pins & BIT(buttons[0].spec.pin)) {
    handle_btn1_action();
    return;
  }

  bool bright_plus = (pins & BIT(buttons[1].spec.pin)) != 0;
  bool bright_minus = (pins & BIT(buttons[2].spec.pin)) != 0;
  if (bright_plus || bright_minus) {
    if (chase_running) {
      LOG_DBG("Brightness key ignored: chase running");
      return;
    }

    if (atomic_get(&g_ch7only) || !atomic_get(&g_streaming)) {
      increase_brightness = bright_plus;
      k_work_submit(&brightness_work);
    } else {
      LOG_DBG("Brightness key ignored: streaming mode");
    }
  }
}

static int ads_start_streaming(void) {
  if (!atomic_cas(&g_streaming, 0, 1))
    return 0;

  ppk_gpio_set(PPK_PIN_STREAMING_EN, 1);
  ppk_gpio_set(PPK_PIN_TX_ACTIVE, 1);

  drdy_irq_enable(false);
  int err = ads_cmd(CMD_RDATAC);
  if (!err) {
    udelay(10);
    err = ads_cmd(CMD_START);
  }
  drdy_irq_enable(true);

  if (err) {
    atomic_set(&g_streaming, 0);
    ppk_gpio_set(PPK_PIN_STREAMING_EN, 0);
    ppk_gpio_set(PPK_PIN_TX_ACTIVE, 0);
    ppk_gpio_set(PPK_PIN_LED_STEP_PULSE, 0);
    (void)ads_cmd(CMD_SDATAC);
    udelay(10);
    (void)ads_cmd(CMD_STOP);
    return err;
  }
  return 0;
}

static int ads_stop_streaming(void) {
  if (!atomic_cas(&g_streaming, 1, 0))
    return 0;

  ppk_gpio_set(PPK_PIN_STREAMING_EN, 0);
  ppk_gpio_set(PPK_PIN_TX_ACTIVE, 0);
  ppk_gpio_set(PPK_PIN_LED_STEP_PULSE, 0);

  drdy_irq_enable(false);
  (void)ads_cmd(CMD_SDATAC);
  udelay(10);
  (void)ads_cmd(CMD_STOP);
  drdy_irq_enable(true);
  return 0;
}

static void stream_on_work_handler(struct k_work *work) {
  int e = ads_start_streaming();
  if (e) {
    LOG_ERR("start=%d", e);
  } else {
    atomic_set(&g_need_sync, 1);

    /* Log LED timing parameters for verification */
    LOG_DBG("LED Chase: 5 phases, 4 DRDY/phase, 1.0ms/phase → 200Hz per LED");
  }
}

static void stream_off_work_handler(struct k_work *work) {
  int e = ads_stop_streaming();
  if (e)
    LOG_ERR("stop=%d", e);
}

/* ===== Configuration ===== */
static int config_led_system(void) {
  int err;

  k_mutex_init(&spi_lock);

  ppk_gpio_init();

  k_work_init(&brightness_work, brightness_work_handler);
  k_work_init_delayable(&brightness_preview_off_work,
                        brightness_preview_off_handler);
  k_work_init(&stream_on_work, stream_on_work_handler);
  k_work_init(&stream_off_work, stream_off_work_handler);
  k_work_init(&remote_btn1_work, remote_btn1_work_handler);
  k_work_init(&remote_btn4_work, remote_btn4_work_handler);

  spi_init();
  shdn_init();
  set_shdn(true);

  if (!device_is_ready(spi_ad8403)) {
    LOG_ERR("SPI device not ready");
  }

  for (int i = 0; i < NUM_LEDS; i++) {
    if (!device_is_ready(leds[i].port)) {
      LOG_ERR("LED %d device not ready", i);
    }
    gpio_pin_configure_dt(&leds[i], GPIO_OUTPUT_INACTIVE);
  }

  for (int i = 0; i < NUM_BUTTONS; i++) {
    if (!device_is_ready(buttons[i].spec.port)) {
      LOG_ERR("Error: button %d device %s is not ready", i,
              buttons[i].spec.port->name);
    }
    err = gpio_pin_configure_dt(&buttons[i].spec, GPIO_INPUT);
    if (err != 0) {
      LOG_ERR("Error %d: failed to configure button %d", err, i);
      return err;
    }
    err = gpio_pin_interrupt_configure_dt(&buttons[i].spec,
                                          GPIO_INT_EDGE_TO_ACTIVE);
    if (err != 0) {
      LOG_ERR("Error %d: failed to configure interrupt on button %d", err, i);
      return err;
    }
    gpio_init_callback(&buttons[i].callback, button_pressed,
                       BIT(buttons[i].spec.pin));
    gpio_add_callback(buttons[i].spec.port, &buttons[i].callback);
  }

  current_led = -1;
  turn_on_led(current_led);

  LOG_DBG("System initialization completed");
  return 0;
}

int main(void) {
  int err;

  config_led_system();

  /* SPI controller */
  spi_dev = DEVICE_DT_GET(MY_SPI_MASTER);
  if (!device_is_ready(spi_dev)) {
    LOG_ERR("SPI master not ready");
    return 0;
  }
  struct gpio_dt_spec spim_cs_gpio = MY_SPI_MASTER_CS_DT_SPEC;
  if (!device_is_ready(spim_cs_gpio.port)) {
    LOG_ERR("SPI CS gpio not ready");
    return 0;
  }

  /* GPIO */
  gpio1 = DEVICE_DT_GET(ADS_GPIO_PORT1_NODE);
  if (!device_is_ready(gpio1)) {
    LOG_ERR("gpio1 not ready");
    return 0;
  }
  gpio_pin_configure(gpio1, ADS_PIN_PWRS, GPIO_OUTPUT_INACTIVE);
  gpio_pin_configure(gpio1, ADS_PIN_START, GPIO_OUTPUT_INACTIVE);

  /* DRDY */
  gpio_pin_configure(gpio1, ADS_PIN_DRDY, GPIO_INPUT | GPIO_PULL_UP);
  err =
      gpio_pin_interrupt_configure(gpio1, ADS_PIN_DRDY, GPIO_INT_EDGE_FALLING);
  if (err) {
    LOG_ERR("DRDY irq cfg=%d", err);
    return 0;
  }
  k_sem_init(&drdy_sem, 0, K_SEM_MAX_LIMIT);
  gpio_init_callback(&drdy_cb, drdy_isr, BIT(ADS_PIN_DRDY));
  gpio_add_callback(gpio1, &drdy_cb);

#if STREAM_TRANSPORT_BLE
  if (ble_start() != 0) {
    LOG_ERR("BLE start failed");
    return 0;
  }
  LOG_DBG("ADS1298 RDATAC @ 4 kSPS — streaming 4 channels over BLE NUS");
#else
  uart_dev = DEVICE_DT_GET(DT_NODELABEL(uart0));
  if (!device_is_ready(uart_dev)) {
    LOG_ERR("uart0 not ready");
    return 0;
  }
  LOG_DBG("ADS1298 RDATAC @ 4 kSPS — streaming 4 channels over UART");
#endif

  /* 1) Reset */
  err = ads_reset_sequence();
  if (err) {
    LOG_ERR("reset=%d", err);
    return 0;
  }

  /* 2) Read ID */
  uint8_t id = 0;
  err = ads_read_id(&id);
  if (err) {
    LOG_ERR("id=%d", err);
    return 0;
  }
  LOG_INF("ADS129x ID=0x%02X", id);

  /* 3) Global config */
  err = ads_basic_global_config();
  if (err) {
    LOG_ERR("cfg=%d", err);
    return 0;
  }

  err = ads_config_ch();
  if (err) {
    LOG_ERR("chcfg=%d", err);
    return 0;
  }

  (void)ads_cmd(CMD_STOP);
  LOG_DBG("Press BTN4 to start");

  /* 4) start */
  k_thread_create(&ads_tid, ads_stack, K_THREAD_STACK_SIZEOF(ads_stack),
                  ads_capture_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(0), 0,
                  K_NO_WAIT);
  k_thread_name_set(&ads_tid, "ads_cap");

#if STREAM_TRANSPORT_BLE
  /* BLE */
  k_thread_create(&ble_tid, ble_stack, K_THREAD_STACK_SIZEOF(ble_stack),
                  ble_tx_thread, NULL, NULL, NULL, K_PRIO_PREEMPT(2), 0,
                  K_NO_WAIT);
  k_thread_name_set(&ble_tid, "ble_tx");
#else
  /* UART */
  k_thread_create(&uart_tid, uart_stack, K_THREAD_STACK_SIZEOF(uart_stack),
                  uart_tx_thread, (void *)uart_dev, NULL, NULL,
                  K_PRIO_PREEMPT(2), 0, K_NO_WAIT);
  k_thread_name_set(&uart_tid, "uart_tx");
#endif

  for (;;) {
    k_sleep(K_SECONDS(1));
  }
}
