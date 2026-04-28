/*
 * BLE Central Connection Verifier for nRF5340DK
 * - BTN1: start scan/connect (LED1 blinking while scanning)
 * - On connected + NUS discovered/subscribed: LED2 ON, LED1 OFF
 * - BTN2: disconnect (or stop scan if scanning), LED2 OFF
 * - No data forwarding. Only logs + parameter/state verification.
 */

#include <errno.h>
#include <string.h>

#include <zephyr/device.h>
#include <zephyr/devicetree.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include <zephyr/drivers/gpio.h>
#include <zephyr/drivers/uart.h>

#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>
#include <zephyr/bluetooth/hci.h>

#include <bluetooth/gatt_dm.h>
#include <bluetooth/scan.h>
#include <bluetooth/services/nus_client.h>

#include <zephyr/logging/log.h>
LOG_MODULE_REGISTER(ble_verify, LOG_LEVEL_INF);

/* ===================== Target ===================== */
#define TARGET_NAME "ADS1298_Streamer"

/* ===================== Link Requests ===================== */
/* Connection Interval: Unit = 1.25ms (Range: 6-3200, i.e., 7.5ms - 4000ms)
 * Common test values:
 *   6  = 7.5ms   (minimum, highest throughput)
 *   7  = 8.75ms  (current, EMI mitigation)
 *   12 = 15ms
 *   24 = 30ms
 *   40 = 50ms
 *   80 = 100ms
 */
#define CONN_INTERVAL_MIN 7 /* 8.75ms - FIXED for EMI mitigation */
#define CONN_INTERVAL_MAX 7 /* 8.75ms - non-integer of 2.5ms LED cycle */

/* Connection Latency: Number of connection events slave can skip (Range: 0-499)
 * Test values:
 *   0 = No latency (best for high throughput, current setting)
 *   1-4 = Allow skipping 1-4 events (saves power but increases latency)
 */
#define CONN_LATENCY 0

/* Supervision Timeout: Unit = 10ms (Range: 10-3200, i.e., 100ms - 32s)
 * Must satisfy: timeout > (1 + latency) * interval * 2
 */
#define CONN_TIMEOUT 400 /* 4000ms = 4s */

/* PHY (Physical Layer) Preferences
 * Options:
 *   BT_GAP_LE_PHY_1M    = 1Mbps (most compatible, lower power)
 *   BT_GAP_LE_PHY_2M    = 2Mbps (higher throughput, current setting)
 *   BT_GAP_LE_PHY_CODED = Long Range (lower speed, extended range)
 */
#define PREFERRED_TX_PHY BT_GAP_LE_PHY_2M
#define PREFERRED_RX_PHY BT_GAP_LE_PHY_2M

/* Data Length Extension (DLE) */
#define DLE_MAX_LEN 251
#define DLE_MAX_TIME 2120

/* ===================== Buttons/LEDs (1~4) ===================== */
static const struct gpio_dt_spec led1 = GPIO_DT_SPEC_GET(DT_ALIAS(led0), gpios);
static const struct gpio_dt_spec led2 = GPIO_DT_SPEC_GET(DT_ALIAS(led1), gpios);

static const struct gpio_dt_spec btn1 = GPIO_DT_SPEC_GET(DT_ALIAS(sw0), gpios);
static const struct gpio_dt_spec btn2 = GPIO_DT_SPEC_GET(DT_ALIAS(sw1), gpios);
static const struct gpio_dt_spec btn3 = GPIO_DT_SPEC_GET(DT_ALIAS(sw2), gpios);
static const struct gpio_dt_spec btn4 = GPIO_DT_SPEC_GET(DT_ALIAS(sw3), gpios);

static struct gpio_callback btn1_cb;
static struct gpio_callback btn2_cb;
static struct gpio_callback btn3_cb;
static struct gpio_callback btn4_cb;

#define BTN_DEBOUNCE_MS 200
static uint32_t g_btn_last_ms;

/* LED blink timer for scanning indication */
static struct k_timer led_blink_timer;
static bool led_blink_state;

/* ===================== UART Device ===================== */
static const struct device *uart_dev;

/* ===================== BLE Objects ===================== */
static struct k_work scan_work;
static struct k_work disconnect_work;
static struct k_work btn3_work;
static struct k_work btn4_work;

static struct bt_conn *default_conn;
static struct bt_nus_client nus_client;

/* ===================== State ===================== */
typedef enum {
  ST_IDLE = 0,
  ST_SCANNING,
  ST_CONNECTING,
  ST_CONNECTED, /* ACL connected */
  ST_READY      /* NUS discovered + subscribed */
} app_state_t;

static atomic_t g_state = ATOMIC_INIT(ST_IDLE);
static atomic_t g_connect_enabled = ATOMIC_INIT(0);

/* ===================== Stats/Telemetry ===================== */
static atomic_t g_rx_notif_cnt = ATOMIC_INIT(0);
static atomic_t g_rx_bytes = ATOMIC_INIT(0);

static uint16_t g_mtu = 23;
static uint16_t g_ci = 0, g_latency = 0, g_timeout = 0;
static uint8_t g_tx_phy = 0, g_rx_phy = 0;
static uint16_t g_dle_tx_len = 0, g_dle_rx_len = 0;
static uint16_t g_dle_tx_time = 0, g_dle_rx_time = 0;

/* Periodic status monitor */
static struct k_timer status_timer;

/* ===================== Helpers ===================== */
static const char *phy2str(uint8_t phy) {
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

static void led_blink_timer_handler(struct k_timer *timer) {
  ARG_UNUSED(timer);

  if (!device_is_ready(led1.port)) {
    return;
  }
  led_blink_state = !led_blink_state;
  gpio_pin_set_dt(&led1, led_blink_state);
}

static void set_led_scanning(bool en) {
  if (!device_is_ready(led1.port))
    return;
  if (en) {
    led_blink_state = false;
    gpio_pin_set_dt(&led1, 0);
    k_timer_start(&led_blink_timer, K_MSEC(250), K_MSEC(250));
  } else {
    k_timer_stop(&led_blink_timer);
    gpio_pin_set_dt(&led1, 0);
  }
}

static void set_led_connected(bool en) {
  if (!device_is_ready(led2.port))
    return;
  gpio_pin_set_dt(&led2, en ? 1 : 0);
}

/* ===================== NUS Client Callbacks ===================== */
static uint8_t ble_data_received(struct bt_nus_client *nus, const uint8_t *data,
                                 uint16_t len) {
  ARG_UNUSED(nus);

  atomic_inc(&g_rx_notif_cnt);
  atomic_add(&g_rx_bytes, len);

  /* Forward BLE data to UART for host */
  if (uart_dev && device_is_ready(uart_dev) && data && len > 0) {
    /* Send data directly via UART polling mode */
    for (uint16_t i = 0; i < len; i++) {
      uart_poll_out(uart_dev, data[i]);
    }
  }

  /* Log every 200 notifications */
  if ((atomic_get(&g_rx_notif_cnt) % 200) == 0) {
    LOG_INF("NUS RX: notif=%u bytes=%u (forwarded to UART)",
            (uint32_t)atomic_get(&g_rx_notif_cnt),
            (uint32_t)atomic_get(&g_rx_bytes));
  }

  return BT_GATT_ITER_CONTINUE;
}

static void ble_data_sent(struct bt_nus_client *nus, uint8_t err,
                          const uint8_t *const data, uint16_t len) {
  ARG_UNUSED(nus);
  ARG_UNUSED(data);
  ARG_UNUSED(len);

  if (err) {
    LOG_WRN("NUS sent cb err=0x%02x", err);
  }
}

/* ===================== MTU Exchange ===================== */
static void exchange_func(struct bt_conn *conn, uint8_t err,
                          struct bt_gatt_exchange_params *params) {
  ARG_UNUSED(conn);
  ARG_UNUSED(params);

  if (!err) {
    uint16_t mtu = bt_gatt_get_mtu(conn);
    g_mtu = mtu;
    LOG_INF("MTU exchange done, mtu=%u (payload_max=%u)", mtu,
            (mtu > 3) ? (mtu - 3) : 20);
  } else {
    LOG_WRN("MTU exchange failed (err %u)", err);
  }
}

static void att_mtu_updated(struct bt_conn *conn, uint16_t tx, uint16_t rx) {
  ARG_UNUSED(conn);
  g_mtu = rx;
  LOG_INF("ATT MTU updated: tx=%u rx=%u (payload_max=%u)", tx, rx,
          (rx > 3) ? (rx - 3) : 20);
}

static struct bt_gatt_cb gatt_cbs = {
    .att_mtu_updated = att_mtu_updated,
};

/* ===================== Link Optimizations (Requests) ===================== */
static void request_link_optimizations(struct bt_conn *conn) {
  /* 1) Request short connection interval */
  struct bt_le_conn_param p = {
      .interval_min = CONN_INTERVAL_MIN,
      .interval_max = CONN_INTERVAL_MAX,
      .latency = CONN_LATENCY,
      .timeout = CONN_TIMEOUT,
  };
  int err = bt_conn_le_param_update(conn, &p);
  if (err) {
    LOG_WRN("bt_conn_le_param_update err=%d", err);
  } else {
    LOG_INF("Requested conn interval %u-%u (%.2f-%.2f ms)", CONN_INTERVAL_MIN,
            CONN_INTERVAL_MAX, CONN_INTERVAL_MIN * 1.25,
            CONN_INTERVAL_MAX * 1.25);
  }

  /* 2) Request PHY */
  struct bt_conn_le_phy_param phy = {
      .options = 0,
      .pref_tx_phy = PREFERRED_TX_PHY,
      .pref_rx_phy = PREFERRED_RX_PHY,
  };
  err = bt_conn_le_phy_update(conn, &phy);
  if (err) {
    LOG_WRN("bt_conn_le_phy_update err=%d", err);
  } else {
    LOG_INF("Requested PHY: TX=%s RX=%s", phy2str(PREFERRED_TX_PHY),
            phy2str(PREFERRED_RX_PHY));
  }

  /* 3) Request DLE */
  struct bt_conn_le_data_len_param dle = {
      .tx_max_len = DLE_MAX_LEN,
      .tx_max_time = DLE_MAX_TIME,
  };
  err = bt_conn_le_data_len_update(conn, &dle);
  if (err) {
    LOG_WRN("bt_conn_le_data_len_update err=%d", err);
  } else {
    LOG_INF("Requested DLE len=%u time=%u", DLE_MAX_LEN, DLE_MAX_TIME);
  }
}

/* ===================== GATT Discovery ===================== */
/* NUS Service UUID: 6E400001-B5A3-F393-E0A9-E50E24DCCA9E */
#define BT_UUID_NUS_VAL                                                        \
  BT_UUID_128_ENCODE(0x6e400001, 0xb5a3, 0xf393, 0xe0a9, 0xe50e24dcca9e)
#define BT_UUID_NUS_SERVICE BT_UUID_DECLARE_128(BT_UUID_NUS_VAL)

static void discovery_complete(struct bt_gatt_dm *dm, void *context) {
  struct bt_nus_client *nus = context;

  LOG_INF("GATT discovery completed (NUS found)");
  bt_nus_handles_assign(dm, nus);

  int err = bt_nus_subscribe_receive(nus);
  if (err) {
    LOG_ERR("bt_nus_subscribe_receive failed (err %d)", err);
  } else {
    LOG_INF("NUS notifications subscribed (READY)");
    atomic_set(&g_state, ST_READY);

    /* READY: LED1 OFF, LED2 ON */
    set_led_scanning(false);
    set_led_connected(true);
  }

  bt_gatt_dm_data_release(dm);
}

static void discovery_service_not_found(struct bt_conn *conn, void *context) {
  ARG_UNUSED(conn);
  ARG_UNUSED(context);
  LOG_ERR("NUS service not found!");
}

static void discovery_error(struct bt_conn *conn, int err, void *context) {
  ARG_UNUSED(conn);
  ARG_UNUSED(context);
  LOG_WRN("Discovery error: %d", err);
}

static struct bt_gatt_dm_cb discovery_cb = {
    .completed = discovery_complete,
    .service_not_found = discovery_service_not_found,
    .error_found = discovery_error,
};

static void gatt_discover(struct bt_conn *conn) {
  if (conn != default_conn) {
    return;
  }

  int err =
      bt_gatt_dm_start(conn, BT_UUID_NUS_SERVICE, &discovery_cb, &nus_client);
  if (err) {
    LOG_ERR("bt_gatt_dm_start failed (err %d)", err);
  } else {
    LOG_INF("Starting GATT discovery (NUS)...");
  }
}

/* ===================== Connection Callbacks ===================== */
static void connected(struct bt_conn *conn, uint8_t conn_err) {
  char addr[BT_ADDR_LE_STR_LEN];
  bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));

  if (conn_err) {
    LOG_WRN("Failed to connect %s (0x%02x)", addr, conn_err);
    if (default_conn == conn) {
      bt_conn_unref(default_conn);
      default_conn = NULL;
      atomic_set(&g_state, ST_IDLE);
      set_led_scanning(false);
      set_led_connected(false);
      if (atomic_get(&g_connect_enabled)) {
        (void)k_work_submit(&scan_work);
      }
    }
    return;
  }

  LOG_INF("Connected: %s", addr);
  default_conn = bt_conn_ref(conn);
  atomic_set(&g_state, ST_CONNECTED);

  /* stop scanning indication */
  set_led_scanning(false);

  /* MTU exchange */
  static struct bt_gatt_exchange_params exchange_params;
  exchange_params.func = exchange_func;
  int err = bt_gatt_exchange_mtu(conn, &exchange_params);
  if (err) {
    LOG_WRN("bt_gatt_exchange_mtu err=%d", err);
  } else {
    LOG_INF("MTU exchange requested");
  }

  /* request interval/PHY/DLE */
  request_link_optimizations(conn);

  /* discover NUS + subscribe (used as “full validation”) */
  gatt_discover(conn);
}

static void disconnected(struct bt_conn *conn, uint8_t reason) {
  char addr[BT_ADDR_LE_STR_LEN];
  bt_addr_le_to_str(bt_conn_get_dst(conn), addr, sizeof(addr));
  LOG_INF("Disconnected: %s (reason 0x%02x)", addr, reason);

  if (default_conn && conn == default_conn) {
    bt_conn_unref(default_conn);
    default_conn = NULL;
  }

  /* reset LEDs/state */
  atomic_set(&g_state, ST_IDLE);
  set_led_connected(false);
  set_led_scanning(false);

  /* reset stats */
  atomic_set(&g_rx_notif_cnt, 0);
  atomic_set(&g_rx_bytes, 0);

  /* restart scan if enabled */
  if (atomic_get(&g_connect_enabled)) {
    (void)k_work_submit(&scan_work);
  } else {
    LOG_INF("Disconnected; connect not enabled. Waiting for BTN1.");
  }
}

static void le_param_updated(struct bt_conn *conn, uint16_t interval,
                             uint16_t latency, uint16_t timeout) {
  ARG_UNUSED(conn);
  g_ci = interval;
  g_latency = latency;
  g_timeout = timeout;

  /* interval unit=1.25ms, timeout unit=10ms */
  uint32_t interval_x10 = (interval * 125) / 10; /* x0.1ms */
  LOG_INF(
      "Conn params updated: interval=%u ( %u.%u ms ) latency=%u timeout=%u ms",
      interval, interval_x10 / 10, interval_x10 % 10, latency, timeout * 10);
}

static void le_phy_updated(struct bt_conn *conn,
                           struct bt_conn_le_phy_info *info) {
  ARG_UNUSED(conn);
  g_tx_phy = info->tx_phy;
  g_rx_phy = info->rx_phy;
  LOG_INF("PHY updated: tx=%s rx=%s", phy2str(info->tx_phy),
          phy2str(info->rx_phy));
}

static void le_data_len_updated(struct bt_conn *conn,
                                struct bt_conn_le_data_len_info *info) {
  ARG_UNUSED(conn);
  g_dle_tx_len = info->tx_max_len;
  g_dle_rx_len = info->rx_max_len;
  g_dle_tx_time = info->tx_max_time;
  g_dle_rx_time = info->rx_max_time;

  LOG_INF("DLE updated: tx_len=%u rx_len=%u tx_time=%u rx_time=%u",
          info->tx_max_len, info->rx_max_len, info->tx_max_time,
          info->rx_max_time);
}

BT_CONN_CB_DEFINE(conn_callbacks) = {
    .connected = connected,
    .disconnected = disconnected,
    .le_param_updated = le_param_updated,
    .le_phy_updated = le_phy_updated,
    .le_data_len_updated = le_data_len_updated,
};

/* ===================== Scan Module ===================== */
static void scan_filter_match(struct bt_scan_device_info *device_info,
                              struct bt_scan_filter_match *filter_match,
                              bool connectable) {
  ARG_UNUSED(filter_match);

  char addr[BT_ADDR_LE_STR_LEN];
  bt_addr_le_to_str(device_info->recv_info->addr, addr, sizeof(addr));

  LOG_INF("Found %s at %s (connectable=%d)", TARGET_NAME, addr, connectable);
}

static void scan_connecting_error(struct bt_scan_device_info *device_info) {
  ARG_UNUSED(device_info);
  LOG_WRN("Connecting failed");
}

static void scan_connecting(struct bt_scan_device_info *device_info,
                            struct bt_conn *conn) {
  ARG_UNUSED(device_info);
  if (!default_conn) {
    default_conn = bt_conn_ref(conn);
  }
  atomic_set(&g_state, ST_CONNECTING);
  LOG_INF("Connecting (scan module)...");
}

BT_SCAN_CB_INIT(scan_cb, scan_filter_match, NULL, scan_connecting_error,
                scan_connecting);

static int scan_start(void) {
  if (!atomic_get(&g_connect_enabled)) {
    LOG_INF("Scan requested but connect not enabled (press BTN1 first)");
    return 0;
  }

  if (atomic_get(&g_state) == ST_CONNECTED ||
      atomic_get(&g_state) == ST_READY ||
      atomic_get(&g_state) == ST_CONNECTING) {
    LOG_INF("Scan ignored (state=%d)", (int)atomic_get(&g_state));
    return 0;
  }

  int err;
  uint8_t filter_mode = 0;

  (void)bt_scan_filter_remove_all();

  /* Filter by NUS UUID */
  err = bt_scan_filter_add(BT_SCAN_FILTER_TYPE_UUID, BT_UUID_NUS_SERVICE);
  if (err) {
    LOG_ERR("UUID filter add failed (err %d)", err);
    return err;
  }
  filter_mode |= BT_SCAN_UUID_FILTER;

  /* Filter by device name */
  err = bt_scan_filter_add(BT_SCAN_FILTER_TYPE_NAME, TARGET_NAME);
  if (err) {
    LOG_ERR("NAME filter add failed (err %d)", err);
    return err;
  }
  filter_mode |= BT_SCAN_NAME_FILTER;

  err = bt_scan_filter_enable(filter_mode, false);
  if (err) {
    LOG_ERR("Filter enable failed (err %d)", err);
    return err;
  }

  err = bt_scan_start(BT_SCAN_TYPE_SCAN_ACTIVE);
  if (err) {
    LOG_ERR("Scan start failed (err %d)", err);
    return err;
  }

  atomic_set(&g_state, ST_SCANNING);

  set_led_connected(false);
  set_led_scanning(true);

  LOG_INF("Scanning for %s (UUID + NAME filter)... LED1 blinking", TARGET_NAME);
  return 0;
}

static void scan_work_handler(struct k_work *item) {
  ARG_UNUSED(item);
  (void)scan_start();
}

static void scan_init(void) {
  struct bt_scan_init_param scan_init = {
      .connect_if_match = true,
  };

  bt_scan_init(&scan_init);
  bt_scan_cb_register(&scan_cb);

  k_work_init(&scan_work, scan_work_handler);

  LOG_INF("Scan module initialized");
}

/* ===================== NUS Client Init ===================== */
static int nus_client_init(void) {
  struct bt_nus_client_init_param init = {.cb = {
                                              .received = ble_data_received,
                                              .sent = ble_data_sent,
                                          }};

  int err = bt_nus_client_init(&nus_client, &init);
  if (err) {
    LOG_ERR("NUS client init failed (err %d)", err);
    return err;
  }

  LOG_INF("NUS client initialized");
  return 0;
}

/* ===================== Disconnect Work ===================== */
static void disconnect_work_handler(struct k_work *item) {
  ARG_UNUSED(item);

  app_state_t st = (app_state_t)atomic_get(&g_state);

  if (st == ST_SCANNING) {
    (void)bt_scan_stop();
    atomic_set(&g_state, ST_IDLE);
    set_led_scanning(false);
    set_led_connected(false);
    LOG_INF("BTN2 -> stop scan, back to IDLE");
    return;
  }

  if (!default_conn) {
    set_led_connected(false);
    set_led_scanning(false);
    LOG_INF("BTN2 -> no connection");
    return;
  }

  int err = bt_conn_disconnect(default_conn, BT_HCI_ERR_REMOTE_USER_TERM_CONN);
  if (err) {
    LOG_WRN("bt_conn_disconnect err=%d", err);
  } else {
    LOG_INF("BTN2 -> disconnect requested");
  }
}

static void btn3_work_handler(struct k_work *item) {
  ARG_UNUSED(item);
  if (atomic_get(&g_state) == ST_READY) {
    uint8_t data[1] = {0x01};
    int err = bt_nus_client_send(&nus_client, data, sizeof(data));
    if (err) {
      LOG_WRN("Failed to send BTN3 command over NUS (err %d)", err);
    } else {
      LOG_INF("BTN3 -> Sent 0x01 (Acq Node BTN1 Phase)");
    }
  } else {
    LOG_INF("BTN3 ignored (not in ST_READY)");
  }
}

static void btn4_work_handler(struct k_work *item) {
  ARG_UNUSED(item);
  if (atomic_get(&g_state) == ST_READY) {
    uint8_t data[1] = {0x04};
    int err = bt_nus_client_send(&nus_client, data, sizeof(data));
    if (err) {
      LOG_WRN("Failed to send BTN4 command over NUS (err %d)", err);
    } else {
      LOG_INF("BTN4 -> Sent 0x04 (Acq Node BTN4 Stream)");
    }
  } else {
    LOG_INF("BTN4 ignored (not in ST_READY)");
  }
}

/* ===================== Buttons ===================== */
static void btn1_pressed_isr(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins) {
  ARG_UNUSED(dev);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);

  uint32_t now = k_uptime_get_32();
  if (now - g_btn_last_ms < BTN_DEBOUNCE_MS)
    return;
  g_btn_last_ms = now;

  /* First press enables scan/connect */
  if (atomic_cas(&g_connect_enabled, 0, 1)) {
    LOG_INF("BTN1 -> enable scan/connect");
  } else {
    LOG_INF("BTN1 -> start scan/connect");
  }

  (void)k_work_submit(&scan_work);
}

static void btn2_pressed_isr(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins) {
  ARG_UNUSED(dev);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);

  uint32_t now = k_uptime_get_32();
  if (now - g_btn_last_ms < BTN_DEBOUNCE_MS)
    return;
  g_btn_last_ms = now;

  (void)k_work_submit(&disconnect_work);
}

static void btn3_pressed_isr(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins) {
  ARG_UNUSED(dev);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);

  uint32_t now = k_uptime_get_32();
  if (now - g_btn_last_ms < BTN_DEBOUNCE_MS)
    return;
  g_btn_last_ms = now;

  (void)k_work_submit(&btn3_work);
}

static void btn4_pressed_isr(const struct device *dev, struct gpio_callback *cb,
                             uint32_t pins) {
  ARG_UNUSED(dev);
  ARG_UNUSED(cb);
  ARG_UNUSED(pins);

  uint32_t now = k_uptime_get_32();
  if (now - g_btn_last_ms < BTN_DEBOUNCE_MS)
    return;
  g_btn_last_ms = now;

  (void)k_work_submit(&btn4_work);
}

static void button_init(void) {
  if (!device_is_ready(btn1.port) || !device_is_ready(btn2.port) ||
      !device_is_ready(btn3.port) || !device_is_ready(btn4.port)) {
    LOG_WRN("Buttons gpio not ready");
    return;
  }

  /* Use DT flags (DK usually active-low + pull-up already in DT) */
  int err = gpio_pin_configure_dt(&btn1, GPIO_INPUT);
  if (err) {
    LOG_WRN("BTN1 configure failed: %d", err);
    return;
  }
  err = gpio_pin_interrupt_configure_dt(&btn1, GPIO_INT_EDGE_TO_ACTIVE);
  if (err) {
    LOG_WRN("BTN1 interrupt cfg failed: %d", err);
    return;
  }
  gpio_init_callback(&btn1_cb, btn1_pressed_isr, BIT(btn1.pin));
  gpio_add_callback(btn1.port, &btn1_cb);

  err = gpio_pin_configure_dt(&btn2, GPIO_INPUT);
  if (err) {
    LOG_WRN("BTN2 configure failed: %d", err);
    return;
  }
  err = gpio_pin_interrupt_configure_dt(&btn2, GPIO_INT_EDGE_TO_ACTIVE);
  if (err) {
    LOG_WRN("BTN2 interrupt cfg failed: %d", err);
    return;
  }
  gpio_init_callback(&btn2_cb, btn2_pressed_isr, BIT(btn2.pin));
  gpio_add_callback(btn2.port, &btn2_cb);

  err = gpio_pin_configure_dt(&btn3, GPIO_INPUT);
  if (err) {
    LOG_WRN("BTN3 configure failed: %d", err);
    return;
  }
  err = gpio_pin_interrupt_configure_dt(&btn3, GPIO_INT_EDGE_TO_ACTIVE);
  if (err) {
    LOG_WRN("BTN3 interrupt cfg failed: %d", err);
    return;
  }
  gpio_init_callback(&btn3_cb, btn3_pressed_isr, BIT(btn3.pin));
  gpio_add_callback(btn3.port, &btn3_cb);

  err = gpio_pin_configure_dt(&btn4, GPIO_INPUT);
  if (err) {
    LOG_WRN("BTN4 configure failed: %d", err);
    return;
  }
  err = gpio_pin_interrupt_configure_dt(&btn4, GPIO_INT_EDGE_TO_ACTIVE);
  if (err) {
    LOG_WRN("BTN4 interrupt cfg failed: %d", err);
    return;
  }
  gpio_init_callback(&btn4_cb, btn4_pressed_isr, BIT(btn4.pin));
  gpio_add_callback(btn4.port, &btn4_cb);

  LOG_INF("Buttons: BTN1=start scan/connect, BTN2=disconnect/stop scan, "
          "BTN3=Acq Phase, BTN4=Acq Stream");
}

/* ===================== LEDs Init ===================== */
static void led_init(void) {
  if (device_is_ready(led1.port)) {
    gpio_pin_configure_dt(&led1, GPIO_OUTPUT_INACTIVE);
    gpio_pin_set_dt(&led1, 0);
  }
  if (device_is_ready(led2.port)) {
    gpio_pin_configure_dt(&led2, GPIO_OUTPUT_INACTIVE);
    gpio_pin_set_dt(&led2, 0);
  }

  k_timer_init(&led_blink_timer, led_blink_timer_handler, NULL);
}

/* ===================== Status Monitor ===================== */
static void status_timer_handler(struct k_timer *t) {
  ARG_UNUSED(t);

  app_state_t st = (app_state_t)atomic_get(&g_state);

  if (!default_conn) {
    if (st == ST_SCANNING) {
      LOG_INF("[STAT] SCANNING... (LED1 blinking)");
    }
    return;
  }

  struct bt_conn_info info;
  if (bt_conn_get_info(default_conn, &info) == 0 &&
      info.type == BT_CONN_TYPE_LE) {
    uint16_t ci = info.le.interval;
    uint16_t lat = info.le.latency;
    uint16_t to = info.le.timeout;

    uint32_t ci_x10 = (ci * 125) / 10;
    LOG_INF("[STAT] state=%d mtu=%u ci=%u(%u.%u ms) lat=%u to=%u ms phy=%s/%s "
            "dle(tx/rx)=%u/%u notif=%u bytes=%u",
            (int)st, g_mtu, ci, ci_x10 / 10, ci_x10 % 10, lat, to * 10,
            phy2str(g_tx_phy), phy2str(g_rx_phy), g_dle_tx_len, g_dle_rx_len,
            (uint32_t)atomic_get(&g_rx_notif_cnt),
            (uint32_t)atomic_get(&g_rx_bytes));
  } else {
    LOG_INF("[STAT] state=%d (conn info unavailable) mtu=%u", (int)st, g_mtu);
  }
}

int main(void) {
  k_work_init(&btn3_work, btn3_work_handler);
  k_work_init(&btn4_work, btn4_work_handler);

  int err;

  /* Initialize UART for host communication */
  uart_dev = DEVICE_DT_GET(DT_NODELABEL(uart0));
  if (!device_is_ready(uart_dev)) {
    LOG_ERR("UART device not ready");
    uart_dev = NULL;
  } else {
    LOG_INF("UART initialized for host forwarding");
  }

  led_init();

  k_work_init(&disconnect_work, disconnect_work_handler);

  err = bt_enable(NULL);
  if (err) {
    LOG_ERR("bt_enable failed (err %d)", err);
    return 0;
  }
  bt_gatt_cb_register(&gatt_cbs);

  LOG_INF("Bluetooth initialized (Central verifier)");

  err = nus_client_init();
  if (err) {
    return 0;
  }

  scan_init();
  button_init();

  k_timer_init(&status_timer, status_timer_handler, NULL);
  k_timer_start(&status_timer, K_SECONDS(1), K_SECONDS(1));

  LOG_INF("IDLE. Press BTN1 to start scan/connect to %s.", TARGET_NAME);
  LOG_INF("BTN2 to disconnect (or stop scan).");

  while (1) {
    k_sleep(K_SECONDS(10));
  }
}
