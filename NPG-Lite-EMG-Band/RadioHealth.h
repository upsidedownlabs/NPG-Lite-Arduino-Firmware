#pragma once
#include <stdint.h>

// Stage 2 supplies a snapshot of its saturating counters.
void radioStats(uint16_t &adc, uint16_t &motion, uint16_t &failed, uint16_t &overflow);

namespace radio {
inline void encode(uint8_t (&out)[20], int8_t tx, int8_t rssi, uint16_t interval,
                   uint16_t timeout, uint16_t mtu, uint16_t latency, uint8_t reason) {
  auto put = [&](unsigned offset, uint16_t value) {
    out[offset] = uint8_t(value);
    out[offset + 1] = uint8_t(value >> 8);
  };
  out[0] = 1;
  out[1] = BAND_STAGE;
  out[2] = uint8_t(tx);
  out[3] = uint8_t(rssi);
  put(4, interval);
  put(6, timeout);
  put(8, mtu);
  out[10] = latency < 255 ? uint8_t(latency) : 255;
  out[11] = reason;
  uint16_t adc, motion, failed, overflow;
  radioStats(adc, motion, failed, overflow);
  put(12, adc);
  put(14, motion);
  put(16, failed);
  put(18, overflow);
}
}  // namespace radio

#ifndef BAND_TX_DBM
#define BAND_TX_DBM 12
#endif
#ifndef BAND_TIMEOUT
#define BAND_TIMEOUT 300  // BLE supervision timeout request, in 10 ms units
#endif
static_assert(BAND_TX_DBM == 3 || BAND_TX_DBM == 9 || BAND_TX_DBM == 12, "Unsupported test power");
static_assert(BAND_TIMEOUT == 0 || BAND_TIMEOUT == 300, "Unsupported test timeout");
namespace radio {
constexpr auto power = BAND_TX_DBM == 12 ? ESP_PWR_LVL_P12 : (BAND_TX_DBM == 9 ? ESP_PWR_LVL_P9 : ESP_PWR_LVL_P3);
// The BLE callbacks own this single-central state.
static BLEServer *server = nullptr;
static uint16_t handle, id;
static uint8_t reason;
static bool configured;
inline void connect(BLEServer *s, uint16_t connId, uint16_t connHandle) {
  server = s;
  id = connId;
  handle = connHandle;
  configured = esp_ble_tx_power_set_enhanced(ESP_BLE_ENHANCED_PWR_TYPE_CONN, handle, power) == ESP_OK;
}
inline void disconnected(uint8_t code) { server = nullptr; reason = code; }
#if defined(CONFIG_BLUEDROID_ENABLED)
static esp_bd_addr_t address{};
static int8_t rssi = 127;
static uint32_t measured;
inline void gap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {
  if (!server || event != ESP_GAP_BLE_READ_RSSI_COMPLETE_EVT) return;
  auto &v = param->read_rssi_cmpl;
  if (memcmp(address, v.remote_addr, sizeof(address))) return;
  rssi = v.status == ESP_BT_STATUS_SUCCESS ? v.rssi : 127;
  measured = millis();
}
inline void connect(BLEServer *s, esp_ble_gatts_cb_param_t *param) {
  connect(s, param->connect.conn_id, param->connect.conn_handle);
  memcpy(address, param->connect.remote_bda, sizeof(address));
  rssi = 127;
  esp_ble_gap_read_rssi(address);
}
#else
// NimBLE's onDisconnect descriptor omits the reason. GAP supplies the HCI code.
inline int gap(ble_gap_event *event, void *) {
  if (event->type == BLE_GAP_EVENT_DISCONNECT && event->disconnect.conn.conn_handle == handle)
    disconnected(static_cast<uint8_t>(event->disconnect.reason));
  return 0;
}
#endif
class Health : public BLECharacteristicCallbacks {
public:
  void onRead(BLECharacteristic *ch) override {
    if (!server) return;
    const int level = esp_ble_tx_power_get_enhanced(ESP_BLE_ENHANCED_PWR_TYPE_CONN, handle);
    int8_t tx = 127;
    if (configured && level >= ESP_PWR_LVL_N15 && level <= ESP_PWR_LVL_P20)
      tx = level == ESP_PWR_LVL_P20 ? 20 : 3 * (level - ESP_PWR_LVL_N0);
    uint8_t out[20]{};
#if defined(CONFIG_BLUEDROID_ENABLED)
    esp_gap_conn_params_t params{};
    if (esp_ble_get_current_conn_params(address, &params) != ESP_OK) {
      params = {}; params.latency = 255;
    }
    encode(out, tx, millis() - measured <= 4500 ? rssi : 127, params.interval,
           params.timeout, server->getPeerMTU(id), params.latency, reason);
    if (esp_ble_gap_read_rssi(address) != ESP_OK) rssi = 127;
#else
    ble_gap_conn_desc params{};
    if (ble_gap_conn_find(handle, &params) != 0) params.conn_latency = 255;
    int8_t rssi;
    if (ble_gap_conn_rssi(handle, &rssi) != 0) rssi = 127;
    encode(out, tx, rssi, params.conn_itvl, params.supervision_timeout,
           server->getPeerMTU(id), params.conn_latency, reason);
#endif
    ch->setValue(out, sizeof(out));
  }
};
} // namespace radio
