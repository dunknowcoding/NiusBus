#pragma once
// Classic CAN on ESP32 targets that no longer link the legacy TWAI API.
// One calling task per instance. RX callbacks copy frames to a bounded queue.
// The async driver borrows TX memory until its completion callback fires.
#include "Can.h"
#include <Arduino.h>
#include <esp_twai.h>
#include <esp_twai_onchip.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <atomic>

namespace niusbus {
class Esp32TwaiDriver : public CanDriver {
 public:
  Esp32TwaiDriver(int tx, int rx, uint8_t txDepth = 5, uint8_t rxDepth = 5)
      : tx_(tx), rx_(rx), txDepth_(txDepth), rxDepth_(rxDepth) {}
  ~Esp32TwaiDriver() override { end(); }

  Status begin(uint32_t, uint32_t rate) override { return begin(rate, CAN_NORMAL); }
  Status begin(uint32_t, uint32_t rate, CanMode mode) override { return begin(rate, mode); }
  Status beginCanFd(uint32_t, uint32_t, uint32_t) override { return NB_UNSUPPORTED; }

  Status begin(uint32_t rate, CanMode mode = CAN_NORMAL) {
    if (tx_ < 0 || rx_ < 0 || tx_ == rx_ || !txDepth_ || !rxDepth_ ||
        !rate || rate > 1000000) return NB_INVALID_ARGUMENT;
    if (mode != CAN_NORMAL && mode != CAN_LOOPBACK && mode != CAN_LISTEN_ONLY)
      return NB_UNSUPPORTED;
    if (end() != NB_OK) return NB_BUS_ERROR;
    rxQueue_ = xQueueCreate(rxDepth_, sizeof(CanFrame));
    if (!rxQueue_) return NB_NOT_READY;

    twai_onchip_node_config_t cfg = {};
    cfg.io_cfg.tx = static_cast<gpio_num_t>(tx_);
    cfg.io_cfg.rx = static_cast<gpio_num_t>(rx_);
    cfg.io_cfg.quanta_clk_out = cfg.io_cfg.bus_off_indicator = GPIO_NUM_NC;
    cfg.bit_timing.bitrate = rate;
    cfg.tx_queue_depth = txDepth_;
    cfg.fail_retry_cnt = -1;
    cfg.flags.enable_listen_only = mode == CAN_LISTEN_ONLY;
    cfg.flags.enable_self_test = mode == CAN_LOOPBACK;
    cfg.flags.enable_loopback = mode == CAN_LOOPBACK;
    twai_event_callbacks_t events = {};
    events.on_rx_done = onRx;
    events.on_tx_done = onTx;
    if (twai_new_node_onchip(&cfg, &node_) != ESP_OK ||
        twai_node_register_event_callbacks(node_, &events, this) != ESP_OK ||
        twai_node_enable(node_) != ESP_OK) {
      end();
      return NB_BUS_ERROR;
    }
    mode_ = mode;
    bitrate_ = rate;
    active_ = true;
    return clearDiagnostics();
  }

  Status end() {
    if (active_ && twai_node_disable(node_) != ESP_OK) return NB_BUS_ERROR;
    active_ = false;
    if (node_ && twai_node_delete(node_) != ESP_OK) return NB_BUS_ERROR;
    node_ = nullptr;
    if (rxQueue_) vQueueDelete(rxQueue_);
    rxQueue_ = nullptr;
    state_ = Idle;
    return NB_OK;
  }

  Status setMode(CanMode mode) override {
    if (!node_ || state_ == Sending) return NB_NOT_READY;
    if (mode == CAN_CONFIG || mode == CAN_SLEEP) {
      if (active_ && twai_node_disable(node_) != ESP_OK) return NB_BUS_ERROR;
      active_ = false;
      return NB_OK;
    }
    if (mode == mode_ && active_) return NB_OK;
    return begin(bitrate_, mode);
  }

  Status send(const CanFrame& frame) override {
    if (validateCanFrame(frame) != NB_OK) return NB_INVALID_ARGUMENT;
    if (!active_ || mode_ == CAN_LISTEN_ONLY || state_ == Sending) return NB_NOT_READY;
    account();
    payload_ = frame;
    outgoing_ = {};
    outgoing_.header.id = frame.id;
    outgoing_.header.ide = frame.extended;
    outgoing_.header.rtr = frame.remote_request;
    outgoing_.header.dlc = frame.length;
    outgoing_.buffer = payload_.data;
    outgoing_.buffer_len = frame.remote_request ? 0 : frame.length;
    state_ = Sending;
    const esp_err_t rc = twai_node_transmit(node_, &outgoing_, 0);
    if (rc == ESP_OK) return NB_OK;
    state_ = Idle;
    return rc == ESP_ERR_TIMEOUT ? NB_NOT_READY : NB_BUS_ERROR;
  }

  Status sendAndWait(const CanFrame& frame, uint32_t timeout = 50) override {
    const Status rc = send(frame);
    if (rc != NB_OK) return rc;
    const uint32_t start = millis();
    while (state_ == Sending) {
      if (millis() - start >= timeout) {
        diag_.last_error = CAN_ERR_TX_TIMEOUT;
        return abortPendingTransmissions() == NB_OK ? NB_TIMEOUT : NB_BUS_ERROR;
      }
      delay(1);
    }
    const bool ok = state_ == Sent;
    account();
    return ok ? NB_OK : NB_BUS_ERROR;
  }

  bool available() override {
    CanFrame f;
    while (active_ && xQueuePeek(rxQueue_, &f, 0) == pdTRUE) {
      if (!mask_ || (f.extended == extended_ && !((f.id ^ id_) & mask_))) return true;
      xQueueReceive(rxQueue_, &f, 0);
    }
    return false;
  }

  Status receive(CanFrame* frame) override {
    if (!frame) return NB_INVALID_ARGUMENT;
    if (!active_) return NB_NOT_READY;
    if (!available() || xQueueReceive(rxQueue_, frame, 0) != pdTRUE) return NB_NO_DATA;
    increment(diag_.frames_received);
    return NB_OK;
  }

  Status setFilter(uint8_t index, uint32_t id, uint32_t mask, bool ext) override {
    if (index) return NB_UNSUPPORTED;
    if ((id | mask) > (ext ? 0x1fffffffu : 0x7ffu)) return NB_INVALID_ARGUMENT;
    id_ = id;
    mask_ = mask;
    extended_ = ext;
    return NB_OK;
  }
  Status acceptOnly(uint32_t id, bool ext) override {
    return setFilter(0, id, ext ? 0x1fffffffu : 0x7ffu, ext);
  }
  Status acceptAll() override { return setFilter(0, 0, 0, false); }

  Status errorCounters(CanErrorCounters* out) override {
    if (!out) return NB_INVALID_ARGUMENT;
    twai_node_status_t s = {};
    if (!node_ || twai_node_get_info(node_, &s, nullptr) != ESP_OK) return NB_NOT_READY;
    out->transmit_errors = s.tx_error_count > 255 ? 255 : s.tx_error_count;
    out->receive_errors = s.rx_error_count > 255 ? 255 : s.rx_error_count;
    out->error_warning = s.tx_error_count >= 96 || s.rx_error_count >= 96;
    out->error_passive = s.tx_error_count >= 128 || s.rx_error_count >= 128;
    out->bus_off = s.state == TWAI_ERROR_BUS_OFF;
    out->rx_overflow = drops_ != 0;
    return NB_OK;
  }

  Status diagnostics(CanDiagnostics* out) override {
    if (!out) return NB_INVALID_ARGUMENT;
    if (errorCounters(&diag_.counters) != NB_OK) return NB_NOT_READY;
    account();
    uint32_t lost = drops_;
    diag_.frames_dropped = lost > 65535 ? 65535 : lost;
    if (diag_.counters.bus_off) diag_.last_error = CAN_ERR_BUS_OFF;
    *out = diag_;
    return NB_OK;
  }
  Status clearDiagnostics() override {
    if (!node_) return NB_NOT_READY;
    account();
    drops_ = 0;
    diag_ = CanDiagnostics();
    return NB_OK;
  }
  Status abortPendingTransmissions() override {
    if (!node_) return NB_NOT_READY;
    if (state_ != Sending) { account(); return NB_OK; }
    // The node API has no flush. Destroy it before reusing the borrowed frame.
    CanDiagnostics prior = diag_;
    increment(prior.send_failures);
    Status rc = begin(bitrate_, mode_);
    diag_ = prior;
    return rc;
  }
  Status recoverBusOff(uint32_t timeout = 1000) override {
    CanErrorCounters s;
    if (errorCounters(&s) != NB_OK) return NB_NOT_READY;
    if (!s.bus_off) return NB_OK;
    esp_err_t rc = twai_node_recover(node_);
    if (rc != ESP_OK && rc != ESP_ERR_INVALID_STATE) return NB_BUS_ERROR;
    const uint32_t start = millis();
    while (s.bus_off) {
      if (millis() - start >= timeout) return NB_TIMEOUT;
      delay(1);
      if (errorCounters(&s) != NB_OK) return NB_BUS_ERROR;
    }
    return NB_OK;
  }
  bool installed() const { return node_ != nullptr; }
  bool running() const { return active_; }
  uint32_t bitrate() const { return bitrate_; }
  uint8_t txCapacity() const { return 1; }
  uint8_t rxCapacity() const { return rxDepth_; }

 private:
  static void increment(uint16_t& v) { if (v < 65535) ++v; }
  void account() {
    const int s = state_;
    if (s == Sent) increment(diag_.frames_sent);
    if (s == Failed) increment(diag_.send_failures);
    if (s == Failed || s == Sent) state_ = Idle;
  }
  static bool onTx(twai_node_handle_t, const twai_tx_done_event_data_t* e, void* ctx) {
    static_cast<Esp32TwaiDriver*>(ctx)->state_ = e->is_tx_success ? Sent : Failed;
    return false;
  }
  static bool onRx(twai_node_handle_t node, const twai_rx_done_event_data_t*, void* ctx) {
    auto* self = static_cast<Esp32TwaiDriver*>(ctx);
    uint8_t bytes[64];
    twai_frame_t rx = {};
    rx.buffer = bytes;
    rx.buffer_len = sizeof(bytes);
    if (twai_node_receive_from_isr(node, &rx) != ESP_OK || rx.header.fdf ||
        rx.header.dlc > 8) return false;
    CanFrame f;
    f.id = rx.header.id;
    f.extended = rx.header.ide;
    f.remote_request = rx.header.rtr;
    f.length = rx.header.dlc;
    if (!f.remote_request) memcpy(f.data, bytes, f.length);
    BaseType_t wake = pdFALSE;
    if (xQueueSendFromISR(self->rxQueue_, &f, &wake) != pdTRUE) ++self->drops_;
    return wake == pdTRUE;
  }
  enum { Idle, Sending, Sent, Failed };
  std::atomic<int> state_{Idle};
  std::atomic<uint32_t> drops_{0};
  int tx_, rx_;
  uint8_t txDepth_, rxDepth_;
  twai_node_handle_t node_ = nullptr;
  QueueHandle_t rxQueue_ = nullptr;
  twai_frame_t outgoing_ = {};
  CanFrame payload_;
  bool active_ = false, extended_ = false;
  uint32_t id_ = 0, mask_ = 0, bitrate_ = 0;
  CanMode mode_ = CAN_CONFIG;
  CanDiagnostics diag_;
};
}  // namespace niusbus
