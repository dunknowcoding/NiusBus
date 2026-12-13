// niusbus/Twai.h - ESP32 on-chip classic CAN (TWAI) controller.
//
// This driver uses Espressif's stable TWAI driver boundary instead of assuming
// a particular Arduino wrapper. The controller owns the protocol engine; an
// external transceiver such as an SN65HVD230 still connects TX/RX to CANH/CANL.

#ifndef NIUSBUS_TWAI_H
#define NIUSBUS_TWAI_H

#include "Can.h"

#if defined(ARDUINO_ARCH_ESP32)

#include <Arduino.h>
#include <soc/soc_caps.h>
#if SOC_TWAI_FD_SUPPORTED && __has_include(<esp_twai_onchip.h>)
#include "TwaiNode.h"
#else
#include <driver/twai.h>

namespace niusbus {

class Esp32TwaiDriver : public CanDriver {
 public:
  Esp32TwaiDriver(int tx_pin, int rx_pin, uint8_t tx_queue_length = 5,
                  uint8_t rx_queue_length = 5)
      : tx_pin_(tx_pin), rx_pin_(rx_pin), tx_queue_length_(tx_queue_length),
        rx_queue_length_(rx_queue_length), installed_(false), running_(false),
        mode_(CAN_CONFIG), installed_mode_(CAN_CONFIG), bitrate_bps_(0),
        filter_id_(0), filter_mask_(0), filter_extended_(false),
        pending_transmissions_(0), observed_tx_failures_(0),
        observed_rx_losses_(0), observed_arbitration_losses_(0),
        observed_bus_errors_(0), overflow_latched_(false) {}

  // The ESP32 TWAI clock is managed by its platform driver, so crystal_hz is
  // intentionally ignored. It remains in this overload to satisfy CanDriver.
  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps) override {
    (void)crystal_hz;
    return begin(bitrate_bps, CAN_NORMAL);
  }

  Status begin(uint32_t crystal_hz, uint32_t bitrate_bps,
               CanMode mode) override {
    (void)crystal_hz;
    return begin(bitrate_bps, mode);
  }

  Status begin(uint32_t bitrate_bps, CanMode mode = CAN_NORMAL) {
    if (tx_pin_ < 0 || rx_pin_ < 0 || tx_queue_length_ == 0 ||
        rx_queue_length_ == 0) {
      return NB_INVALID_ARGUMENT;
    }
    if (!supportedMode(mode)) return NB_UNSUPPORTED;

    twai_timing_config_t timing;
    const Status timing_status = timingFor(bitrate_bps, &timing);
    if (timing_status != NB_OK) return timing_status;

    if (installed_) {
      const Status end_status = end();
      if (end_status != NB_OK) return end_status;
    }

    const twai_mode_t twai_mode = nativeMode(mode);
    twai_general_config_t general =
        TWAI_GENERAL_CONFIG_DEFAULT(static_cast<gpio_num_t>(tx_pin_),
                                    static_cast<gpio_num_t>(rx_pin_), twai_mode);
    general.tx_queue_len = tx_queue_length_;
    general.rx_queue_len = rx_queue_length_;
    general.alerts_enabled = trackedAlerts();

    const twai_filter_config_t filter = nativeFilter();
    const esp_err_t install_result =
        twai_driver_install(&general, &timing, &filter);
    if (install_result != ESP_OK) return fromEsp(install_result);

    installed_ = true;
    installed_mode_ = mode;
    mode_ = CAN_CONFIG;
    bitrate_bps_ = bitrate_bps;
    resetDiagnostics();

    const esp_err_t start_result = twai_start();
    if (start_result != ESP_OK) {
      const Status status = fromEsp(start_result);
      twai_driver_uninstall();
      installed_ = false;
      return status;
    }

    running_ = true;
    mode_ = mode;
    return NB_OK;
  }

  Status beginCanFd(uint32_t crystal_hz, uint32_t nominal_bps,
                    uint32_t data_bps) override {
    (void)crystal_hz;
    (void)nominal_bps;
    (void)data_bps;
    return NB_UNSUPPORTED;
  }

  Status end() {
    if (!installed_) return NB_OK;

    if (running_) {
      const esp_err_t stop_result = twai_stop();
      if (stop_result != ESP_OK) return fromEsp(stop_result);
      running_ = false;
    }

    const esp_err_t uninstall_result = twai_driver_uninstall();
    if (uninstall_result != ESP_OK) return fromEsp(uninstall_result);
    installed_ = false;
    mode_ = CAN_CONFIG;
    pending_transmissions_ = 0;
    return NB_OK;
  }

  Status setMode(CanMode mode) override {
    if (!installed_) return NB_NOT_READY;
    if (mode == CAN_SLEEP || mode == CAN_CONFIG) {
      if (running_) {
        const esp_err_t result = twai_stop();
        if (result != ESP_OK) return fromEsp(result);
        running_ = false;
      }
      mode_ = mode;
      return NB_OK;
    }
    if (!supportedMode(mode)) return NB_UNSUPPORTED;

    if (mode == installed_mode_) {
      if (!running_) {
        const esp_err_t result = twai_start();
        if (result != ESP_OK) return fromEsp(result);
        running_ = true;
      }
      mode_ = mode;
      return NB_OK;
    }

    return reconfigure(mode);
  }

  Status send(const CanFrame& frame) override {
    const Status valid = validateCanFrame(frame);
    if (valid != NB_OK) return valid;
    if (!installed_ || !running_ || mode_ == CAN_LISTEN_ONLY) {
      return NB_NOT_READY;
    }

    pollAlerts();
    twai_message_t message = {};
    encode(frame, &message);
    const esp_err_t result = twai_transmit(&message, 0);
    if (result != ESP_OK) return fromEsp(result);
    addPending(1);
    return NB_OK;
  }

  Status sendAndWait(const CanFrame& frame,
                     uint32_t timeout_ms = 50) override {
    if (!installed_ || !running_ || mode_ == CAN_LISTEN_ONLY) {
      return NB_NOT_READY;
    }

    twai_status_info_t before = {};
    if (twai_get_status_info(&before) != ESP_OK) return NB_NOT_READY;
    // Waiting for TX_IDLE proves completion only when this call owns the tail
    // of the queue. Refuse an ambiguous wait instead of crediting another
    // producer's frame as this one.
    if (before.msgs_to_tx != 0) return NB_NOT_READY;

    drainAlerts();
    const Status queued = send(frame);
    if (queued != NB_OK) return queued;

    uint32_t alerts = 0;
    const esp_err_t result =
        twai_read_alerts(&alerts, ticksFor(timeout_ms));
    if (result == ESP_ERR_TIMEOUT) {
      diagnostics_.last_error = CAN_ERR_TX_TIMEOUT;
      abortPendingTransmissions();
      return NB_TIMEOUT;
    }
    if (result != ESP_OK) return fromEsp(result);

    consumeAlerts(alerts);
    if ((alerts & TWAI_ALERT_BUS_OFF) != 0) return NB_BUS_ERROR;
    if ((alerts & TWAI_ALERT_TX_FAILED) != 0) return NB_BUS_ERROR;
    if ((alerts & TWAI_ALERT_TX_IDLE) == 0) {
      // Other alerts can wake the wait first. Use the remaining bounded budget
      // to wait for the queue to become empty.
      const uint32_t started = millis();
      while ((millis() - started) < timeout_ms) {
        const uint32_t remaining = timeout_ms - (millis() - started);
        alerts = 0;
        const esp_err_t next = twai_read_alerts(&alerts, ticksFor(remaining));
        if (next == ESP_ERR_TIMEOUT) break;
        if (next != ESP_OK) return fromEsp(next);
        consumeAlerts(alerts);
        if ((alerts & TWAI_ALERT_BUS_OFF) != 0 ||
            (alerts & TWAI_ALERT_TX_FAILED) != 0) {
          return NB_BUS_ERROR;
        }
        if ((alerts & TWAI_ALERT_TX_IDLE) != 0) return NB_OK;
      }
      diagnostics_.last_error = CAN_ERR_TX_TIMEOUT;
      abortPendingTransmissions();
      return NB_TIMEOUT;
    }
    return NB_OK;
  }

  Status receive(CanFrame* frame) override {
    if (frame == 0) return NB_INVALID_ARGUMENT;
    if (!installed_ || !running_) return NB_NOT_READY;

    pollAlerts();
    twai_message_t message = {};
    while (twai_receive(&message, 0) == ESP_OK) {
      CanFrame candidate;
      decode(message, &candidate);
      if (!matchesFilter(candidate)) continue;
      *frame = candidate;
      saturatingIncrement(&diagnostics_.frames_received);
      return NB_OK;
    }
    return NB_NO_DATA;
  }

  bool available() override {
    if (!installed_ || !running_) return false;
    twai_status_info_t status = {};
    return twai_get_status_info(&status) == ESP_OK && status.msgs_to_rx != 0;
  }

  Status setFilter(uint8_t index, uint32_t id, uint32_t mask,
                   bool extended) override {
    if (index != 0) return NB_UNSUPPORTED;
    const uint32_t maximum = extended ? 0x1FFFFFFFul : 0x7FFul;
    if (id > maximum || mask > maximum) return NB_INVALID_ARGUMENT;

    if (!installed_) {
      filter_id_ = id;
      filter_mask_ = mask;
      filter_extended_ = extended;
      return NB_OK;
    }
    const Status ready = reconfigurationReady();
    if (ready != NB_OK) return ready;

    const uint32_t old_id = filter_id_;
    const uint32_t old_mask = filter_mask_;
    const bool old_extended = filter_extended_;
    const CanMode restore_mode = mode_;
    const CanMode install_mode =
        mode_ == CAN_SLEEP || mode_ == CAN_CONFIG ? installed_mode_ : mode_;
    const uint32_t bitrate = bitrate_bps_;
    const CanDiagnostics retained = diagnostics_;

    filter_id_ = id;
    filter_mask_ = mask;
    filter_extended_ = extended;
    Status status = end();
    if (status == NB_OK) status = begin(bitrate, install_mode);
    if (status != NB_OK) {
      const Status original_error = status;
      filter_id_ = old_id;
      filter_mask_ = old_mask;
      filter_extended_ = old_extended;
      if (installed_) end();
      if (begin(bitrate, install_mode) == NB_OK) {
        diagnostics_ = retained;
        if (restore_mode == CAN_SLEEP || restore_mode == CAN_CONFIG) {
          setMode(restore_mode);
        }
      }
      return original_error;
    }
    diagnostics_ = retained;
    if (restore_mode == CAN_SLEEP || restore_mode == CAN_CONFIG) {
      return setMode(restore_mode);
    }
    return NB_OK;
  }

  Status acceptOnly(uint32_t id, bool extended) override {
    return setFilter(0, id, extended ? 0x1FFFFFFFul : 0x7FFul, extended);
  }

  Status acceptAll() override { return setFilter(0, 0, 0, false); }

  Status errorCounters(CanErrorCounters* counters) override {
    if (counters == 0) return NB_INVALID_ARGUMENT;
    if (!installed_) return NB_NOT_READY;
    twai_status_info_t status = {};
    const esp_err_t result = twai_get_status_info(&status);
    if (result != ESP_OK) return fromEsp(result);
    accountStatus(status);
    fillCounters(status, counters);
    diagnostics_.counters = *counters;
    return NB_OK;
  }

  Status diagnostics(CanDiagnostics* out) override {
    if (out == 0) return NB_INVALID_ARGUMENT;
    if (!installed_) return NB_NOT_READY;
    pollAlerts();
    twai_status_info_t status = {};
    const esp_err_t result = twai_get_status_info(&status);
    if (result != ESP_OK) return fromEsp(result);
    accountStatus(status);
    fillCounters(status, &diagnostics_.counters);
    *out = diagnostics_;
    return NB_OK;
  }

  Status clearDiagnostics() override {
    if (!installed_) return NB_NOT_READY;
    twai_status_info_t status = {};
    const esp_err_t result = twai_get_status_info(&status);
    if (result != ESP_OK) return fromEsp(result);
    diagnostics_ = CanDiagnostics();
    observed_tx_failures_ = status.tx_failed_count;
    observed_rx_losses_ = status.rx_missed_count + status.rx_overrun_count;
    observed_arbitration_losses_ = status.arb_lost_count;
    observed_bus_errors_ = status.bus_error_count;
    overflow_latched_ = false;
    drainAlerts();
    return NB_OK;
  }

  Status abortPendingTransmissions() override {
    if (!installed_) return NB_NOT_READY;
    const esp_err_t result = twai_clear_transmit_queue();
    if (result != ESP_OK) return fromEsp(result);
    if (pending_transmissions_ != 0) {
      saturatingAdd(&diagnostics_.send_failures, pending_transmissions_);
      pending_transmissions_ = 0;
    }
    return NB_OK;
  }

  // Starts or continues ISO 11898-1 bus-off recovery. The call is bounded by
  // timeout_ms. A timed-out recovery remains in progress and can be polled by
  // calling this method again; it never tears down another driver's instance.
  Status recoverBusOff(uint32_t timeout_ms = 1000) override {
    if (!installed_) return NB_NOT_READY;
    twai_status_info_t status = {};
    esp_err_t result = twai_get_status_info(&status);
    if (result != ESP_OK) return fromEsp(result);

    if (status.state == TWAI_STATE_BUS_OFF) {
      result = twai_initiate_recovery();
      if (result != ESP_OK) return fromEsp(result);
      running_ = false;
      mode_ = CAN_CONFIG;
    } else if (status.state == TWAI_STATE_STOPPED) {
      result = twai_start();
      if (result != ESP_OK) return fromEsp(result);
      running_ = true;
      mode_ = installed_mode_;
      return NB_OK;
    } else if (status.state == TWAI_STATE_RUNNING) {
      running_ = true;
      mode_ = installed_mode_;
      return NB_OK;
    } else if (status.state != TWAI_STATE_RECOVERING) {
      return NB_NOT_READY;
    }

    uint32_t alerts = 0;
    result = twai_read_alerts(&alerts, ticksFor(timeout_ms));
    if (result == ESP_ERR_TIMEOUT) return NB_TIMEOUT;
    if (result != ESP_OK) return fromEsp(result);
    consumeAlerts(alerts);

    result = twai_get_status_info(&status);
    if (result != ESP_OK) return fromEsp(result);
    if (status.state == TWAI_STATE_RECOVERING) return NB_TIMEOUT;
    if (status.state != TWAI_STATE_STOPPED) return NB_BUS_ERROR;

    result = twai_start();
    if (result != ESP_OK) return fromEsp(result);
    running_ = true;
    mode_ = installed_mode_;
    return NB_OK;
  }

  bool installed() const { return installed_; }
  bool running() const { return running_; }
  uint32_t bitrate() const { return bitrate_bps_; }
  uint8_t txCapacity() const { return tx_queue_length_; }
  uint8_t rxCapacity() const { return rx_queue_length_; }

 private:
  static uint32_t trackedAlerts() {
    return TWAI_ALERT_TX_IDLE | TWAI_ALERT_TX_SUCCESS | TWAI_ALERT_TX_FAILED |
           TWAI_ALERT_RX_QUEUE_FULL | TWAI_ALERT_RX_FIFO_OVERRUN |
           TWAI_ALERT_ABOVE_ERR_WARN | TWAI_ALERT_ERR_PASS |
           TWAI_ALERT_BUS_OFF | TWAI_ALERT_BUS_RECOVERED |
           TWAI_ALERT_ARB_LOST | TWAI_ALERT_BUS_ERROR;
  }

  static bool supportedMode(CanMode mode) {
    return mode == CAN_NORMAL || mode == CAN_LISTEN_ONLY ||
           mode == CAN_LOOPBACK;
  }

  static twai_mode_t nativeMode(CanMode mode) {
    if (mode == CAN_LISTEN_ONLY) return TWAI_MODE_LISTEN_ONLY;
    if (mode == CAN_LOOPBACK) return TWAI_MODE_NO_ACK;
    return TWAI_MODE_NORMAL;
  }

  static Status timingFor(uint32_t bitrate_bps, twai_timing_config_t* out) {
    if (out == 0) return NB_INVALID_ARGUMENT;
    switch (bitrate_bps) {
      case 25000: *out = TWAI_TIMING_CONFIG_25KBITS(); return NB_OK;
      case 50000: *out = TWAI_TIMING_CONFIG_50KBITS(); return NB_OK;
      case 100000: *out = TWAI_TIMING_CONFIG_100KBITS(); return NB_OK;
      case 125000: *out = TWAI_TIMING_CONFIG_125KBITS(); return NB_OK;
      case 250000: *out = TWAI_TIMING_CONFIG_250KBITS(); return NB_OK;
      case 500000: *out = TWAI_TIMING_CONFIG_500KBITS(); return NB_OK;
      case 800000: *out = TWAI_TIMING_CONFIG_800KBITS(); return NB_OK;
      case 1000000: *out = TWAI_TIMING_CONFIG_1MBITS(); return NB_OK;
      default: return NB_UNSUPPORTED;
    }
  }

  twai_filter_config_t nativeFilter() const {
    twai_filter_config_t filter = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    if (filter_mask_ == 0) return filter;
    const uint8_t shift = filter_extended_ ? 3 : 21;
    filter.acceptance_code = filter_id_ << shift;
    filter.acceptance_mask = ~(filter_mask_ << shift);
    filter.single_filter = true;
    return filter;
  }

  Status reconfigure(CanMode mode) {
    const Status ready = reconfigurationReady();
    if (ready != NB_OK) return ready;
    const uint32_t bitrate = bitrate_bps_;
    const CanDiagnostics retained = diagnostics_;
    const CanMode previous_mode = installed_mode_;
    const Status end_status = end();
    if (end_status != NB_OK) return end_status;
    const Status begin_status = begin(bitrate, mode);
    if (begin_status == NB_OK) {
      diagnostics_ = retained;
    } else if (begin(bitrate, previous_mode) == NB_OK) {
      diagnostics_ = retained;
    }
    return begin_status;
  }

  Status reconfigurationReady() const {
    if (pending_transmissions_ != 0) return NB_NOT_READY;
    twai_status_info_t status = {};
    if (twai_get_status_info(&status) != ESP_OK || status.msgs_to_tx != 0) {
      return NB_NOT_READY;
    }
    return NB_OK;
  }

  void encode(const CanFrame& frame, twai_message_t* message) const {
    message->identifier = frame.id;
    message->data_length_code = frame.length;
    message->extd = frame.extended ? 1 : 0;
    message->rtr = frame.remote_request ? 1 : 0;
    message->ss = 0;
    message->self = mode_ == CAN_LOOPBACK ? 1 : 0;
    message->dlc_non_comp = 0;
    if (!frame.remote_request) copyBytes(message->data, frame.data, frame.length);
  }

  static void decode(const twai_message_t& message, CanFrame* frame) {
    frame->id = message.identifier;
    frame->length = message.data_length_code > 8 ? 8 : message.data_length_code;
    frame->extended = message.extd != 0;
    frame->remote_request = message.rtr != 0;
    if (!frame->remote_request) {
      copyBytes(frame->data, message.data, frame->length);
    }
  }

  bool matchesFilter(const CanFrame& frame) const {
    if (filter_mask_ == 0) return true;
    return frame.extended == filter_extended_ &&
           ((frame.id ^ filter_id_) & filter_mask_) == 0;
  }

  static TickType_t ticksFor(uint32_t timeout_ms) {
    if (timeout_ms == 0) return 0;
    TickType_t ticks = pdMS_TO_TICKS(timeout_ms);
    return ticks == 0 ? 1 : ticks;
  }

  static Status fromEsp(esp_err_t error) {
    if (error == ESP_OK) return NB_OK;
    if (error == ESP_ERR_INVALID_ARG) return NB_INVALID_ARGUMENT;
    if (error == ESP_ERR_TIMEOUT) return NB_TIMEOUT;
    if (error == ESP_ERR_NOT_SUPPORTED) return NB_UNSUPPORTED;
    if (error == ESP_ERR_NO_MEM) return NB_BUFFER_TOO_SMALL;
    if (error == ESP_ERR_INVALID_STATE || error == ESP_FAIL) return NB_NOT_READY;
    return NB_IO_ERROR;
  }

  static uint8_t clampCounter(uint32_t value) {
    return value > 255u ? 255u : static_cast<uint8_t>(value);
  }

  void fillCounters(const twai_status_info_t& status,
                    CanErrorCounters* counters) const {
    counters->transmit_errors = clampCounter(status.tx_error_counter);
    counters->receive_errors = clampCounter(status.rx_error_counter);
    counters->error_warning = status.tx_error_counter >= 96u ||
                              status.rx_error_counter >= 96u;
    counters->error_passive = status.tx_error_counter >= 128u ||
                              status.rx_error_counter >= 128u;
    counters->bus_off = status.state == TWAI_STATE_BUS_OFF ||
                        status.state == TWAI_STATE_RECOVERING;
    counters->rx_overflow = overflow_latched_;
  }

  static void saturatingIncrement(uint16_t* value) {
    if (*value != 0xFFFFu) ++(*value);
  }

  static void saturatingAdd(uint16_t* value, uint32_t amount) {
    const uint32_t sum = static_cast<uint32_t>(*value) + amount;
    *value = sum > 0xFFFFu ? 0xFFFFu : static_cast<uint16_t>(sum);
  }

  void addPending(uint32_t amount) {
    const uint32_t room = 0xFFFFu - pending_transmissions_;
    pending_transmissions_ += amount > room ? room : amount;
  }

  void resetDiagnostics() {
    diagnostics_ = CanDiagnostics();
    pending_transmissions_ = 0;
    observed_tx_failures_ = 0;
    observed_rx_losses_ = 0;
    observed_arbitration_losses_ = 0;
    observed_bus_errors_ = 0;
    overflow_latched_ = false;
  }

  void accountStatus(const twai_status_info_t& status) {
    const uint32_t failed = status.tx_failed_count - observed_tx_failures_;
    if (failed != 0) {
      saturatingAdd(&diagnostics_.send_failures, failed);
      diagnostics_.last_error = CAN_ERR_UNKNOWN;
      observed_tx_failures_ = status.tx_failed_count;
      pending_transmissions_ = failed >= pending_transmissions_
                                   ? 0
                                   : pending_transmissions_ - failed;
    }

    const uint32_t losses = status.rx_missed_count + status.rx_overrun_count;
    const uint32_t new_losses = losses - observed_rx_losses_;
    if (new_losses != 0) {
      saturatingAdd(&diagnostics_.frames_dropped, new_losses);
      diagnostics_.last_error = CAN_ERR_RX_OVERFLOW;
      observed_rx_losses_ = losses;
      overflow_latched_ = true;
    }

    if (status.arb_lost_count != observed_arbitration_losses_) {
      diagnostics_.last_error = CAN_ERR_ARBITRATION_LOST;
      observed_arbitration_losses_ = status.arb_lost_count;
    }
    if (status.bus_error_count != observed_bus_errors_) {
      diagnostics_.last_error = CAN_ERR_UNKNOWN;
      observed_bus_errors_ = status.bus_error_count;
    }
    if (status.state == TWAI_STATE_BUS_OFF ||
        status.state == TWAI_STATE_RECOVERING) {
      diagnostics_.last_error = CAN_ERR_BUS_OFF;
    }
  }

  void consumeAlerts(uint32_t alerts) {
    twai_status_info_t status = {};
    if (twai_get_status_info(&status) == ESP_OK) accountStatus(status);

    if ((alerts & TWAI_ALERT_TX_IDLE) != 0 && pending_transmissions_ != 0) {
      saturatingAdd(&diagnostics_.frames_sent, pending_transmissions_);
      pending_transmissions_ = 0;
    }
    if ((alerts & (TWAI_ALERT_RX_QUEUE_FULL |
                   TWAI_ALERT_RX_FIFO_OVERRUN)) != 0) {
      diagnostics_.last_error = CAN_ERR_RX_OVERFLOW;
      overflow_latched_ = true;
    }
    if ((alerts & TWAI_ALERT_ARB_LOST) != 0) {
      diagnostics_.last_error = CAN_ERR_ARBITRATION_LOST;
    }
    if ((alerts & TWAI_ALERT_BUS_ERROR) != 0) {
      diagnostics_.last_error = CAN_ERR_UNKNOWN;
    }
    if ((alerts & TWAI_ALERT_BUS_OFF) != 0) {
      diagnostics_.last_error = CAN_ERR_BUS_OFF;
      running_ = false;
      mode_ = CAN_CONFIG;
    }
  }

  void drainAlerts() {
    uint32_t alerts = 0;
    while (twai_read_alerts(&alerts, 0) == ESP_OK) consumeAlerts(alerts);
  }

  void pollAlerts() {
    if (!installed_) return;
    uint32_t alerts = 0;
    if (twai_read_alerts(&alerts, 0) == ESP_OK) consumeAlerts(alerts);
  }

  int tx_pin_;
  int rx_pin_;
  uint8_t tx_queue_length_;
  uint8_t rx_queue_length_;
  bool installed_;
  bool running_;
  CanMode mode_;
  CanMode installed_mode_;
  uint32_t bitrate_bps_;
  uint32_t filter_id_;
  uint32_t filter_mask_;
  bool filter_extended_;
  uint32_t pending_transmissions_;
  uint32_t observed_tx_failures_;
  uint32_t observed_rx_losses_;
  uint32_t observed_arbitration_losses_;
  uint32_t observed_bus_errors_;
  bool overflow_latched_;
  CanDiagnostics diagnostics_;
};

}  // namespace niusbus

#endif  // node or legacy driver
#endif  // ARDUINO_ARCH_ESP32
#endif  // NIUSBUS_TWAI_H
