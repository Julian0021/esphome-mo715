#pragma once

#include "esphome/core/component.h"
#include "esphome/core/hal.h"
#include "esphome/core/helpers.h"
#include "esphome/components/cover/cover.h"
#include "esphome/components/sensor/sensor.h"
#include "esphome/components/binary_sensor/binary_sensor.h"
#include "esphome/components/switch/switch.h"
#include "esphome/components/button/button.h"
#include "esphome/components/text_sensor/text_sensor.h"
#include "esphome/core/preferences.h"

#include <driver/gpio.h>
#include <driver/rmt_tx.h>
#include <esp_adc/adc_continuous.h>

#include <array>
#include <atomic>
#include <memory>

namespace esphome::mo715 {

/// A fixed-length relay pulse on an RMT TX channel. The hardware ends the pulse
/// and holds the output low afterwards (eot_level = 0), even if the firmware hangs.
class RelayPulse {
 public:
  bool setup(uint8_t gpio, uint32_t duration_ms);
  bool start();
  /// Polls the channel; true while the pulse is running. Records the end time.
  bool active(uint32_t now);
  uint32_t end_ms() const { return this->end_ms_; }

 protected:
  static bool done_isr(rmt_channel_handle_t channel, const rmt_tx_done_event_data_t *data, void *arg);

  rmt_channel_handle_t channel_{nullptr};
  rmt_encoder_handle_t encoder_{nullptr};
  std::array<rmt_symbol_word_t, 8> symbols_{};
  size_t count_{0};
  bool running_{false};
  std::atomic<bool> done_{false};
  uint32_t end_ms_{0};
};

/// RMS values of the two current transformer channels from ADC1 continuous (DMA) mode.
class CurrentMeter {
 public:
  static constexpr uint32_t SAMPLE_RATE_HZ = 10000;  // total, 5 kHz per channel
  static constexpr uint32_t WINDOW = 500;            // samples per channel = 100 ms = 5 mains periods

  bool setup(uint8_t channel_open, uint8_t channel_close);
  /// Reads all pending data. true when a new window is complete.
  bool process();
  float rms_open_mv() const { return this->rms_mv_[0]; }
  float rms_close_mv() const { return this->rms_mv_[1]; }

 protected:
  struct Sum {
    int64_t s{0};
    int64_t q{0};
    uint32_t n{0};
  };
  adc_continuous_handle_t handle_{nullptr};
  uint8_t channel_[2]{0, 0};
  std::unique_ptr<uint16_t[]> lut_[2];  // raw value -> mV, from the eFuse calibration
  Sum sum_[2];
  float rms_mv_[2]{0.0f, 0.0f};
  uint8_t buffer_[1024];
};

enum Direction : uint8_t { DIR_NONE = 0, DIR_OPEN, DIR_CLOSE };

// MO715-HAT pin assignment.
static constexpr uint8_t GPIO_OPEN = 3;            // R24, Q2, K1 -> MO715 AUF
static constexpr uint8_t GPIO_CLOSE = 4;           // R25, Q3, K2 -> MO715 ZU
static constexpr gpio_num_t GPIO_BS = GPIO_NUM_5;  // R26, Q4, K3 -> MO715 BS (stop circuit)
static constexpr uint8_t ADC_CHANNEL_OPEN = 0;     // GPIO0, ADC1_CH0, T1
static constexpr uint8_t ADC_CHANNEL_CLOSE = 1;    // GPIO1, ADC1_CH1, T2

/// Motor run time OPEN from the lower end position until the bottom edge lifts off. Until
/// then the slats only unfold. Measured at the door, from the start of the motor current.
static constexpr uint32_t SLAT_LEAD_MS = 3900;
/// The door moves slower at the bottom than at the top, because the curtain roll on the shaft
/// grows. Opening y over the motor travel x after the slat lead: y = k * x + (1 - k) * x^2.
/// k follows from the measurement at the door: x = 10.75 %, opening 25 cm of 350 cm.
static constexpr float OPENING_CURVE_K = 0.624f;
/// Run-on from the stop at a target position until the motor stands still.
static constexpr uint32_t STOP_RUN_ON_MS = 200;

/// Calibration run: CLOSE into the end position, then OPEN and CLOSE with timing.
enum CalStep : uint8_t { CAL_OFF = 0, CAL_CLOSE1, CAL_OPEN, CAL_CLOSE2 };

struct CalibrationValues {
  uint32_t open_ms;
  uint32_t close_ms;
};

/// Reason of the last fault trip, empty without a fault.
struct FaultRecord {
  char text[48];
};

class Mo715Lock;
class Mo715FaultDetection;

class Mo715Cover : public cover::Cover, public Component {
 public:
  void setup() override;
  void loop() override;
  void dump_config() override;
  void on_safe_shutdown() override;
  float get_setup_priority() const override { return setup_priority::HARDWARE; }
  cover::CoverTraits get_traits() override;

  void set_pulse_duration(uint32_t ms) { this->pulse_duration_ = ms; }
  void set_relay_release_time(uint32_t ms) { this->release_time_ = ms; }
  void set_restart_delay(uint32_t ms) { this->restart_delay_ = ms; }
  void set_start_timeout(uint32_t ms) { this->start_timeout_ = ms; }
  void set_mv_per_ampere(float v) { this->mv_per_a_ = v; }
  void set_motor_threshold(float a) { this->threshold_ = a; }
  void set_max_current(float a) { this->max_current_ = a; }
  void set_travel_time_open(uint32_t ms) { this->travel_open_ms_ = ms; }
  void set_travel_time_close(uint32_t ms) { this->travel_close_ms_ = ms; }

  void set_current_open_sensor(sensor::Sensor *s) { this->current_open_sensor_ = s; }
  void set_current_close_sensor(sensor::Sensor *s) { this->current_close_sensor_ = s; }
  void set_last_run_time_sensor(sensor::Sensor *s) { this->last_run_time_sensor_ = s; }
  void set_motor_open_sensor(binary_sensor::BinarySensor *s) { this->motor_open_sensor_ = s; }
  void set_motor_close_sensor(binary_sensor::BinarySensor *s) { this->motor_close_sensor_ = s; }
  void set_limit_open_sensor(binary_sensor::BinarySensor *s) { this->limit_open_sensor_ = s; }
  void set_limit_closed_sensor(binary_sensor::BinarySensor *s) { this->limit_closed_sensor_ = s; }
  void set_lock_switch(Mo715Lock *s) { this->lock_switch_ = s; }
  void set_fault_detection_switch(Mo715FaultDetection *s) { this->fault_detection_switch_ = s; }

  void set_travel_time_open_sensor(sensor::Sensor *s) { this->travel_open_sensor_ = s; }
  void set_travel_time_close_sensor(sensor::Sensor *s) { this->travel_close_sensor_ = s; }
  void set_calibration_sensor(text_sensor::TextSensor *s) { this->cal_status_sensor_ = s; }
  void set_fault_sensor(text_sensor::TextSensor *s) { this->fault_sensor_ = s; }

  void set_lock(bool on);
  void set_fault_detection(bool on);
  void start_calibration();

 protected:
  void control(const cover::CoverCall &call) override;

  void move_(Direction d, optional<float> target);
  void stop_(uint32_t now);
  void write_bs_();
  void evaluate_window_(uint32_t now);
  void motor_on_(Direction d, uint32_t now);
  void motor_off_(uint32_t now);
  bool pulses_idle_(uint32_t now);
  void publish_(bool save);
  float slat_share_() const;
  float travel_from_position_(float position) const;
  void update_position_();
  void set_end_(Direction d, uint32_t now);
  bool mo715_in_run_time_(uint32_t now) const;
  void abort_calibration_(const char *reason);
  void calibration_step_done_(uint32_t duration_ms);
  void publish_calibration_(const char *status);
  void check_faults_(float current, uint32_t now);
  void trip_(const char *reason);
  void publish_fault_();

  // Configuration
  uint32_t pulse_duration_{220}, release_time_{50}, restart_delay_{600}, start_timeout_{6000};
  uint32_t travel_open_ms_{20000}, travel_close_ms_{20000};
  float mv_per_a_{49.9f}, threshold_{0.8f}, max_current_{2.0f};

  sensor::Sensor *current_open_sensor_{nullptr}, *current_close_sensor_{nullptr}, *last_run_time_sensor_{nullptr};
  binary_sensor::BinarySensor *motor_open_sensor_{nullptr}, *motor_close_sensor_{nullptr};
  binary_sensor::BinarySensor *limit_open_sensor_{nullptr}, *limit_closed_sensor_{nullptr};
  Mo715Lock *lock_switch_{nullptr};
  Mo715FaultDetection *fault_detection_switch_{nullptr};
  sensor::Sensor *travel_open_sensor_{nullptr}, *travel_close_sensor_{nullptr};
  text_sensor::TextSensor *cal_status_sensor_{nullptr}, *fault_sensor_{nullptr};

  RelayPulse pulse_open_, pulse_close_;
  CurrentMeter meter_;

  // State
  bool ready_{false};
  uint32_t setup_ms_{0};
  bool lock_{false};
  bool bs_hold_{false};
  uint32_t bs_start_ms_{0};
  bool motor_running_{false};
  Direction motor_direction_{DIR_NONE};
  uint32_t motor_start_ms_{0};
  uint32_t motor_off_ms_{0};
  bool stopped_by_bs_{false};
  // A detected end position that is not stored yet (see HOLDUP_MS).
  bool end_unsaved_{false};
  uint32_t end_detected_ms_{0};
  Direction pending_{DIR_NONE};
  uint32_t pending_ms_{0};
  Direction command_{DIR_NONE};
  uint32_t command_ms_{0};
  // Motor travel between the limit switches, 0 = down, 1 = up. The position shown follows
  // from it without the share in which the slats unfold, along the opening curve.
  float travel_{0.5f};
  optional<float> target_{};  // as motor travel
  uint32_t last_integration_ms_{0};
  uint32_t last_publish_ms_{0};
  float sum_open_a_{0}, sum_close_a_{0};
  uint32_t window_count_{0};
  uint32_t last_measurement_ms_{0};
  uint32_t last_current_ms_{0};
  // BS and MO715 run time
  bool bs_open_{false};
  uint32_t bs_released_ms_{0};
  bool run_time_active_{false};
  uint32_t run_time_start_ms_{0};
  // Calibration
  ESPPreferenceObject cal_pref_;
  bool calibrated_{false};
  CalStep cal_step_{CAL_OFF};
  uint32_t cal_start_ms_{0};
  bool cal_settling_{false};
  uint32_t cal_settling_ms_{0};
  uint32_t cal_duration_ms_{0};
  uint32_t cal_open_ms_{0};
  // Fault detection
  ESPPreferenceObject fault_pref_;
  FaultRecord fault_{};
  bool fault_detection_{false};
  uint32_t overcurrent_windows_{0};
};

class Mo715Lock : public switch_::Switch, public Parented<Mo715Cover> {
 protected:
  void write_state(bool state) override {
    this->parent_->set_lock(state);
    this->publish_state(state);
  }
};

class Mo715FaultDetection : public switch_::Switch, public Parented<Mo715Cover> {
 protected:
  void write_state(bool state) override {
    this->parent_->set_fault_detection(state);
    this->publish_state(state);
  }
};

class Mo715CalibrationButton : public button::Button, public Parented<Mo715Cover> {
 protected:
  void press_action() override { this->parent_->start_calibration(); }
};

}  // namespace esphome::mo715
