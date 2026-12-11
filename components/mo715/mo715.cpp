#include "mo715.h"

#include "esphome/core/log.h"

#include <esp_adc/adc_cali.h>
#include <esp_adc/adc_cali_scheme.h>

#include <cmath>
#include <cstdio>
#include <cstring>

namespace esphome::mo715 {

static const char *const TAG = "mo715";

// After an own stop, K3 holds the BS circuit open until the motor has been without
// current for BS_MOTOR_OFF_MS, and for at most BS_MAX_MS.
static constexpr uint32_t BS_MOTOR_OFF_MS = 200;
static constexpr uint32_t BS_MAX_MS = 10000;
// Pending commands expire after this time.
static constexpr uint32_t COMMAND_EXPIRY_MS = 15000;
// Current readings are published as averages over this interval.
static constexpr uint32_t CURRENT_INTERVAL_MS = 1000;
// While moving, the position is published at most this often.
static constexpr uint32_t POSITION_INTERVAL_MS = 500;
// Falling threshold of the motor detection relative to the rising one.
static constexpr float HYSTERESIS = 0.7f;
// A run that ends without an own stop this close to the end counts as reaching the end.
// Calibrated: measured on three doors, the computed travel missed the end by at most 0.93 %.
// Uncalibrated, the travel times from the YAML may be far off.
static constexpr float END_CAPTURE_RANGE = 0.05f;
static constexpr float END_CAPTURE_RANGE_UNCALIBRATED = 0.15f;
// This close to 0 % or 100 %, a motor that does not start towards the end is already there.
static constexpr float AT_END_RANGE = 0.015f;
// Position stored while the motor runs, like the MO715 after power-up.
static constexpr float POSITION_UNKNOWN = 0.5f;
// Without a new measurement window the measurement counts as failed.
static constexpr uint32_t MEASUREMENT_TIMEOUT_MS = 1000;
// Discard measurement windows after startup until CT_BIAS has settled.
static constexpr uint32_t SETTLING_TIME_MS = 1000;
// Fixed run time of the MO715. It holds its direction relay this long, even after the
// limit switch in the motor has cut off. Every operating command restarts it.
static constexpr uint32_t MO715_RUN_TIME_MS = 90000;
// Margin for the delayed start and the timer tolerance of the MO715.
static constexpr uint32_t RUN_TIME_MARGIN_MS = 5000;
// When the 24 V supply fails, the motor stops at once and its current ends like at the
// limit switch. The HAT keeps running on its buffer capacitor for up to 9 s (simulated with
// 15 mA at 3.3 V). End positions and calibration values from a run that ended without an
// own stop are only stored once the HAT has outlived this time.
static constexpr uint32_t HOLDUP_MS = 20000;
// Calibration: the motor must stand still this long after a run before it counts as
// an end position (short reversal within 1.2 s, supply failure see HOLDUP_MS).
static constexpr uint32_t CAL_SETTLE_MS = HOLDUP_MS;
static constexpr uint32_t CAL_MIN_MS = 2000;
static constexpr uint32_t CAL_MAX_MS = 88000;
// Preference version tag. Keep the value so stored calibrations stay valid.
static constexpr uint32_t CAL_VERSION = 0x4B414C31;  // "KAL1"
// Fault detection: the starting current is ignored for this long.
static constexpr uint32_t INRUSH_MS = 1000;
// This many consecutive measurement windows of 100 ms above max_current mean a blocked motor.
static constexpr uint32_t OVERCURRENT_WINDOWS = 5;
// A run may take this much longer than the calibrated travel time between the limit switches.
static constexpr float RUN_TIME_LIMIT = 1.2f;
static constexpr uint32_t FAULT_VERSION = 0x464C5431;  // "FLT1"

// ---------------------------------------------------------------- RelayPulse

bool RelayPulse::setup(uint8_t gpio, uint32_t duration_ms) {
  rmt_tx_channel_config_t cfg;
  memset(&cfg, 0, sizeof(cfg));
  cfg.clk_src = RMT_CLK_SRC_DEFAULT;
  cfg.resolution_hz = 1000000;  // 1 µs per tick
  cfg.gpio_num = static_cast<gpio_num_t>(gpio);
  cfg.mem_block_symbols = SOC_RMT_MEM_WORDS_PER_CHANNEL;
  cfg.trans_queue_depth = 1;
  cfg.flags.init_level = 0;  // idle level low from channel creation
  if (rmt_new_tx_channel(&cfg, &this->channel_) != ESP_OK)
    return false;

  rmt_tx_event_callbacks_t cbs{};
  cbs.on_trans_done = RelayPulse::done_isr;
  if (rmt_tx_register_event_callbacks(this->channel_, &cbs, this) != ESP_OK)
    return false;
  rmt_copy_encoder_config_t enc_cfg{};
  if (rmt_new_copy_encoder(&enc_cfg, &this->encoder_) != ESP_OK)
    return false;
  if (rmt_enable(this->channel_) != ESP_OK)
    return false;

  // The pulse consists of high halves only. Each half holds at most 32767 ticks.
  const uint32_t duration_us = duration_ms * 1000;
  uint32_t halves = (duration_us + 32766) / 32767;
  if (halves % 2)
    halves++;
  if (halves / 2 > this->symbols_.size())
    return false;
  const uint32_t base = duration_us / halves;
  uint32_t rest = duration_us - base * halves;
  this->count_ = halves / 2;
  for (size_t i = 0; i < this->count_; i++) {
    uint32_t d0 = base + (rest ? 1 : 0);
    if (rest)
      rest--;
    uint32_t d1 = base + (rest ? 1 : 0);
    if (rest)
      rest--;
    this->symbols_[i].level0 = 1;
    this->symbols_[i].duration0 = d0;
    this->symbols_[i].level1 = 1;
    this->symbols_[i].duration1 = d1;
  }
  return true;
}

bool RelayPulse::start() {
  if (this->running_ || this->channel_ == nullptr)
    return false;
  rmt_transmit_config_t tx;
  memset(&tx, 0, sizeof(tx));
  tx.loop_count = 0;
  tx.flags.eot_level = 0;
  tx.flags.queue_nonblocking = 1;
  this->done_.store(false);
  esp_err_t err = rmt_transmit(this->channel_, this->encoder_, this->symbols_.data(),
                               this->count_ * sizeof(rmt_symbol_word_t), &tx);
  if (err != ESP_OK) {
    ESP_LOGE(TAG, "rmt_transmit: %s", esp_err_to_name(err));
    return false;
  }
  this->running_ = true;
  return true;
}

bool RelayPulse::done_isr(rmt_channel_handle_t, const rmt_tx_done_event_data_t *, void *arg) {
  static_cast<RelayPulse *>(arg)->done_.store(true);
  return false;
}

bool RelayPulse::active(uint32_t now) {
  if (this->running_ && this->done_.load()) {
    this->running_ = false;
    this->end_ms_ = now;
  }
  return this->running_;
}

// ---------------------------------------------------------------- CurrentMeter

bool CurrentMeter::setup(uint8_t channel_open, uint8_t channel_close) {
  this->channel_[0] = channel_open;
  this->channel_[1] = channel_close;

  for (int i = 0; i < 2; i++) {
    adc_cali_handle_t cali = nullptr;
    adc_cali_curve_fitting_config_t cc{};
    cc.unit_id = ADC_UNIT_1;
    cc.chan = static_cast<adc_channel_t>(this->channel_[i]);
    cc.atten = ADC_ATTEN_DB_12;
    cc.bitwidth = ADC_BITWIDTH_12;
    if (adc_cali_create_scheme_curve_fitting(&cc, &cali) != ESP_OK) {
      ESP_LOGE(TAG, "ADC calibration missing in eFuse");
      return false;
    }
    this->lut_[i].reset(new uint16_t[4096]);
    for (int raw = 0; raw < 4096; raw++) {
      int mv = 0;
      adc_cali_raw_to_voltage(cali, raw, &mv);
      this->lut_[i][raw] = static_cast<uint16_t>(mv);
    }
    adc_cali_delete_scheme_curve_fitting(cali);
  }

  adc_continuous_handle_cfg_t hc{};
  hc.max_store_buf_size = 8192;
  hc.conv_frame_size = sizeof(this->buffer_);
  hc.flags.flush_pool = 1;  // on overflow drop old samples, keep new ones
  if (adc_continuous_new_handle(&hc, &this->handle_) != ESP_OK)
    return false;

  adc_digi_pattern_config_t pattern[2]{};
  for (int i = 0; i < 2; i++) {
    pattern[i].atten = ADC_ATTEN_DB_12;
    pattern[i].channel = this->channel_[i];
    pattern[i].unit = ADC_UNIT_1;
    pattern[i].bit_width = ADC_BITWIDTH_12;
  }
  adc_continuous_config_t cfg{};
  cfg.pattern_num = 2;
  cfg.adc_pattern = pattern;
  cfg.sample_freq_hz = SAMPLE_RATE_HZ;
  cfg.conv_mode = ADC_CONV_SINGLE_UNIT_1;
  cfg.format = ADC_DIGI_OUTPUT_FORMAT_TYPE2;
  if (adc_continuous_config(this->handle_, &cfg) != ESP_OK)
    return false;
  return adc_continuous_start(this->handle_) == ESP_OK;
}

bool CurrentMeter::process() {
  bool fresh = false;
  while (true) {
    uint32_t len = 0;
    esp_err_t err = adc_continuous_read(this->handle_, this->buffer_, sizeof(this->buffer_), &len, 0);
    if (err != ESP_OK || len == 0)
      break;
    for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= len; i += SOC_ADC_DIGI_RESULT_BYTES) {
      const auto *p = reinterpret_cast<const adc_digi_output_data_t *>(&this->buffer_[i]);
      if (p->type2.unit != 0)
        continue;
      int k;
      if (p->type2.channel == this->channel_[0]) {
        k = 0;
      } else if (p->type2.channel == this->channel_[1]) {
        k = 1;
      } else {
        continue;
      }
      const int32_t mv = this->lut_[k][p->type2.data & 0xFFF];
      Sum &s = this->sum_[k];
      s.s += mv;
      s.q += static_cast<int64_t>(mv) * mv;
      s.n++;
      if (k == 0 && s.n >= WINDOW) {
        // Window over whole mains periods: mean = CT_BIAS operating point, rest = AC component.
        for (int j = 0; j < 2; j++) {
          Sum &t = this->sum_[j];
          if (t.n > 0) {
            const double m = static_cast<double>(t.s) / t.n;
            const double v = static_cast<double>(t.q) / t.n - m * m;
            this->rms_mv_[j] = v > 0 ? static_cast<float>(std::sqrt(v)) : 0.0f;
          }
          t = Sum{};
        }
        fresh = true;
      }
    }
  }
  return fresh;
}

// ---------------------------------------------------------------- Mo715Cover

static const char *direction_text(Direction d) { return d == DIR_OPEN ? "OPEN" : "CLOSE"; }

void Mo715Cover::setup() {
  // BS low first: K3 de-energised, NC contact closed, MO715 ready to operate.
  gpio_set_level(GPIO_BS, 0);
  gpio_config_t bs{};
  bs.pin_bit_mask = 1ULL << GPIO_BS;
  bs.mode = GPIO_MODE_OUTPUT;
  bs.pull_up_en = GPIO_PULLUP_DISABLE;
  bs.pull_down_en = GPIO_PULLDOWN_DISABLE;
  bs.intr_type = GPIO_INTR_DISABLE;
  gpio_config(&bs);
  gpio_set_level(GPIO_BS, 0);

  if (!this->pulse_open_.setup(GPIO_OPEN, this->pulse_duration_) ||
      !this->pulse_close_.setup(GPIO_CLOSE, this->pulse_duration_)) {
    this->mark_failed(LOG_STR("RMT channels for OPEN/CLOSE not available"));
    return;
  }
  if (!this->meter_.setup(ADC_CHANNEL_OPEN, ADC_CHANNEL_CLOSE)) {
    this->mark_failed(LOG_STR("ADC DMA for current measurement not available"));
    return;
  }

  this->cal_pref_ = this->make_entity_preference<CalibrationValues>(CAL_VERSION);
  CalibrationValues c{};
  if (this->cal_pref_.load(&c) && c.open_ms >= CAL_MIN_MS && c.open_ms <= CAL_MAX_MS && c.close_ms >= CAL_MIN_MS &&
      c.close_ms <= CAL_MAX_MS) {
    this->travel_open_ms_ = c.open_ms;
    this->travel_close_ms_ = c.close_ms;
    this->calibrated_ = true;
  }

  this->fault_pref_ = this->make_entity_preference<FaultRecord>(FAULT_VERSION);
  if (!this->fault_pref_.load(&this->fault_))
    this->fault_ = {};
  this->fault_.text[sizeof(this->fault_.text) - 1] = '\0';

  auto restore = this->restore_state_();
  if (restore.has_value()) {
    restore->apply(this);
  } else {
    this->position = POSITION_UNKNOWN;
  }
  this->travel_ = this->travel_from_position_(this->position);
  // A stored end position is confirmed: motor_on_ invalidates it before the door leaves it.
  if (this->position != cover::COVER_CLOSED && this->position != cover::COVER_OPEN)
    this->update_position_();
  this->current_operation = cover::COVER_OPERATION_IDLE;
  const uint32_t now = millis();
  this->setup_ms_ = now;
  this->motor_off_ms_ = now;
  this->bs_released_ms_ = now;
  this->last_measurement_ms_ = now;
  this->last_integration_ms_ = now;
  // After a reboot the MO715 may still be within its run time.
  this->run_time_active_ = true;
  this->run_time_start_ms_ = now;
  if (this->lock_switch_ != nullptr) {
    const bool on = this->lock_switch_->get_initial_state_with_restore_mode().value_or(false);
    this->set_lock(on);
    this->lock_switch_->publish_state(on);
  }
  if (this->fault_detection_switch_ != nullptr) {
    const bool on = this->fault_detection_switch_->get_initial_state_with_restore_mode().value_or(true);
    this->set_fault_detection(on);
    this->fault_detection_switch_->publish_state(on);
  }
  this->ready_ = true;
  this->publish_(false);
  this->publish_calibration_(this->calibrated_ ? "calibrated" : "not calibrated");
  this->publish_fault_();
}

void Mo715Cover::on_safe_shutdown() {
  // Planned restart (OTA, restart button): the supply is there, store the end position.
  if (this->end_unsaved_) {
    this->end_unsaved_ = false;
    this->publish_(true);
  }
}

void Mo715Cover::dump_config() {
  ESP_LOGCONFIG(TAG,
                "MO715-HAT:\n"
                "  OPEN: GPIO%u, CLOSE: GPIO%u (RMT, pulse %" PRIu32 " ms), BS: GPIO%u\n"
                "  Current OPEN: ADC1_CH%u, current CLOSE: ADC1_CH%u, %.1f mV/A, threshold %.2f A, maximum %.2f A\n"
                "  Travel time OPEN %" PRIu32 " ms, CLOSE %" PRIu32 " ms (%s), slat lead %" PRIu32 " ms",
                GPIO_OPEN, GPIO_CLOSE, this->pulse_duration_, static_cast<unsigned>(GPIO_BS), ADC_CHANNEL_OPEN,
                ADC_CHANNEL_CLOSE, this->mv_per_a_, this->threshold_, this->max_current_, this->travel_open_ms_,
                this->travel_close_ms_, this->calibrated_ ? "calibrated" : "default from YAML", SLAT_LEAD_MS);
  LOG_COVER("  ", "Cover", this);
}

cover::CoverTraits Mo715Cover::get_traits() {
  cover::CoverTraits t;
  t.set_supports_position(true);
  t.set_supports_stop(true);
  t.set_supports_toggle(false);
  t.set_is_assumed_state(false);
  return t;
}

void Mo715Cover::control(const cover::CoverCall &call) {
  if (!this->ready_)
    return;
  // Every operating command ends a running calibration.
  if (this->cal_step_ != CAL_OFF)
    this->abort_calibration_("operating command");
  if (call.get_stop()) {
    this->target_.reset();
    this->pending_ = DIR_NONE;
    this->stop_(millis());
    return;
  }
  if (call.get_position().has_value()) {
    const float p = *call.get_position();
    if (p >= cover::COVER_OPEN) {
      this->move_(DIR_OPEN, {});
    } else if (p <= cover::COVER_CLOSED) {
      this->move_(DIR_CLOSE, {});
    } else if (p > this->position + 0.02f) {
      this->move_(DIR_OPEN, this->travel_from_position_(p));
    } else if (p < this->position - 0.02f) {
      this->move_(DIR_CLOSE, this->travel_from_position_(p));
    }
  }
}

bool Mo715Cover::mo715_in_run_time_(uint32_t now) const {
  return this->run_time_active_ && now - this->run_time_start_ms_ < MO715_RUN_TIME_MS + RUN_TIME_MARGIN_MS;
}

void Mo715Cover::move_(Direction d, optional<float> target) {
  if (this->lock_) {
    ESP_LOGW(TAG, "Lock active, command %s discarded", direction_text(d));
    return;
  }
  const uint32_t now = millis();
  if (this->motor_running_ && this->motor_direction_ == d && !this->bs_hold_) {
    this->target_ = target;
    return;
  }
  // If the motor runs in the opposite direction or the MO715 may still be within its
  // run time, stop via BS first. The direction pulse then always hits an idle controller.
  if (this->motor_running_ || this->mo715_in_run_time_(now))
    this->stop_(now);
  this->target_ = target;
  this->pending_ = d;
  this->pending_ms_ = now;
}

void Mo715Cover::stop_(uint32_t now) {
  if (!this->bs_hold_)
    this->bs_start_ms_ = now;
  this->bs_hold_ = true;
  if (this->motor_running_)
    this->stopped_by_bs_ = true;
  this->write_bs_();
}

void Mo715Cover::set_lock(bool on) {
  this->lock_ = on;
  if (on) {
    if (this->cal_step_ != CAL_OFF)
      this->abort_calibration_("lock");
    this->pending_ = DIR_NONE;
    this->target_.reset();
    if (this->motor_running_)
      this->stopped_by_bs_ = true;
  } else if (this->fault_.text[0] != '\0') {
    // Releasing the lock acknowledges the fault.
    this->fault_ = {};
    this->fault_pref_.save(&this->fault_);
    this->publish_fault_();
  }
  this->write_bs_();
  ESP_LOGI(TAG, "Lock %s", on ? "on: BS open" : "off");
}

void Mo715Cover::write_bs_() {
  const bool open = this->lock_ || this->bs_hold_;
  if (open) {
    this->run_time_active_ = false;  // BS stops the MO715
  } else if (this->bs_open_) {
    this->bs_released_ms_ = millis();
  }
  this->bs_open_ = open;
  gpio_set_level(GPIO_BS, open ? 1 : 0);
}

bool Mo715Cover::pulses_idle_(uint32_t now) {
  const bool o = this->pulse_open_.active(now);
  const bool c = this->pulse_close_.active(now);
  if (o || c)
    return false;
  // The contact of the last pulsed relay must be reliably open.
  return now - this->pulse_open_.end_ms() >= this->release_time_ &&
         now - this->pulse_close_.end_ms() >= this->release_time_;
}

// ---------------------------------------------------------------- Calibration

void Mo715Cover::start_calibration() {
  if (!this->ready_)
    return;
  if (this->lock_) {
    this->publish_calibration_("aborted: lock active");
    return;
  }
  ESP_LOGI(TAG, "Calibration: CLOSE, OPEN, CLOSE");
  this->cal_step_ = CAL_CLOSE1;
  this->cal_start_ms_ = millis();
  this->cal_settling_ = false;
  this->cal_open_ms_ = 0;
  this->publish_calibration_("1/3: closing into end position");
  this->move_(DIR_CLOSE, {});
}

void Mo715Cover::abort_calibration_(const char *reason) {
  ESP_LOGW(TAG, "Calibration aborted: %s", reason);
  this->cal_step_ = CAL_OFF;
  this->cal_settling_ = false;
  this->pending_ = DIR_NONE;
  this->stop_(millis());
  std::string text = "aborted: ";
  text += reason;
  this->publish_calibration_(text.c_str());
}

void Mo715Cover::calibration_step_done_(uint32_t duration_ms) {
  switch (this->cal_step_) {
    case CAL_CLOSE1:
      this->set_end_(DIR_CLOSE, millis());
      this->cal_step_ = CAL_OPEN;
      this->publish_calibration_("2/3: opening, measuring travel time OPEN");
      this->move_(DIR_OPEN, {});
      break;
    case CAL_OPEN:
      this->set_end_(DIR_OPEN, millis());
      this->cal_open_ms_ = duration_ms;
      this->cal_step_ = CAL_CLOSE2;
      this->publish_calibration_("3/3: closing, measuring travel time CLOSE");
      this->move_(DIR_CLOSE, {});
      break;
    case CAL_CLOSE2: {
      this->set_end_(DIR_CLOSE, millis());
      CalibrationValues c{this->cal_open_ms_, duration_ms};
      this->travel_open_ms_ = c.open_ms;
      this->travel_close_ms_ = c.close_ms;
      this->calibrated_ = true;
      this->cal_step_ = CAL_OFF;
      if (!this->cal_pref_.save(&c))
        ESP_LOGE(TAG, "Calibration values could not be saved");
      global_preferences->sync();
      ESP_LOGI(TAG, "Calibrated: OPEN %.1f s, CLOSE %.1f s", c.open_ms / 1000.0f, c.close_ms / 1000.0f);
      this->publish_calibration_("calibrated");
      break;
    }
    default:
      break;
  }
  this->publish_(true);
}

void Mo715Cover::publish_calibration_(const char *status) {
  if (this->cal_status_sensor_ != nullptr)
    this->cal_status_sensor_->publish_state(status);
  if (this->travel_open_sensor_ != nullptr)
    this->travel_open_sensor_->publish_state(this->travel_open_ms_ / 1000.0f);
  if (this->travel_close_sensor_ != nullptr)
    this->travel_close_sensor_->publish_state(this->travel_close_ms_ / 1000.0f);
}

// ---------------------------------------------------------------- Fault detection

void Mo715Cover::set_fault_detection(bool on) {
  this->fault_detection_ = on;
  this->overcurrent_windows_ = 0;
  ESP_LOGI(TAG, "Fault detection %s", ONOFF(on));
}

void Mo715Cover::check_faults_(float current, uint32_t now) {
  if (!this->fault_detection_ || this->lock_)
    return;
  const uint32_t duration_ms = now - this->motor_start_ms_;
  const char *direction = direction_text(this->motor_direction_);
  char reason[sizeof(FaultRecord::text)];

  // A blocked motor draws more than the running current.
  if (duration_ms >= INRUSH_MS && current > this->max_current_) {
    this->overcurrent_windows_++;
  } else {
    this->overcurrent_windows_ = 0;
  }
  if (this->overcurrent_windows_ >= OVERCURRENT_WINDOWS) {
    snprintf(reason, sizeof(reason), "motor blocked: %.2f A %s", current, direction);
    this->trip_(reason);
    return;
  }

  // The limit switch should have cut off long ago: motor does not move the door or limit
  // switch defective. A calibration run has its own limit, the travel time may have changed.
  const uint32_t travel_ms = this->motor_direction_ == DIR_OPEN ? this->travel_open_ms_ : this->travel_close_ms_;
  if (this->calibrated_ && this->cal_step_ == CAL_OFF && duration_ms > travel_ms * RUN_TIME_LIMIT) {
    snprintf(reason, sizeof(reason), "run time exceeded: %.1f s %s", duration_ms / 1000.0f, direction);
    this->trip_(reason);
  }
}

void Mo715Cover::trip_(const char *reason) {
  ESP_LOGE(TAG, "Fault, setting lock: %s", reason);
  this->fault_ = {};
  strncpy(this->fault_.text, reason, sizeof(this->fault_.text) - 1);
  // The schema only allows the fault detection together with the lock switch.
  this->lock_switch_->turn_on();
  this->publish_fault_();
  // Lock and reason must survive a power failure right after the fault.
  this->fault_pref_.save(&this->fault_);
  global_preferences->sync();
}

void Mo715Cover::publish_fault_() {
  if (this->fault_sensor_ != nullptr)
    this->fault_sensor_->publish_state(this->fault_.text[0] != '\0' ? this->fault_.text : "none");
}

// ---------------------------------------------------------------- Motor state

void Mo715Cover::motor_on_(Direction d, uint32_t now) {
  this->motor_running_ = true;
  this->motor_direction_ = d;
  this->motor_start_ms_ = now;
  this->overcurrent_windows_ = 0;
  this->last_integration_ms_ = now;
  // A stop before the current was detected also counts as an own stop.
  this->stopped_by_bs_ = this->bs_open_;
  // The MO715 is running; its run time started at the latest now.
  if (!this->run_time_active_) {
    this->run_time_active_ = true;
    this->run_time_start_ms_ = now;
  }
  this->current_operation = d == DIR_OPEN ? cover::COVER_OPERATION_OPENING : cover::COVER_OPERATION_CLOSING;
  if (this->motor_open_sensor_ != nullptr)
    this->motor_open_sensor_->publish_state(d == DIR_OPEN);
  if (this->motor_close_sensor_ != nullptr)
    this->motor_close_sensor_->publish_state(d == DIR_CLOSE);
  ESP_LOGI(TAG, "Motor running %s", direction_text(d));
  this->publish_(false);
  // After a restart during the run the old position must not come back.
  this->end_unsaved_ = false;
  cover::CoverRestoreState unknown{};
  unknown.position = POSITION_UNKNOWN;
  this->rtc_.save(&unknown);
  global_preferences->sync();

  if (this->cal_step_ != CAL_OFF) {
    const Direction expected = this->cal_step_ == CAL_OPEN ? DIR_OPEN : DIR_CLOSE;
    if (this->cal_settling_) {
      this->abort_calibration_("motor restarted after the end position (obstacle, short reversal?)");
    } else if (d != expected) {
      this->abort_calibration_("motor running in opposite direction");
    }
  }
}

void Mo715Cover::motor_off_(uint32_t now) {
  const Direction d = this->motor_direction_;
  this->motor_running_ = false;
  this->motor_direction_ = DIR_NONE;
  this->motor_off_ms_ = now;
  const uint32_t duration_ms = now - this->motor_start_ms_;

  // End position from the motor current: the current ends without an own stop, and the
  // run time matches the calibrated travel time. Then the limit switch in the motor has
  // cut off. 0 % and 100 % only stand for end positions confirmed this way.
  const bool ended_by_itself = !this->stopped_by_bs_ && !this->lock_;
  const float range = this->calibrated_ ? END_CAPTURE_RANGE : END_CAPTURE_RANGE_UNCALIBRATED;
  const bool at_open = ended_by_itself && d == DIR_OPEN && this->travel_ >= 1.0f - range;
  const bool at_closed = ended_by_itself && d == DIR_CLOSE && this->travel_ <= range;
  this->update_position_();
  if (at_open || at_closed) {
    // A supply failure ends the current the same way. Until the HAT has outlived it,
    // the position from the run time stays in flash.
    cover::CoverRestoreState run_time{};
    run_time.position = this->position;
    this->rtc_.save(&run_time);
    this->set_end_(at_open ? DIR_OPEN : DIR_CLOSE, now);
  }
  this->current_operation = cover::COVER_OPERATION_IDLE;
  if (this->motor_open_sensor_ != nullptr)
    this->motor_open_sensor_->publish_state(false);
  if (this->motor_close_sensor_ != nullptr)
    this->motor_close_sensor_->publish_state(false);
  if (this->last_run_time_sensor_ != nullptr)
    this->last_run_time_sensor_->publish_state(duration_ms / 1000.0f);
  ESP_LOGI(TAG, "Motor off after %.1f s, position %.0f %%", duration_ms / 1000.0f, this->position * 100.0f);
  if (this->pending_ == DIR_NONE)
    this->target_.reset();

  // A run that started before the calibration and was stopped for it is not a calibration run.
  const bool before_cal = now - this->motor_start_ms_ > now - this->cal_start_ms_;
  if (this->cal_step_ != CAL_OFF && !(this->stopped_by_bs_ && before_cal)) {
    if (this->stopped_by_bs_) {
      this->abort_calibration_("run was stopped");
    } else if (duration_ms >= CAL_MAX_MS) {
      this->abort_calibration_("MO715 run time limit (90 s) instead of limit switch");
    } else if (this->cal_step_ != CAL_CLOSE1 && duration_ms < CAL_MIN_MS) {
      this->abort_calibration_("run shorter than 2 s");
    } else {
      // The end position only counts after a settling time; a short reversal aborts.
      this->cal_settling_ = true;
      this->cal_settling_ms_ = now;
      this->cal_duration_ms_ = duration_ms;
    }
  }
  this->publish_(true);
  global_preferences->sync();
}

void Mo715Cover::evaluate_window_(uint32_t now) {
  this->last_measurement_ms_ = now;
  // CT_BIAS only settles 136 ms after power-up; the ramp would be measured as AC component.
  if (now - this->setup_ms_ < SETTLING_TIME_MS)
    return;
  const float o = this->meter_.rms_open_mv() / this->mv_per_a_;
  const float c = this->meter_.rms_close_mv() / this->mv_per_a_;
  this->sum_open_a_ += o;
  this->sum_close_a_ += c;
  this->window_count_++;

  const float largest = std::max(o, c);
  if (!this->motor_running_ && largest > this->threshold_) {
    Direction d;
    if (this->command_ != DIR_NONE) {
      // Own command: direction known, even if the motor capacitor feeds both wires.
      d = this->command_;
      this->command_ = DIR_NONE;
    } else {
      d = o >= c ? DIR_OPEN : DIR_CLOSE;
      ESP_LOGI(TAG, "Run without own command (remote, push button), %.2f A / %.2f A", o, c);
    }
    this->motor_on_(d, now);
  } else if (this->motor_running_ && largest < this->threshold_ * HYSTERESIS) {
    this->motor_off_(now);
  } else if (this->motor_running_) {
    this->check_faults_(largest, now);
  }
}

float Mo715Cover::slat_share_() const {
  return std::min(0.5f, SLAT_LEAD_MS / static_cast<float>(this->travel_open_ms_));
}

float Mo715Cover::travel_from_position_(float position) const {
  // 0 % is the confirmed lower end position with the slats folded.
  if (position <= cover::COVER_CLOSED)
    return 0.0f;
  // Inverse of the opening curve
  const float k = OPENING_CURVE_K;
  const float x = (std::sqrt(k * k + 4.0f * (1.0f - k) * position) - k) / (2.0f * (1.0f - k));
  const float slats = this->slat_share_();
  return slats + x * (1.0f - slats);
}

void Mo715Cover::set_end_(Direction d, uint32_t now) {
  this->travel_ = d == DIR_OPEN ? 1.0f : 0.0f;
  this->position = d == DIR_OPEN ? cover::COVER_OPEN : cover::COVER_CLOSED;
  // Stored only after HOLDUP_MS, so that a supply failure leaves no end position behind.
  this->end_unsaved_ = true;
  this->end_detected_ms_ = now;
}

void Mo715Cover::update_position_() {
  // While the slats unfold or fold, the bottom edge stays on the floor: 1 %.
  // 0 % and 100 % are reserved for confirmed end positions.
  const float slats = this->slat_share_();
  const float x = std::max(0.0f, (this->travel_ - slats) / (1.0f - slats));
  this->position = clamp(x * (OPENING_CURVE_K + (1.0f - OPENING_CURVE_K) * x), 0.01f, 0.99f);
}

void Mo715Cover::publish_(bool save) {
  this->last_publish_ms_ = millis();
  this->publish_state(save && !this->end_unsaved_);
  const bool idle = !this->motor_running_;
  if (this->limit_open_sensor_ != nullptr)
    this->limit_open_sensor_->publish_state(idle && this->position == cover::COVER_OPEN);
  if (this->limit_closed_sensor_ != nullptr)
    this->limit_closed_sensor_->publish_state(idle && this->position == cover::COVER_CLOSED);
}

void Mo715Cover::loop() {
  if (!this->ready_)
    return;
  const uint32_t now = millis();

  if (this->meter_.process())
    this->evaluate_window_(now);
  if (now - this->last_measurement_ms_ > MEASUREMENT_TIMEOUT_MS) {
    this->status_set_warning(LOG_STR("current measurement delivers no values"));
    if (this->cal_step_ != CAL_OFF)
      this->abort_calibration_("current measurement delivers no values");
  } else {
    this->status_clear_warning();
  }

  // Motor travel and position from the run time
  if (this->motor_running_) {
    const uint32_t dt = now - this->last_integration_ms_;
    if (this->motor_direction_ == DIR_OPEN) {
      this->travel_ = std::min(1.0f, this->travel_ + dt / static_cast<float>(this->travel_open_ms_));
    } else {
      this->travel_ = std::max(0.0f, this->travel_ - dt / static_cast<float>(this->travel_close_ms_));
    }
    this->update_position_();
    if (this->target_.has_value() && this->pending_ == DIR_NONE &&
        ((this->motor_direction_ == DIR_OPEN &&
          this->travel_ + STOP_RUN_ON_MS / static_cast<float>(this->travel_open_ms_) >= *this->target_) ||
         (this->motor_direction_ == DIR_CLOSE &&
          this->travel_ - STOP_RUN_ON_MS / static_cast<float>(this->travel_close_ms_) <= *this->target_))) {
      this->target_.reset();
      this->stop_(now);
    }
    if (now - this->last_publish_ms_ >= POSITION_INTERVAL_MS)
      this->publish_(false);
  }
  this->last_integration_ms_ = now;

  // Own stop: hold BS open until both pulses are over and the motor stands still.
  const bool idle = this->pulses_idle_(now);
  if (this->bs_hold_) {
    const uint32_t held = now - this->bs_start_ms_;
    const bool motor_stopped = !this->motor_running_ && now - this->motor_off_ms_ >= BS_MOTOR_OFF_MS;
    if (held >= this->pulse_duration_ && idle && motor_stopped) {
      this->bs_hold_ = false;
      this->write_bs_();
    } else if (held >= BS_MAX_MS) {
      ESP_LOGE(TAG, "Motor current flowing despite open BS circuit");
      if (this->fault_detection_ && !this->lock_ && this->motor_running_)
        this->trip_("motor does not stop");
      this->bs_hold_ = false;
      this->write_bs_();
    }
  }

  // Send the pending command as soon as MO715 and relays are ready. The restart delay
  // applies from the motor stop and from closing BS.
  if (this->pending_ != DIR_NONE) {
    if (now - this->pending_ms_ > COMMAND_EXPIRY_MS) {
      ESP_LOGW(TAG, "Command discarded, MO715 not ready");
      this->pending_ = DIR_NONE;
      this->target_.reset();
      if (this->cal_step_ != CAL_OFF)
        this->abort_calibration_("MO715 not ready");
    } else if (this->motor_running_ || this->mo715_in_run_time_(now)) {
      // Started meanwhile without an own command (remote, push button): stop via BS first.
      this->stop_(now);
    } else if (!this->lock_ && !this->bs_hold_ && idle &&
               now - this->motor_off_ms_ >= this->restart_delay_ && now - this->bs_released_ms_ >= this->restart_delay_) {
      const Direction d = this->pending_;
      RelayPulse &pulse = d == DIR_OPEN ? this->pulse_open_ : this->pulse_close_;
      if (pulse.start()) {
        ESP_LOGI(TAG, "Pulse %s", direction_text(d));
        this->command_ = d;
        this->command_ms_ = now;
        this->run_time_active_ = true;
        this->run_time_start_ms_ = now;
      } else {
        this->target_.reset();
        if (this->cal_step_ != CAL_OFF)
          this->abort_calibration_("relay pulse could not be sent");
      }
      this->pending_ = DIR_NONE;
    }
  }

  // MO715 did not start (BS, light barrier, safety edge, end position, fault).
  if (this->command_ != DIR_NONE && !this->motor_running_ && now - this->command_ms_ > this->start_timeout_) {
    const Direction d = this->command_;
    this->command_ = DIR_NONE;
    this->target_.reset();
    if (this->cal_step_ == CAL_CLOSE1 && d == DIR_CLOSE) {
      // The door was already in the lower end position; the limit switch does not start the motor.
      ESP_LOGI(TAG, "Calibration: no motor current on CLOSE, door is down");
      this->calibration_step_done_(0);
    } else {
      ESP_LOGW(TAG, "No motor current after pulse %s", direction_text(d));
      const bool at_end =
          d == DIR_OPEN ? this->position > 1.0f - AT_END_RANGE : this->position < AT_END_RANGE;
      // Only without a stop since the pulse and with a working current measurement
      const bool stopped = this->bs_open_ || now - this->bs_released_ms_ <= now - this->command_ms_;
      if (this->cal_step_ != CAL_OFF) {
        this->abort_calibration_("no motor current after the pulse");
      } else if (at_end && !stopped && now - this->last_measurement_ms_ <= MEASUREMENT_TIMEOUT_MS) {
        ESP_LOGI(TAG, "Limit switch %s is open, end position confirmed", direction_text(d));
        this->set_end_(d, now);
        this->publish_(false);
      }
    }
  }

  // The HAT has outlived a possible supply failure: store the end position.
  if (this->end_unsaved_ && now - this->end_detected_ms_ >= HOLDUP_MS) {
    this->end_unsaved_ = false;
    this->publish_(true);
    global_preferences->sync();
  }

  // Calibration: accept the end position after the settling time.
  if (this->cal_settling_ && !this->motor_running_ && now - this->cal_settling_ms_ >= CAL_SETTLE_MS) {
    this->cal_settling_ = false;
    this->calibration_step_done_(this->cal_duration_ms_);
  }

  // Current readings
  if (this->window_count_ > 0 && now - this->last_current_ms_ >= CURRENT_INTERVAL_MS) {
    if (this->current_open_sensor_ != nullptr)
      this->current_open_sensor_->publish_state(this->sum_open_a_ / this->window_count_);
    if (this->current_close_sensor_ != nullptr)
      this->current_close_sensor_->publish_state(this->sum_close_a_ / this->window_count_);
    this->sum_open_a_ = this->sum_close_a_ = 0;
    this->window_count_ = 0;
    this->last_current_ms_ = now;
  }
}

}  // namespace esphome::mo715
