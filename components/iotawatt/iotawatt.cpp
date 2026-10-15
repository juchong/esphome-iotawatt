#include "iotawatt.h"
#include "esphome/core/log.h"
#include "esphome/core/application.h"
#include <cmath>
#include <algorithm>
#include <cstdio>
#include "esp_timer.h"
#include "driver/gpio.h"
#include "soc/spi_struct.h"
#include "hal/gpio_ll.h"
#include <esp_cpu.h>

#define CYCLES_PER_US 240

namespace esphome {
namespace iotawatt {

static const char *TAG = "iotawatt";
static constexpr size_t MAX_SAMPLES = 10000;
static constexpr uint32_t STALE_SAMPLE_TIMEOUT_MS = 15000;

enum SampleFailureReason : uint8_t {
  SAMPLE_FAILURE_NONE = 0,
  SAMPLE_FAILURE_VT_SIGNAL,
  SAMPLE_FAILURE_TIMEOUT,
  SAMPLE_FAILURE_BUFFER_OVERRUN,
  SAMPLE_FAILURE_CROSSINGS,
  SAMPLE_FAILURE_SAMPLE_COUNT,
  SAMPLE_FAILURE_HALF_CYCLE_BALANCE,
  SAMPLE_FAILURE_FREQUENCY,
  SAMPLE_FAILURE_VOLTAGE,
};

static const char *sample_failure_to_string(uint8_t reason) {
  switch (reason) {
    case SAMPLE_FAILURE_NONE:
      return "awaiting first sample";
    case SAMPLE_FAILURE_VT_SIGNAL:
      return "VT signal missing";
    case SAMPLE_FAILURE_TIMEOUT:
      return "sampling timeout";
    case SAMPLE_FAILURE_BUFFER_OVERRUN:
      return "sample buffer overrun";
    case SAMPLE_FAILURE_CROSSINGS:
      return "invalid VT crossings";
    case SAMPLE_FAILURE_SAMPLE_COUNT:
      return "low sample count";
    case SAMPLE_FAILURE_HALF_CYCLE_BALANCE:
      return "unbalanced VT half-cycles";
    case SAMPLE_FAILURE_FREQUENCY:
      return "invalid VT frequency";
    case SAMPLE_FAILURE_VOLTAGE:
      return "invalid VT voltage";
    default:
      return "unknown sampling error";
  }
}

struct SampleCycleResult {
  bool success{false};
  bool low_quality{false};
  float v_rms{0.0f};
  float i_rms{0.0f};
  float real_power{0.0f};
  float pf{0.0f};
  float frequency{60.0f};
  int samples{0};
  uint16_t vt_offset{2048};
  uint16_t ct_offset{2048};
  uint8_t failure_reason{SAMPLE_FAILURE_NONE};
};

// SPI Configuration
#define SPI_HOST_0 SPI2_HOST // Shared SPI bus for both ADCs
#define SPI_CLOCK_SPEED_HZ 2000000 // 2MHz

void IoTaWattComponent::setup() {
  ESP_LOGI(TAG, "Setting up IoTaWatt (Single SPI bus)...");

  // --- Initialize SPI Bus 0 (ADC0) ---
  spi_bus_config_t buscfg0 = {};
  buscfg0.mosi_io_num = this->mosi_pin_->get_pin();
  buscfg0.miso_io_num = this->miso_pin_->get_pin();
  buscfg0.sclk_io_num = this->clk_pin_->get_pin();
  buscfg0.quadwp_io_num = -1;
  buscfg0.quadhd_io_num = -1;
  buscfg0.max_transfer_sz = 0;

  esp_err_t ret = spi_bus_initialize(SPI_HOST_0, &buscfg0, SPI_DMA_DISABLED);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to init SPI0: %d", ret);
    this->mark_failed();
    return;
  }

  // Initialize CS Pins
  this->cs_pin_0_->setup();
  this->cs_pin_1_->setup();
  this->cs_pin_0_->digital_write(true); // Deselect
  this->cs_pin_1_->digital_write(true); // Deselect

  // --- Add Device 0 (ADC0) ---
  spi_device_interface_config_t devcfg = {};
  devcfg.clock_speed_hz = SPI_CLOCK_SPEED_HZ;
  devcfg.mode = 0;
  devcfg.spics_io_num = -1; // Manual CS
  devcfg.queue_size = 1;
  
  ret = spi_bus_add_device(SPI_HOST_0, &devcfg, &spi_device_0_);
  if (ret != ESP_OK) {
    ESP_LOGE(TAG, "Failed to add SPI device 0: %d", ret);
    this->mark_failed();
    return;
  }

  // Initialize Channel Data
  channel_data_.resize(15); // Max 15 channels
  health_mux_ = portMUX_INITIALIZER_UNLOCKED;
  for (auto &data : channel_data_) {
    data.v_rms = 0;
    data.i_rms = 0;
    data.active_power = 0;
    data.pf = 0;
    data.frequency = 0;
    data.count = 0;
    data.last_success_ms = 0;
    data.consecutive_failures = 0;
    data.stale_reported = false;
    data.mux = portMUX_INITIALIZER_UNLOCKED;
  }

  // Start Sampling Task on Core 1 - run highest priority to make sure nothing interrupts sampling
  BaseType_t task_result = xTaskCreatePinnedToCore(
      sampling_task, "iotawatt_task", 8192, this, configMAX_PRIORITIES - 1, &task_handle_, 1);
  if (task_result != pdPASS) {
    ESP_LOGE(TAG, "Failed to create sampling task: %d", task_result);
    task_handle_ = nullptr;
    this->mark_failed();
  }
}

void IoTaWattComponent::add_input_vt(uint8_t channel, std::string name, float cal, float phase, bool reverse, sensor::Sensor *voltage_sensor, sensor::Sensor *frequency_sensor, const std::vector<float>& p50, const std::vector<float>& p60) {
  InputConfig input;
  input.channel = channel;
  input.name = name;
  input.type = INPUT_TYPE_VT;
  input.cal = cal;
  input.phase = phase;
  input.reverse = reverse;
  input.vphase = 0.0f;
  input.phase_table.p50 = p50;
  input.phase_table.p60 = p60;
  input.phase_table.base_phase = phase;
  input.voltage_sensor = voltage_sensor;
  input.frequency_sensor = frequency_sensor;
  
  // Precalculate SPI values (19-bit transaction, starts with bit 7 of Byte 0)
  input.cs_mask = (1 << this->cs_pin_0_->get_pin()); // VT is always on ADC0
  input.data_word = 0xC0 | ((input.channel % 8) << 3);

  inputs_.push_back(input);
}

void IoTaWattComponent::add_input_ct(uint8_t channel, std::string name, float cal, float phase, bool reverse, bool double_input, float vphase, sensor::Sensor *power_sensor, sensor::Sensor *current_sensor, sensor::Sensor *pf_sensor, const std::vector<float>& p50, const std::vector<float>& p60) {
  InputConfig input;
  input.channel = channel;
  input.name = name;
  input.type = INPUT_TYPE_CT;
  input.cal = cal;
  input.phase = phase;
  input.reverse = reverse;
  input.double_input = double_input;
  input.vphase = vphase;
  input.phase_table.p50 = p50;
  input.phase_table.p60 = p60;
  input.phase_table.base_phase = phase;
  input.power_sensor = power_sensor;
  input.current_sensor = current_sensor;
  input.pf_sensor = pf_sensor;

  // Precalculate SPI values (19-bit transaction, starts with bit 7 of Byte 0)
  input.cs_mask = (1 << ((input.channel < 8) ? this->cs_pin_0_->get_pin() : this->cs_pin_1_->get_pin()));
  uint8_t chan = input.channel >= 8 ? input.channel - 7 : input.channel;
  input.data_word = 0xC0 | (chan << 3);

  inputs_.push_back(input);
}

void IoTaWattComponent::update() {
  uint32_t now = millis();
  uint32_t stale_channels = 0;
  uint32_t oldest_age_ms = 0;
  bool all_channels_have_data = true;

  for (const auto &input : inputs_) {
    if (input.channel >= channel_data_.size()) continue;

    ChannelData &data = channel_data_[input.channel];
    
    portENTER_CRITICAL(&data.mux);
    float v = data.v_rms;
    float i = data.i_rms;
    float p = data.active_power;
    float pf = data.pf;
    float freq = data.frequency;
    uint32_t c = data.count;
    uint32_t last_success_ms = data.last_success_ms;
    uint32_t consecutive_failures = data.consecutive_failures;
    bool stale = c == 0 || (now - last_success_ms) > STALE_SAMPLE_TIMEOUT_MS;
    bool stale_changed = stale != data.stale_reported;
    data.stale_reported = stale;
    portEXIT_CRITICAL(&data.mux);

    uint32_t age_ms = c == 0 ? 0 : now - last_success_ms;
    if (c == 0) {
      all_channels_have_data = false;
    } else {
      oldest_age_ms = std::max(oldest_age_ms, age_ms);
    }

    ESP_LOGD(TAG, "Ch%d count=%lu age=%lums failures=%lu v=%.2f i=%.2f p=%.2f", input.channel,
             static_cast<unsigned long>(c), static_cast<unsigned long>(age_ms),
             static_cast<unsigned long>(consecutive_failures), v, i, p);

    if (!stale) {
      if (stale_changed) {
        ESP_LOGI(TAG, "Ch%d sampling recovered", input.channel);
      }
      if (input.type == INPUT_TYPE_VT) {
        if (input.voltage_sensor) input.voltage_sensor->publish_state(v);
        if (input.frequency_sensor) input.frequency_sensor->publish_state(freq);
      } else if (input.type == INPUT_TYPE_CT) {
        if (input.power_sensor) input.power_sensor->publish_state(p);
        if (input.current_sensor) input.current_sensor->publish_state(i);
        if (input.pf_sensor) input.pf_sensor->publish_state(pf);
      }
    } else {
      stale_channels++;
      if (stale_changed) {
        ESP_LOGW(TAG, "Ch%d is stale (count=%lu, age=%lums, consecutive failures=%lu)", input.channel,
                 static_cast<unsigned long>(c), static_cast<unsigned long>(age_ms),
                 static_cast<unsigned long>(consecutive_failures));
      }
      if (input.type == INPUT_TYPE_VT) {
        if (input.voltage_sensor) input.voltage_sensor->publish_state(NAN);
        if (input.frequency_sensor) input.frequency_sensor->publish_state(NAN);
      } else {
        if (input.power_sensor) input.power_sensor->publish_state(NAN);
        if (input.current_sensor) input.current_sensor->publish_state(NAN);
        if (input.pf_sensor) input.pf_sensor->publish_state(NAN);
      }
    }
  }

  uint32_t sampling_errors;
  uint8_t last_failure_channel;
  uint8_t last_failure_reason;
  portENTER_CRITICAL(&health_mux_);
  sampling_errors = sampling_error_count_;
  last_failure_channel = last_failure_channel_;
  last_failure_reason = last_failure_reason_;
  portEXIT_CRITICAL(&health_mux_);

  if (stale_channels_sensor_) stale_channels_sensor_->publish_state(stale_channels);
  if (sampling_errors_sensor_) sampling_errors_sensor_->publish_state(sampling_errors);
  if (oldest_sample_age_sensor_) {
    oldest_sample_age_sensor_->publish_state(
        all_channels_have_data ? static_cast<float>(oldest_age_ms) / 1000.0f : NAN);
  }
  if (health_status_sensor_) {
    if (stale_channels == 0) {
      health_status_sensor_->publish_state("healthy");
    } else {
      char status[96];
      snprintf(status, sizeof(status), "%lu stale; last error ch%u: %s",
               static_cast<unsigned long>(stale_channels), static_cast<unsigned int>(last_failure_channel),
               sample_failure_to_string(last_failure_reason));
      health_status_sensor_->publish_state(status);
    }
  }
}

void IoTaWattComponent::dump_config() {
  ESP_LOGCONFIG(TAG, "IoTaWatt:");
  LOG_PIN("  CLK Pin: ", this->clk_pin_);
  LOG_PIN("  MOSI Pin: ", this->mosi_pin_);
  LOG_PIN("  MISO Pin: ", this->miso_pin_);
  LOG_PIN("  CS Pin 0: ", this->cs_pin_0_);
  LOG_PIN("  CS Pin 1: ", this->cs_pin_1_);
  LOG_SENSOR("  ", "Stale channels", this->stale_channels_sensor_);
  LOG_SENSOR("  ", "Sampling errors", this->sampling_errors_sensor_);
  LOG_SENSOR("  ", "Oldest sample age", this->oldest_sample_age_sensor_);
  LOG_TEXT_SENSOR("  ", "Health status", this->health_status_sensor_);
  for (const auto &input : inputs_) {
    ESP_LOGCONFIG(TAG, "  Input %d: %s (%s)", input.channel, input.name.c_str(), input.type == INPUT_TYPE_VT ? "VT" : "CT");
  }
}

static uint16_t read_adc(spi_device_handle_t spi, int cs_pin, uint8_t channel) {
  static spi_transaction_t t;
  static bool initialized = false;
  
  if (!initialized) {
      t.length = 19; // Shortest transaction for 12-bit readout (Start + SGL + 3 Chan + S/H + Null + 12 Data)
      t.flags = SPI_TRANS_USE_TXDATA | SPI_TRANS_USE_RXDATA;
      initialized = true;
  }
  
  t.tx_data[0] = 0xC0 | (channel << 3);
  t.tx_data[1] = 0;
  t.tx_data[2] = 0;

  GPIO.out_w1tc = (1 << cs_pin);
  esp_err_t ret = spi_device_polling_transmit(spi, &t);
  GPIO.out_w1ts = (1 << cs_pin);
  
  if (ret != ESP_OK) return 0;

  // RX layout for 19-bit: B11 in rx_data[0] bit 0, B10-B3 in rx_data[1], B2-B0 in rx_data[2] bits 7-5
  return ((t.rx_data[0] & 0x01) << 11) | (t.rx_data[1] << 3) | (t.rx_data[2] >> 5);
}

// Read Aref from ADC1 Ch0
static float read_aref(spi_device_handle_t spi, int cs_pin) {
  uint16_t adc_value = read_adc(spi, cs_pin, 0);
  
  if (adc_value == 4095 || adc_value == 0) {
    return 3.3f;
  }
  
  const float VrefVolts = 2.5f;
  return VrefVolts * 4096.0f / adc_value;
}

// Lookup phase from table based on current
static float lookup_phase(const std::vector<float>& table, float current) {
  if (table.empty()) {
    return 0.0f;
  }
  
  // Table format: [phase1, current1, phase2, current2, ...]
  // Find the bracket where current falls
  for (size_t i = 0; i < table.size() - 2; i += 2) {
    float curr_threshold = table[i + 1];
    if (current <= curr_threshold) {
      return table[i];
    }
  }
  
  // Return last phase if beyond table range
  if (table.size() >= 2) {
    return table[table.size() - 2];
  }
  
  return 0.0f;
}

// Get phase correction based on load and frequency
static float get_phase(const InputConfig& config, float rms_current, float frequency) {
  float phase = config.phase_table.base_phase;
  
  // Only use lookup tables if they have data
  if (frequency < 55.0f && config.phase_table.p50.size() >= 2) {
    phase = lookup_phase(config.phase_table.p50, rms_current);
  } else if (frequency >= 55.0f && config.phase_table.p60.size() >= 2) {
    phase = lookup_phase(config.phase_table.p60, rms_current);
  }
  
  // Safety check for invalid values
  if (!std::isfinite(phase)) {
    phase = config.phase_table.base_phase;
  }
  
  return phase;
}

static inline uint16_t read_adc_fast(uint32_t cs_mask, uint32_t data_word) {
    GPIO.out_w1tc = cs_mask;
    GPSPI2.data_buf[0] = data_word;
    GPSPI2.cmd.usr = 1;
    while (GPSPI2.cmd.usr);
    GPIO.out_w1ts = cs_mask;
    uint32_t val = GPSPI2.data_buf[0];
    // Layout for 19-bit transaction: B11 in bit 0, B10-B3 in bits 8-15, B2-B0 in bits 23-21
    return ((val & 0x01) << 11) | (((val >> 8) & 0xFF) << 3) | ((val >> 21) & 0x07);
}

static SampleCycleResult sample_cycle(const InputConfig &vt_config,
                                      const InputConfig &ct_config, 
                                      uint16_t &vt_offset, uint16_t &ct_offset,
                                      float &frequency, float aref,
                                      std::vector<int16_t> &v_samples,
                                      std::vector<int16_t> &i_samples) {
  SampleCycleResult result;
  result.vt_offset = vt_offset;
  result.ct_offset = ct_offset;

  if (v_samples.size() < MAX_SAMPLES + 1 || i_samples.size() < MAX_SAMPLES + 1) {
    result.failure_reason = SAMPLE_FAILURE_BUFFER_OVERRUN;
    return result;
  }
  // These buffers are shared between channel sweeps. Clear every element,
  // including the interpolation wrap slot, before collecting a new cycle.
  std::fill(v_samples.begin(), v_samples.end(), 0);
  std::fill(i_samples.begin(), i_samples.end(), 0);

  // Scan VT for 20ms to find midpoint and confirm signal
  uint16_t min_val = 4096;
  uint16_t max_val = 0;
  uint32_t scan_start = esp_cpu_get_cycle_count();
  const uint32_t scan_cycles = 20000 * CYCLES_PER_US;
  uint32_t vt_cs_mask = vt_config.cs_mask;
  uint32_t vt_data_word = vt_config.data_word;
  
  for(uint16_t i=0; i<=1500; i++) {
    uint16_t r = read_adc_fast(vt_cs_mask, vt_data_word);
    if (r < min_val) min_val = r;
    if (r > max_val) max_val = r;
  }
  bool has_signal = (max_val - min_val) > 100; // ~80mV threshold
  vt_offset = (min_val + max_val) / 2;
  result.vt_offset = vt_offset;
  // DEBUG: report the raw VT scan so we can tell whether the ADC is reading a
  // real waveform. range~0 => SPI/ADC not returning data (wiring); small range
  // => VT not on live AC; large range => ADC OK, look downstream.
  static int64_t last_vt_scan_log_us = 0;
  int64_t now_us = esp_timer_get_time();
  if (now_us - last_vt_scan_log_us > 2000000) {
    last_vt_scan_log_us = now_us;
    ESP_LOGD(TAG, "VT scan ch=%u min=%u max=%u range=%u signal=%d",
             vt_config.channel, min_val, max_val,
             (unsigned) (max_val - min_val), has_signal);
  }
  if (!has_signal) {
    result.failure_reason = SAMPLE_FAILURE_VT_SIGNAL;
    return result;
  }

  // Prime voltage
  int16_t rawV = static_cast<int16_t>(read_adc_fast(vt_config.cs_mask, vt_config.data_word)) - static_cast<int16_t>(vt_offset);
  int16_t lastV = rawV;
  int16_t rawI = 0;

  int16_t crossLimit = 3; // one full cycle => 3 crossings
  int16_t crossCount = 0;
  int16_t crossGuard = 4;
  int16_t midCrossSamples = 0;
  bool Vsensed = false;

  int samples = 0;
  uint32_t start_cycles = esp_cpu_get_cycle_count();
  const uint32_t timeout_cycles = 12000 * CYCLES_PER_US; // slightly more than half-cycle @50Hz
  int64_t first_cross_us = 0;
  int64_t last_cross_us = 0;

  uint32_t ct_cs_mask = ct_config.cs_mask;
  uint32_t ct_data_word = ct_config.data_word;

  do {
    // Sample current (I)
    rawI = static_cast<int16_t>(read_adc_fast(ct_cs_mask, ct_data_word)) - static_cast<int16_t>(ct_offset);

    // Average voltage for alignment with last voltage sample
    int16_t avgV = (rawV + lastV) >> 1;
    int16_t storeI = rawI;
    int16_t storeV = avgV;
    lastV = rawV;

    if (crossCount) {
      if (samples >= MAX_SAMPLES) {
        result.failure_reason = SAMPLE_FAILURE_BUFFER_OVERRUN;
        return result; // failure: overrun
      }
      v_samples[samples] = storeV;
      i_samples[samples] = storeI;
      samples++;
    } else {
      if (rawV < -10 || rawV > 10) {
        Vsensed = true;
      }
    }

    crossGuard--;

    // Sample voltage (V)
    rawV = static_cast<int16_t>(read_adc_fast(vt_cs_mask, vt_data_word)) - static_cast<int16_t>(vt_offset);

    // Timeout safeguards
    if ((esp_cpu_get_cycle_count() - start_cycles) > timeout_cycles) {
      result.failure_reason = SAMPLE_FAILURE_TIMEOUT;
      return result;
    } else if (!crossGuard && !Vsensed) {
      result.failure_reason = SAMPLE_FAILURE_VT_SIGNAL;
      return result;
    }

    // Zero small noise on I
    if (rawI >= -1 && rawI <= 1) rawI = 0;

    // Zero-cross detection with guard
    if (((rawV ^ lastV) & crossGuard) < 0) {
      start_cycles = esp_cpu_get_cycle_count();
      crossCount++;
      if (crossCount == 1) {
        first_cross_us = esp_timer_get_time();
        crossGuard = 10;
      } else if (crossCount == crossLimit) {
        last_cross_us = esp_timer_get_time();
        v_samples[samples] = (lastV + rawV) >> 1;
        i_samples[samples] = storeI;
        crossGuard = 0;
      } else if (crossCount == ((crossLimit + 1) / 2)) {
        midCrossSamples = samples;
        crossGuard = 10;
      }
    }
  } while (crossCount < crossLimit || crossGuard > 0);

  // Process samples
  int32_t sumV = 0;
  int32_t sumI = 0;
  int64_t sumVsq = 0;
  int64_t sumIsq = 0;
  int64_t sumVI = 0;

  for (int idx = 0; idx < samples; idx++) {
    if (i_samples[idx] == -1 || i_samples[idx] == 1) {
      i_samples[idx] = 0;
    }
    sumV += v_samples[idx];
    sumI += i_samples[idx];

    int16_t v_val = vt_config.reverse ? -v_samples[idx] : v_samples[idx];
    int16_t i_val = ct_config.reverse ? -i_samples[idx] : i_samples[idx];

    sumVsq += static_cast<int64_t>(v_val) * v_val;
    sumIsq += static_cast<int64_t>(i_val) * i_val;
    sumVI += static_cast<int64_t>(i_val) * v_val;
  }

  if (samples == 0 || first_cross_us == 0 || last_cross_us <= first_cross_us) {
    result.failure_reason = SAMPLE_FAILURE_CROSSINGS;
    return result;
  }

  // Reject very low sample count
  if (samples < 320) {
    result.low_quality = true;
    result.failure_reason = SAMPLE_FAILURE_SAMPLE_COUNT;
    return result;
  }

  // Reject unbalanced half-cycles
  if (std::abs(samples - (midCrossSamples * 2)) > 8) {
    result.low_quality = true;
    result.failure_reason = SAMPLE_FAILURE_HALF_CYCLE_BALANCE;
    return result;
  }

  // Update offsets slowly
  int32_t v_drift = sumV / samples;
  int32_t i_drift = sumI / samples;
  int new_vt_offset = static_cast<int>(vt_offset) + v_drift / 10;
  int new_ct_offset = static_cast<int>(ct_offset) + i_drift / 10;
  vt_offset = static_cast<uint16_t>(std::min(4095, std::max(0, new_vt_offset)));
  ct_offset = static_cast<uint16_t>(std::min(4095, std::max(0, new_ct_offset)));
  result.vt_offset = vt_offset;
  result.ct_offset = ct_offset;

  // Frequency estimate
  float Hz = 1000000.0f / static_cast<float>(last_cross_us - first_cross_us);
  if (!std::isfinite(Hz) || Hz < 45.0f || Hz > 65.0f) {
    result.low_quality = true;
    result.failure_reason = SAMPLE_FAILURE_FREQUENCY;
    return result;
  }
  frequency = (0.9f * frequency) + (0.1f * Hz);
  result.frequency = frequency;

  // Ratios
  float v_ratio = vt_config.cal * 13.0f * aref / 4096.0f;
  float i_ratio = ct_config.cal * aref / 4096.0f;

  float v_rms_initial = v_ratio * sqrt(static_cast<double>(sumVsq) / samples);
  float i_rms_initial = i_ratio * sqrt(static_cast<double>(sumIsq) / samples);

  float vt_phase = get_phase(vt_config, v_rms_initial, frequency);
  float ct_phase = get_phase(ct_config, i_rms_initial, frequency);
  if (!std::isfinite(vt_phase)) vt_phase = 0.0f;
  if (!std::isfinite(ct_phase)) ct_phase = 0.0f;

  float phase_correction = (ct_phase - vt_phase - ct_config.vphase) * samples / 360.0f;
  if (!std::isfinite(phase_correction) || std::abs(phase_correction) > samples) {
    phase_correction = 0.0f;
  }
  int step_correction = static_cast<int>(phase_correction);
  float step_fraction = phase_correction - step_correction;
  if (step_fraction < 0) {
    step_correction--;
    step_fraction += 1.0f;
  }

  // Phase-corrected sums
  v_samples[samples] = v_samples[0]; // wrap
  int64_t sum_vi_corrected = 0;
  int64_t sum_v_sq_corrected = 0;
  int64_t sum_i_sq_corrected = 0;

  int v_index = (samples + step_correction) % samples;
  for (int idx = 0; idx < samples; idx++) {
    int16_t i_val = ct_config.reverse ? -i_samples[idx] : i_samples[idx];
    int16_t v_base = vt_config.reverse ? -v_samples[v_index] : v_samples[v_index];
    int16_t v_next = vt_config.reverse ? -v_samples[(v_index + 1) % (samples + 1)] : v_samples[(v_index + 1) % (samples + 1)];

    int16_t v_val = v_base + static_cast<int16_t>(step_fraction * (v_next - v_base));

    sum_v_sq_corrected += static_cast<int64_t>(v_val) * v_val;
    sum_i_sq_corrected += static_cast<int64_t>(i_val) * i_val;
    sum_vi_corrected += static_cast<int64_t>(v_val) * i_val;

    v_index = (v_index + 1) % samples;
  }

  float v_rms = v_ratio * sqrt(static_cast<double>(sum_v_sq_corrected) / samples);
  float i_rms = i_ratio * sqrt(static_cast<double>(sum_i_sq_corrected) / samples);
  float real_power = v_ratio * i_ratio * (static_cast<double>(sum_vi_corrected) / samples);

  // The supported VTs are mains references (nominally 120V or 230V). Reject
  // implausible values so a disconnected or misconfigured reference cannot
  // continue publishing believable-looking current and power readings.
  if (!std::isfinite(v_rms) || v_rms < 60.0f || v_rms > 300.0f) {
    result.low_quality = true;
    result.failure_reason = SAMPLE_FAILURE_VOLTAGE;
    return result;
  }

  if (v_rms < 1.0f) v_rms = 0.0f;
  if (i_rms < 0.1f) i_rms = 0.0f;
  if (std::abs(real_power) < 1.0f) real_power = 0.0f;

  float apparent_power = v_rms * i_rms;
  float pf = 0.0f;
  if (apparent_power > 0.1f) {
    pf = real_power / apparent_power;
    if (pf > 1.0f) pf = 1.0f;
    if (pf < -1.0f) pf = -1.0f;
  }

  result.v_rms = v_rms;
  result.i_rms = i_rms;
  result.real_power = real_power;
  result.pf = pf;
  result.samples = samples;
  result.success = true;
  return result;
}

void IoTaWattComponent::sampling_task(void *arg) {
  IoTaWattComponent *self = (IoTaWattComponent *)arg;
  
  // Identify VT channel
  int vt_channel_idx = -1;
  for (int i = 0; i < self->inputs_.size(); i++) {
    if (self->inputs_[i].type == INPUT_TYPE_VT) {
      vt_channel_idx = i;
      break;
    }
  }

  if (vt_channel_idx == -1) {
    ESP_LOGE(TAG, "No VT channel found!");
    vTaskDelete(NULL);
    return;
  }

  InputConfig &vt_config = self->inputs_[vt_channel_idx];
  uint8_t vt_adc_chan = vt_config.channel % 8;
  int vt_cs_pin = self->cs_pin_0_->get_pin(); // VT is always on ADC0

  static uint16_t vt_offset = 2048;
  static uint16_t ct_offsets[15] = {2048, 2048, 2048, 2048, 2048, 2048, 2048, 2048,
                                     2048, 2048, 2048, 2048, 2048, 2048, 2048};

  static uint32_t last_log_ms = 0;

  // Allocate once for the lifetime of the task. sample_cycle() clears both
  // buffers before every channel sweep, avoiding repeated heap churn without
  // allowing samples from one channel to leak into the next.
  std::vector<int16_t> v_samples(MAX_SAMPLES + 1, 0);
  std::vector<int16_t> i_samples(MAX_SAMPLES + 1, 0);

  while (true) {
    esp_err_t acquire_result = spi_device_acquire_bus(self->spi_device_0_, portMAX_DELAY);
    if (acquire_result != ESP_OK) {
      ESP_LOGE(TAG, "Failed to acquire SPI bus: %d", acquire_result);
      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }
    // Ensure SPI hardware registers are primed for VT before fast path
    read_adc_fast(vt_config.cs_mask, vt_config.data_word);

    float vt_rms_for_sweep = 0.0f;
    bool vt_rms_valid = false;
    float frequency_for_vt = 0.0f;
    bool frequency_valid = false;

    // Loop through all CT inputs
    for (auto &input : self->inputs_) {
      if (input.type == INPUT_TYPE_VT) continue; // Skip VT

      uint8_t ct_adc_chan = input.channel >= 8 ? input.channel - 7 : input.channel;
      int ct_cs_pin = (input.channel < 8) ? self->cs_pin_0_->get_pin() : self->cs_pin_1_->get_pin();

      float aref = read_aref(self->spi_device_0_, self->cs_pin_1_->get_pin());

      SampleCycleResult res = sample_cycle(vt_config, input, 
                                           vt_offset, ct_offsets[input.channel],
                                           self->frequency_, aref,
                                           v_samples, i_samples);

      if (!res.success || res.low_quality) {
        ChannelData &data = self->channel_data_[input.channel];
        uint32_t failures;
        portENTER_CRITICAL(&data.mux);
        data.consecutive_failures++;
        failures = data.consecutive_failures;
        portEXIT_CRITICAL(&data.mux);

        portENTER_CRITICAL(&self->health_mux_);
        self->sampling_error_count_++;
        self->last_failure_channel_ = input.channel;
        self->last_failure_reason_ = res.failure_reason;
        portEXIT_CRITICAL(&self->health_mux_);

        // Log the first failure promptly, then only every 100 consecutive
        // failures until the channel recovers.
        if (failures == 1 || failures % 100 == 0) {
          ESP_LOGW(TAG, "Ch%d sampling failed (%s), consecutive failures=%lu", input.channel,
                   sample_failure_to_string(res.failure_reason), static_cast<unsigned long>(failures));
        }
        continue;
      }

      // 'double' compensates a pure-240V load measured with a single CT on one
      // leg: the VT reference is line-to-neutral (~one leg), so real_power is
      // half the true load power and gets x2. Current is NOT scaled — the CT
      // reads the real conductor current (e.g. 40A stays 40A per leg, not 80A).
      // pf is derived from unscaled sums, so it is left untouched.
      float scale = input.double_input ? 2.0f : 1.0f;

      ChannelData &data = self->channel_data_[input.channel];
      uint32_t recovered_failures;
      portENTER_CRITICAL(&data.mux);
      recovered_failures = data.consecutive_failures;
      data.v_rms = res.v_rms;
      data.i_rms = res.i_rms;
      data.active_power = res.real_power * scale;
      data.pf = res.pf;
      data.count++;
      data.last_success_ms = millis();
      data.consecutive_failures = 0;
      portEXIT_CRITICAL(&data.mux);

      if (recovered_failures > 0) {
        ESP_LOGI(TAG, "Ch%d sampling recovered after %lu failures", input.channel,
                 static_cast<unsigned long>(recovered_failures));
      }

      if (!vt_rms_valid) {
        vt_rms_for_sweep = res.v_rms;
        vt_rms_valid = true;
      }
      frequency_for_vt = res.frequency;
      frequency_valid = true;

      // Occasional instrumentation
      uint32_t now = millis();
      if (now - last_log_ms > 5000) {
        last_log_ms = now;
        ESP_LOGD(TAG, "Ch%d samples=%d freq=%.2fHz vt_off=%u ct_off=%u Vrms=%.2f Irms=%.2f Pf=%.2f",
                 input.channel, res.samples, res.frequency, res.vt_offset, res.ct_offset,
                 res.v_rms, res.i_rms, res.pf);
      }
      vTaskDelay(100 / portTICK_PERIOD_MS);
    }
    
    if (vt_rms_valid || frequency_valid) {
      ChannelData &vt_data = self->channel_data_[vt_config.channel];
      portENTER_CRITICAL(&vt_data.mux);
      if (vt_rms_valid) {
        vt_data.v_rms = vt_rms_for_sweep;
        vt_data.count++;
        vt_data.last_success_ms = millis();
      }
      if (frequency_valid) {
        vt_data.frequency = frequency_for_vt;
      }
      portEXIT_CRITICAL(&vt_data.mux);
    }

    spi_device_release_bus(self->spi_device_0_);
    vTaskDelay(100 / portTICK_PERIOD_MS);
  }
}

}  // namespace iotawatt
}  // namespace esphome
