# IoTaWatt ESPHome Component (ESP32-S3 Swap)

This project provides a custom ESPHome component for the [IoTaWatt](https://iotawatt.com/) energy monitor, specifically designed for when the original microcontroller is swapped for an **ESP32-S3**.

## Required Hardware changes

- Remove original ESP8266
- Connect SPI pins to ESP32-S3
- Connect ADC CS pins to ESP32-S3
- Remove SD Card or force SD Card CS pin to high
- Connect VCC and GND to ESP32-S3

When using an ESP32-S3 module with its own LDO, it is recommended to use USB 5V to power the module, as it provides cleaner power for the ADC.

### Pin Wiring (ESP8266 → ESP32-S3)

Once the original ESP8266 is removed, rewire the following signals to the
ESP32-S3. The NodeMCU column is the original ESP8266 pin each signal was on
(where applicable); the ESP32-S3 column is the GPIO used in
[`sample.yaml`](sample.yaml).

| Signal / Function               | NodeMCU Pin | ESP32-S3 GPIO |
| ------------------------------- | ----------- | ------------- |
| SPI MOSI                        | D7          | GPIO11        |
| SPI CLK                         | D5          | GPIO12        |
| SPI MISO                        | D6          | GPIO13        |
| ADC 0 chip select               | —           | GPIO7         |
| ADC 1 chip select               | D4          | GPIO10        |
| SD card CS (held HIGH / unused) | D8          | GPIO4         |
| I²C SDA (M41T81 RTC)            | D2          | GPIO14        |
| I²C SCL (M41T81 RTC)            | D1          | GPIO15        |
| Bi-color status LED, leg A      | D0          | GPIO6         |
| Bi-color status LED, leg B      | D3          | GPIO5         |
| UART TX (console)               | TX          | TX            |
| UART RX (console)               | RX          | RX            |

> **Front-panel LED:** it's a **bi-color** LED on the original **D0/D3** net,
> which on the stock board also carried an ADC chip-select — that's why it
> flickered with sampling. Give ADC0 CS its own GPIO (GPIO7 here) so the two LED
> legs (GPIO6/GPIO5) can be driven independently as a green/red status indicator.
> There is also an onboard WS2812 RGB LED on **GPIO21**.

Hand-wired ESP32-S3 swap:
![IoTaWatt hand-wired to an ESP32-S3](images/iotawatt-hand-wired.webp)

## Overview

The IoTaWatt hardware normally uses an ESP8266. This project allows upgrading the hardware to an ESP32-S3 and integrating it directly into the ESPHome ecosystem for better performance and seamless Home Assistant integration over the native ESPHome API.

This component focuses on **high-frequency power sampling**. It does not use the IoTaWatt's SD card or its onboard M41T81 RTC: the SD card's chip-select is simply held HIGH to keep it off the shared SPI bus, and while the RTC can be detected on I²C (see [`sample.yaml`](sample.yaml)), ESPHome currently has no stock M41T81 `time` platform, so it is not read.

## Configuration

To use this component, add it to your ESPHome configuration using `external_components`.

```yaml
external_components:
  - source:
      type: git
      url: https://github.com/juchong/esphome-iotawatt
```

The component is configured as a sensor platform. You must define the SPI pins and the inputs (channels) in your YAML file. When migrating from the original ESP8266 version, the configuration is very similar to the `config.txt` file of the IoTaWatt SD card.

See `PHASE_TABLES` in [sensor.py](components/iotawatt/sensor.py) for a list of supported VT and CT models.

> [!IMPORTANT]
> **Technical Note on Sampling Rate**: The `read_adc_fast` function in `iotawatt.cpp` is highly optimized using direct hardware register access specifically for the **ESP32-S3**. This allows for extremely high sampling rates (~32kHz). If using other ESP32 family chips (like the original ESP32, S2, or C3), this function may need to be adjusted.

For a complete, ready-to-adapt configuration — including the SPI/ADC setup, the RTC I²C scan, the SD-card CS hold, and the onboard RGB + external status LED indicators — see [`sample.yaml`](sample.yaml). The minimal example below shows just the core energy-monitoring setup.

### Example Configuration

```yaml
sensor:
  - platform: iotawatt
    id: my_iotawatt
    update_interval: 30s
    clk_pin: 12
    mosi_pin: 11
    miso_pin: 13
    cs_pin_0: 7
    cs_pin_1: 10
    stale_channels:
      name: "IoTaWatt Stale Channels"
      entity_category: diagnostic
    sampling_errors:
      name: "IoTaWatt Sampling Errors"
      entity_category: diagnostic
    oldest_sample_age:
      name: "IoTaWatt Oldest Sample Age"
      entity_category: diagnostic
    health_status:
      name: "IoTaWatt Health"
      entity_category: diagnostic
    inputs:
      - channel: 0
        name: "Reference"
        type: "VT"
        model: "JW-95001-NA"
        cal: 11.12
        voltage:
          name: "Reference Voltage"
        frequency:
          name: "Reference Frequency"
      - channel: 1
        name: "Main L1"
        type: "CT"
        model: "AcuCT-H100-200"
        reverse: true
        power:
          name: "L1 Power"
          id: l1_power
        current:
          name: "L1 Current"
        power_factor:
          name: "L1 PF"
      - channel: 2
        name: "Main L2"
        type: "CT"
        model: "AcuCT-H100-200"
        reverse: true
        power:
          name: "L2 Power"
          id: l2_power
        current:
          name: "L2 Current"
        power_factor:
          name: "L2 PF"
      - channel: 13
        name: "Dryer"
        type: "CT"
        model: "AcuCT-H063-100"
        double: true
        vphase: 120.0
        power:
          name: "Dryer Power"
        current:
          name: "Dryer Current"

  - platform: template
    name: "Total Power"
    id: total_power
    unit_of_measurement: "W"
    lambda: |-
      return id(l1_power).state + id(l2_power).state;
```

### Sampling health

The four optional diagnostic entities above make the sampling loop observable in
Home Assistant:

- `stale_channels` is the number of configured inputs without a valid sample in
  the last 15 seconds.
- `sampling_errors` is a cumulative counter of rejected channel sample cycles.
- `oldest_sample_age` is the age of the oldest valid configured-channel sample;
  it is unavailable until every configured channel has produced data.
- `health_status` reports `healthy` or a concise stale-channel/last-error reason.

When a channel becomes stale, its measurement entities publish `NaN` so Home
Assistant marks them unavailable instead of indefinitely retaining an old but
plausible value. The device log reports the first failure, every 100th
consecutive failure, and recovery. VT cycles are rejected if their raw waveform
is missing, frequency is outside 45–65 Hz, or calibrated RMS voltage is outside
60–300 V.

## Future Improvements

- **Simultaneous Sampling via DMA**: The sampling rate could be further increased by using the ESP32-S3's LCD/Camera peripheral in DMA mode to drive bit-banged SPI. By sharing SCK and MOSI pins while using dual CS and dual MISO pins, two ADCs could be read simultaneously.
- **Framework Constraints**: Implementation of the above is currently hindered by the removal of the I2S/Parallel LCD driver from official ESP-IDF versions, requiring the use of unstable or internal HAL components.

## Credits

Based on the original IoTaWatt logic but adapted for ESPHome and ESP32-S3 hardware swaps.

