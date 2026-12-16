/*
   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program. If not, see <https://www.gnu.org/licenses/>.

   BLE connectivity adapted from the ESP32 BLE Server example by Random Nerd Tutorials:
   https://randomnerdtutorials.com/esp32-bluetooth-low-energy-ble-arduino-ide/.

   Copyright (c) 2025 Krishnanshu Mittal - krishnanshu@upsidedownlabs.tech
   Copyright (c) 2025 Mahesh Tupe - tupemahesh@upsidedownlabs.tech
   Copyright (c) 2025 Deepak Khatri - deepak@upsidedownlabs.tech
   Copyright (c) 2025 Upside Down Labs - contact@upsidedownlabs.tech

   At Upside Down Labs, we create open‐source DIY neuroscience hardware and software.
   Our mission is to make neuroscience affordable and accessible for everyone.
   By supporting us with your purchase, you help spread innovation and open science.
   Thank you for being part of this journey with us!
*/

#include <Arduino.h>
#include <math.h>
#include <BLEDevice.h>
#include "ChordsInfo.h"
#include "StreamRows.h"
#include <esp_gatt_common_api.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <Adafruit_NeoPixel.h>
#include <sdkconfig.h>
#if defined(CONFIG_BLUEDROID_ENABLED)
#include <BLE2902.h>  // NimBLE adds the 0x2902 CCCD automatically for NOTIFY/INDICATE characteristics
#endif
#include "hal/efuse_hal.h"
#include "esp_idf_version.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "Wire.h"
#include "SparkFunLIS3DH.h"


// ADC includes
#include "esp_bt.h"                   // release Classic BT memory, TX power levels
#include "esp_adc/adc_oneshot.h"
#include "esp_adc/adc_continuous.h"   // ADC continuous (DMA) driver
#include "esp_adc/adc_cali.h"         // ADC raw-to-millivolts calibration
#include "esp_adc/adc_cali_scheme.h"  // Curve-fitting calibration scheme
#include "hal/adc_types.h"            // adc_atten_t, bit width, etc.
#include "soc/soc_caps.h"             // SOC_ADC_DIGI_RESULT_BYTES

#if !defined(CONFIG_BLUEDROID_ENABLED)
#error "This transport requires ESP32 Bluedroid."
#endif

// ----- Chip-specific Pin Definitions -----
//
// Use the ESP-IDF config macros to detect the chip.
#if defined(CONFIG_IDF_TARGET_ESP32C6)
// Store chip revision number (for optional raw fixup if needed)
uint32_t chiprev = efuse_hal_chip_revision();
#define LED_BUILTIN 7
#define PIXEL_PIN 15
#define PIXEL_COUNT 6
#else
#error "Unsupported board: Please target either ESP32-C6 in your Board Manager."
#endif

#define SDA 22
#define SCL 23
#define NUM_CHANNELS_MAX 7           // Max channels supported (Beast Playmate)
#define PIXEL_BRIGHTNESS 7           // Brightness of Neopixel LED
#define BLOCK_COUNT 20               // Target 20 samples per notification
static_assert(chords::adcBits == ADC_BITWIDTH_12, "ADC width and INFO must match");
#define BATTERY_PIN A6               // Battery voltage pin
#define BOOT_MIN_BATTERY 10.0        // Minimum battery percentage to boot
#define STREAMING_MIN_BATTERY 5.0    // Minimum battery percentage to start streaming
#define BAND_STAGE 2
#include "RadioHealth.h"
#define BLE_TX_POWER radio::power
#define ADV_INTERVAL 0x0128          // 296 * 0.625 ms = 185 ms advertising interval

// Global variables for Channel count and packet size
static uint8_t NUM_CHANNELS = 4;       // Number of BioAmp channels + 1 channel for battery
static bool isBeastPlaymate = false;

// Onboard Neopixel at PIXEL_PIN
Adafruit_NeoPixel pixels(PIXEL_COUNT, PIXEL_PIN, NEO_GRB + NEO_KHZ800);


// Battery monitoring variables
static unsigned long lastBatteryCheck = 0;
static const unsigned long BATTERY_CHECK_INTERVAL = 10000;  // Interval in milliseconds
static BLEServer *pBLEServer = nullptr;                     // Store server reference for disconnect

// LUT for 1S LiPo (Voltage in ascending order)
const float voltageLUT[] = {
  3.27, 3.61, 3.69, 3.71, 3.73, 3.75, 3.77, 3.79, 3.80, 3.82,
  3.84, 3.85, 3.87, 3.91, 3.95, 3.98, 4.02, 4.08, 4.11, 4.15, 4.20
};


const int percentLUT[] = {
  0, 5, 10, 15, 20, 25, 30, 35, 40, 45,
  50, 55, 60, 65, 70, 75, 80, 85, 90, 95, 100
};


const int lutSize = sizeof(voltageLUT) / sizeof(voltageLUT[0]);


// Linear interpolation function
float interpolatePercentage(float voltage) {
  // Handle out-of-range voltages
  if (voltage <= voltageLUT[0]) return 0;
  if (voltage >= voltageLUT[lutSize - 1]) return 100;


  // Find the nearest LUT entries
  int i = 0;
  while (i < lutSize - 1 && voltage > voltageLUT[i + 1]) i++;


  // Interpolate
  float v1 = voltageLUT[i], v2 = voltageLUT[i + 1];
  int p1 = percentLUT[i], p2 = percentLUT[i + 1];
  return p1 + (voltage - v1) * (p2 - p1) / (v2 - v1);
}

// BLE UUIDs
#define SERVICE_UUID "4fafc201-1fb5-459e-8fcc-c5c9c331914b"
#define DATA_CHAR_UUID "beb5483e-36e1-4688-b7f5-ea07361b26a8"     // For ADC data (Notify only)
#define CONTROL_CHAR_UUID "0000ff01-0000-1000-8000-00805f9b34fb"  // For commands (Read/Write/Notify)
#define BATTERY_CHAR_UUID "f633d0ec-46b4-43c1-a39f-1ca06d0602e1"  // For battery status (Notify only)
#define IMU_CHAR_UUID "5a153fa9-7be0-400c-8ef8-d84502b31c4d"      // For IMPU Data (notify only)

// ----- Global Variables -----
// Only loop() mutates acquisition state and queues. BLE callbacks publish
// epochs; no ring, DMA handle or FIFO is reset from the Bluetooth task.
static_assert(signalCapacity >= 4 * chords::signalHz && motionCapacity >= 4 * chords::motionHz,
              "Four seconds of transport reserve required");
static StreamRows<signalCapacity, 13> signalRows;
static StreamRows<motionCapacity, 7> motionRows;
static std::atomic<uint32_t> depths{0}, peaks{0};
static LossCount blocked;
class QueueHealth : public BLECharacteristicCallbacks {
public:
  void onRead(BLECharacteristic *ch) override {
    uint32_t d = depths.load(), peak = peaks.load();
    uint16_t values[] = {1, uint16_t(d), uint16_t(d >> 16), uint16_t(peak), uint16_t(peak >> 16),
                         blocked, signalCapacity, motionCapacity};
    uint8_t packet[20]{};
    for (unsigned i = 0; i < 8; ++i) {
      packet[i*2] = uint8_t(values[i]); packet[i*2+1] = uint8_t(values[i] >> 8);
    }
    const uint32_t low = ESP.getMinFreeHeap();
    for (unsigned i = 0; i < 4; ++i) packet[16+i] = uint8_t(low >> (8*i));
    ch->setValue(packet, sizeof(packet));
  }
};
static BLECharacteristic *pEnhanced;
static std::atomic<uint32_t> markRequest{0};
static StreamEpoch enhancedSubscription, streaming, signalSubscription, motionSubscription;
static uint32_t sessionEpoch, signalEpoch, motionEpoch;
static std::atomic<uint32_t> peerMtu{23}, peerId{UINT16_MAX};
static LossCount submitFailures, adcOverflow, fifoOverflow;
static uint8_t sampleIndex = 0;  // battery decimator, independent of transport
uint8_t mac[6];

// Cumulative since boot, including across STOP/START and reconnect.
void radioStats(uint16_t &adc, uint16_t &motion, uint16_t &failed, uint16_t &overflow) {
  adc = signalRows.dropped;
  motion = motionRows.dropped;
  failed = submitFailures;
  uint32_t total = uint32_t(adcOverflow) + uint32_t(fifoOverflow);
  overflow = total > UINT16_MAX ? UINT16_MAX : total;
}

BLECharacteristic *pDataCharacteristic;
BLECharacteristic *pControlCharacteristic;
BLECharacteristic *pBatteryCharacteristic;
BLECharacteristic *pIMUCharacteristic;

// Battery monitoring - stores latest ADC reading from A6
static volatile uint16_t latestBatteryRaw = 0;

// Battery averaging: log one battery value per completed data packet.
// Average all collected samples once per battery check interval
static uint32_t batteryWinStartMs = 0;
static uint32_t batteryWinSum = 0;
static uint16_t batteryWinCount = 0;
static uint16_t batteryAvgToSend = 0;  // Calibrated pin mV; 0 when not ready yet
static uint16_t isCharging = 0;        // 0 when not charging
static uint8_t lastBatteryPct = 255;   // 255 is unset
static uint8_t consecutiveChargingCheck = 3;
static TaskHandle_t ledBlinkTask = NULL;
static volatile int ledBlinkCycles = -1;  // -1=off, 0=indefinite, >0 = that many cycles

// Sample assembly state (reset on start/stop/disconnect)
static uint16_t last_vals[NUM_CHANNELS_MAX] = { 0 };
static uint32_t have_mask = 0;
static inline void resetSampleState() {
  have_mask = 0;
  for (uint8_t i = 0; i < NUM_CHANNELS_MAX; i++) {
    last_vals[i] = 0;
  }
}

// ----- ADC DMA (continuous mode) globals -----
static adc_continuous_handle_t adc_handle = nullptr;
static adc_cali_handle_t battery_cali_handle = nullptr;  // ADC1 channel 6 only
static bool batteryCalibrationAvailable = false;         // Set once during setup
static bool adc_started = false;
static SemaphoreHandle_t adc_data_semaphore = nullptr;

// Helper macros to parse DMA results as TYPE2 format on C3/C6
#define ADC_OUTPUT_TYPE ADC_DIGI_OUTPUT_FORMAT_TYPE2
#define ADC_GET_CHANNEL(p) ((p)->type2.channel)
#define ADC_GET_DATA(p) ((p)->type2.data)

// Forward declarations
static void adc_dma_init();
static void adc_dma_start();
static void adc_dma_stop();
static void handle_adc_dma_and_notify();
static inline uint16_t fix_raw_if_needed(uint16_t raw);
void sleepWhenLowBattery();

// requestConnParams() replaced updateConnParams() in core 3.3.7; older cores only have updateConnParams()
#if defined(ESP_ARDUINO_VERSION) && (ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 3, 7))
#define BLE_REQUEST_CONN_PARAMS(server, ...) (server)->requestConnParams(__VA_ARGS__)
#else
#define BLE_REQUEST_CONN_PARAMS(server, ...) (server)->updateConnParams(__VA_ARGS__)
#endif

class Subscription : public BLEDescriptorCallbacks {
  StreamEpoch &epoch;
public:
  explicit Subscription(StreamEpoch &value) : epoch(value) {}
  void onWrite(BLEDescriptor *descriptor) override {
    bool enabled = descriptor->getLength() == 2 && descriptor->getValue()[0] == 1 &&
                   descriptor->getValue()[1] == 0;
    if (enabled != bool(epoch)) epoch.set(enabled);
    if (!enabled && &epoch==&enhancedSubscription && StreamEpoch::tag(streaming.snapshot()))
      streaming.set(false);
  }
};

// Arduino-ESP32 3.2.0 reports esp_ble_gatts_send_indicate(..., false)
// synchronously through onStatus. SUCCESS_NOTIFY means submitted, not delivered.
class SubmitStatus : public BLECharacteristicCallbacks {
public:
  void onRead(BLECharacteristic *c) override {
    // Only advertise enhanced mode if one complete row and status both fit.
    if (c == pEnhanced && !streaming)
      c->setValue(peerMtu.load() >= 14u + 2u*(NUM_CHANNELS-1) ? "CDP2" : "CDP1");
  }
  bool accepted = false;
  void onStatus(BLECharacteristic *, Status status, uint32_t) override {
    accepted = status == Status::SUCCESS_NOTIFY;
  }
};
static SubmitStatus submitStatus;
static Subscription enhancedCCCD(enhancedSubscription);
static Subscription signalCCCD(signalSubscription), motionCCCD(motionSubscription);

static inline void addCCCD(BLECharacteristic *characteristic, BLEDescriptorCallbacks *cb = nullptr) {
  auto descriptor = new BLE2902();
  if (cb) {
    descriptor->setCallbacks(cb);
    characteristic->setCallbacks(&submitStatus);
  }
  characteristic->addDescriptor(descriptor);
}

// ----- BLE Server Callbacks -----
class MyServerCallbacks : public BLEServerCallbacks {
  void onConnect(BLEServer *pServer) override {
    pixels.setPixelColor(0, pixels.Color(0, PIXEL_BRIGHTNESS, 0));  // Green
    pixels.show();
    digitalWrite(LED_BUILTIN, HIGH);
    vTaskDelay(200 / portTICK_PERIOD_MS);
    digitalWrite(LED_BUILTIN, LOW);

    BLEDevice::stopAdvertising();  // Explicitly stop advertising
  }
#if defined(CONFIG_BLUEDROID_ENABLED)
  void onConnect(BLEServer *pServer, esp_ble_gatts_cb_param_t *param) override {
    peerId = param->connect.conn_id;
    peerMtu = 23;
    radio::connect(pServer, param);
    BLE_REQUEST_CONN_PARAMS(
      pServer,
      param->connect.remote_bda,
      0x0006,  // 6 * 1.25 ms = 7.5 ms
      0x000C,  // 12 * 1.25 ms = 15 ms
      0,
      BAND_TIMEOUT ? BAND_TIMEOUT : param->connect.conn_params.timeout);
  }
  void onMtuChanged(BLEServer *, esp_ble_gatts_cb_param_t *param) override {
    if (peerId == param->mtu.conn_id && param->mtu.mtu >= 23) peerMtu = param->mtu.mtu;
  }
#endif

  void onDisconnect(BLEServer *, esp_ble_gatts_cb_param_t *param) override {
    radio::disconnected(static_cast<uint8_t>(param->disconnect.reason));
  }
  void onDisconnect(BLEServer *pServer) override {
    streaming.set(false);
    peerId = UINT16_MAX;
    peerMtu = 23;
    enhancedSubscription.set(false);
    signalSubscription.set(false);
    motionSubscription.set(false);
    pixels.setPixelColor(0, pixels.Color(PIXEL_BRIGHTNESS, 0, 0));  // Red on disconnect
    pixels.show();
    // Vibrate twice on disconnect
    digitalWrite(LED_BUILTIN, HIGH);
    vTaskDelay(200 / portTICK_PERIOD_MS);
    digitalWrite(LED_BUILTIN, LOW);
    vTaskDelay(100 / portTICK_PERIOD_MS);
    digitalWrite(LED_BUILTIN, HIGH);
    vTaskDelay(200 / portTICK_PERIOD_MS);
    digitalWrite(LED_BUILTIN, LOW);

    ledBlinkCycles = -1;
    BLEDevice::startAdvertising();
  }
};

// ----- BLE Control Characteristic Callback -----
// Handles incoming commands ("START", "STOP", "WHORU", "STATUS")
class ControlCallback : public BLECharacteristicCallbacks {
  void onWrite(BLECharacteristic *characteristic) override {
    String cmd = characteristic->getValue();
    cmd.trim();
    cmd.toUpperCase();

    const uint8_t tag = cdp::startTag(cmd.c_str(), cmd.length(), enhancedSubscription, peerMtu, NUM_CHANNELS-1);
    const uint32_t epoch = streaming.snapshot();
    if (StreamEpoch::tag(epoch) && cmd == String("MARK ") + String(StreamEpoch::tag(epoch))) {
      markRequest.store(epoch);
      return;
    }
    if (cmd == "START" || tag) {
      if (streaming) return;
      pixels.setPixelColor(0, pixels.Color(0, 0, PIXEL_BRIGHTNESS));  // Blue
      pixels.show();
      ledBlinkCycles = -1;
      streaming.set(true, tag);
    } else if (cmd == "STOP") {
      pixels.setPixelColor(0, pixels.Color(0, PIXEL_BRIGHTNESS, 0));  // Green
      pixels.show();
      streaming.set(false);
    } else if (cmd == "WHORU") {
      characteristic->setValue("NPG-LITE");
      characteristic->notify();
    } else if (cmd == "STATUS") {
      characteristic->setValue(streaming ? "RUNNING" : "STOPPED");
      characteristic->notify();
    } else {
      characteristic->setValue("UNKNOWN COMMAND");
      characteristic->notify();
    }
  }
};

void neoPixelTask(void *parameter) {
  while (true) {
    if (ledBlinkCycles == -1) {
      vTaskDelay(100 / portTICK_PERIOD_MS);
      continue;
    }

    uint8_t cycles = 0;
    uint8_t fader = 100;
    bool decreasing = true;

    // run indefinitely when ledBlinkCycles == 0, else run ledBlinkCycles times
    while (ledBlinkCycles != -1 && (ledBlinkCycles == 0 || cycles < (uint8_t)ledBlinkCycles)) {
      pixels.setPixelColor(PIXEL_COUNT - 1, pixels.Color(fader, 0, 0));
      pixels.show();
      vTaskDelay(20 / portTICK_PERIOD_MS);

      if (decreasing) {
        fader = fader - 2;
        if (fader < 10) {
          decreasing = false;
        }
      } else {
        fader = fader + 2;
        if (fader > 100) {
          decreasing = true;
          cycles++;
        }
      }
    }

    // If it was a finite request, clear neopixel after completion
    if (ledBlinkCycles > 0) {
      pixels.clear();
      pixels.show();
      ledBlinkCycles = -1;  // stop repeating the 10-cycle blink forever
    }
  }
}

// -------Battery Functions-------

// Check battery status while streaming and notify every 10 seconds
void checkBatteryAndDisconnect() {
  if (batteryAvgToSend == 0)
    return;

  float voltage = (batteryAvgToSend / 1000.0) * 2;
  voltage += 0.05f;
  float percentage = ceil(interpolatePercentage(voltage));

  // Send decreased battery percentage immediately
  // Send increased battery percentage after 4 consecutive increases
  uint8_t currentBatteryPct = (uint8_t)percentage;

  if (lastBatteryPct == 255) {
    // First valid percentage
    lastBatteryPct = currentBatteryPct;
    isCharging = 0;
  } else if (currentBatteryPct <= lastBatteryPct) {
    lastBatteryPct = currentBatteryPct;
    isCharging = 0;
  } else  // currentBatteryPct > lastBatteryPct
  {
    if (isCharging >= consecutiveChargingCheck) {
      lastBatteryPct = currentBatteryPct;
    }
    isCharging++;
  }

  // Send battery percentage as single byte
  uint8_t batteryByte = lastBatteryPct;
  pBatteryCharacteristic->setValue(&batteryByte, 1);
  pBatteryCharacteristic->notify();
  if (percentage > 70.0) {
    ledBlinkCycles = -1;
    pixels.setPixelColor(PIXEL_COUNT - 1, pixels.Color(0, PIXEL_BRIGHTNESS, 0));  // Green when above 70%
    pixels.show();
  } else if (percentage <= 70.0 && percentage > 20.0) {
    ledBlinkCycles = -1;
    pixels.setPixelColor(PIXEL_COUNT - 1, pixels.Color(15, 4, 0));  // Orange when between 20 and 70
    pixels.show();
  } else if (percentage <= 20.0 && percentage > 10.0) {
    ledBlinkCycles = -1;
    pixels.setPixelColor(PIXEL_COUNT - 1, pixels.Color(PIXEL_BRIGHTNESS, 0, 0));  // Red when below 20%
    pixels.show();
  } else if (percentage <= 10.0 && percentage >= STREAMING_MIN_BATTERY) {
    ledBlinkCycles = 0;  // blink until battery is in the range of 5-10%
  } else if (percentage < STREAMING_MIN_BATTERY) {
    // Stop streaming
    streaming.set(false);

    // Stop ADC since loop() won't run again before deep sleep
    adc_dma_stop();

    // Stop advertising to save power while blinking before deep sleep
    BLEDevice::stopAdvertising();

    // Disconnect BLE client if connected
    if (pBLEServer != nullptr && pBLEServer->getConnectedCount() > 0) {
      // Get connection ID from first connected client
      std::map<uint16_t, conn_status_t> peerDevices = pBLEServer->getPeerDevices(false);
      for (auto const &entry : peerDevices) {
        uint16_t connId = entry.first;
        pBLEServer->disconnect(connId);  // Use public disconnect method
      }
    }
    sleepWhenLowBattery();
  }
}

// Set device to deep sleep when battery is low
void sleepWhenLowBattery() {
  ledBlinkCycles = 10;          // request 10 cycles (task runs the algo)
  while (ledBlinkCycles != -1)  // wait until task finishes
  {
    vTaskDelay(50 / portTICK_PERIOD_MS);
  }
  esp_deep_sleep_start();  // Enter deep sleep after blinking sequence
}

// Check battery on boot and go to deep sleep if battery < BOOT_MIN_BATTERY
void checkInitialBattery() {
  // Own the one-shot unit explicitly and release it before DMA takes ADC1.
  // Raw ADC codes are not mV. Do not stream without a usable battery monitor.
  if (!batteryCalibrationAvailable) { sleepWhenLowBattery(); return; }
  adc_oneshot_unit_handle_t unit = nullptr;
  adc_oneshot_unit_init_cfg_t cfg{};
  cfg.unit_id = ADC_UNIT_1;
  adc_oneshot_chan_cfg_t channel{};
  channel.atten = ADC_ATTEN_DB_11;
  channel.bitwidth = ADC_BITWIDTH_12;
  bool valid = adc_oneshot_new_unit(&cfg, &unit) == ESP_OK &&
               adc_oneshot_config_channel(unit, ADC_CHANNEL_6, &channel) == ESP_OK;
  uint32_t count = 0, sum = 0, start = millis();
  while (valid && millis()-start < 100) {
    int raw = 0, mv = 0;
    valid = adc_oneshot_read(unit, ADC_CHANNEL_6, &raw) == ESP_OK &&
            adc_cali_raw_to_voltage(battery_cali_handle,raw,&mv) == ESP_OK && mv > 0;
    if (valid) { sum += mv; ++count; }
  }
  if (unit && adc_oneshot_del_unit(unit) != ESP_OK) valid = false;
  if (!valid || !count) { sleepWhenLowBattery(); return; }
  float voltage = (float(sum)/count) * 0.002f + 0.05f;
  float initialBatteryPercentage = ceil(interpolatePercentage(voltage));  // Calculate battery percentage from LUT

  // If battery is low, slowly blink the neopixel
  if (initialBatteryPercentage < BOOT_MIN_BATTERY) {
    sleepWhenLowBattery();
  }
}

// --------Check for Beast Playmate-------

void checkChannelCount() {
  isBeastPlaymate = false;
  // Check for Beast Playmate (6 channels)
  pinMode(A3, INPUT_PULLUP);
  pinMode(A4, INPUT_PULLUP);
  pinMode(A5, INPUT_PULLUP);
  for (int i = 0; i < 10; i++) {  // Collect samples for 10ms
    if (digitalRead(A3) == LOW)
      isBeastPlaymate = true;
    if (digitalRead(A4) == LOW)
      isBeastPlaymate = true;
    if (digitalRead(A5) == LOW)
      isBeastPlaymate = true;
    vTaskDelay(1 / portTICK_PERIOD_MS);
  }
  // Restore high-impedance inputs before ADC use
  pinMode(A3, INPUT);
  pinMode(A4, INPUT);
  pinMode(A5, INPUT);
  // Configure active channels and packet sizes
  if (isBeastPlaymate)
    NUM_CHANNELS = 7;
  else
    NUM_CHANNELS = 4;

}


LIS3DH IMU(I2C_MODE, 0x19);
static bool motionReady = false;
static uint32_t lastMotionPoll;
static FifoClock motionClock;

// The sensor still samples at 100 Hz. Poll its hardware FIFO every five
// periods in loop(), avoiding a second BLE sender and a racing FIFO reset.
static void drainMotion() {
  if (!motionReady || !(motionEpoch & 1)) return;
  uint32_t now = millis();
  if (now - lastMotionPoll < 5000u / chords::motionHz) return;
  lastMotionPoll = now;
  uint8_t status = IMU.fifoGetStatus();
  if (status & 0x40) fifoOverflow.increment();  // OVRN_FIFO: full, not a row count
  const uint32_t anchor = micros();
  unsigned count = (status & 0x40) ? 32 : status & 0x1f;
  const uint32_t first = motionClock.first(anchor,count,1000000u/chords::motionHz);
  for (unsigned i = 0; i < count; ++i) {
    uint16_t xyz[] = {uint16_t(IMU.readRawAccelX()), uint16_t(IMU.readRawAccelY()),
                      uint16_t(IMU.readRawAccelZ())};
    motionRows.push(xyz, 3, first + i*(1000000u/chords::motionHz));
  }
}

class InfoCallbacks : public BLECharacteristicCallbacks {
  void onRead(BLECharacteristic *c) override {
    uint8_t data[20]{};
    chords::encode(data, NUM_CHANNELS - 1, motionReady ? chords::motionHz : 0, streaming);
    c->setValue(data, sizeof(data));
  }
};

void imu_task_setup() {
  IMU.settings.adcEnabled = 0;
  IMU.settings.tempEnabled = 0;
  IMU.settings.accelSampleRate = chords::motionHz;
  IMU.settings.accelRange = 2;         //Max G force readable.  Can be: 2, 4, 8, 16
  IMU.settings.xAccelEnabled = 1;
  IMU.settings.yAccelEnabled = 1;
  IMU.settings.zAccelEnabled = 1;
  //FIFO control settings
  IMU.settings.fifoEnabled = 1;
  IMU.settings.fifoThreshold = 5;  //Can be 0 to 32
  IMU.settings.fifoMode = 2;

  if (IMU.begin() == IMU_SUCCESS) {
    IMU.fifoBegin();
    IMU.fifoEnd();  // bypass until a subscribed session starts
    motionReady = true;
    pixels.setPixelColor(2, pixels.Color(0, PIXEL_BRIGHTNESS, 0));
    pixels.show();
  }
}
void setup() {
  // ----- LEDs -----
  pixels.begin();
  pixels.clear();

  xTaskCreatePinnedToCore(neoPixelTask, "NeoPixelTask", 2048, NULL, 1, &ledBlinkTask, 0);

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);


  checkChannelCount();  // Check for Beast Playmate

  // Battery calibration (ADC1 CH6 / A6), used by both the boot check and the DMA path
  adc_cali_curve_fitting_config_t cali_cfg = {};
  cali_cfg.unit_id = ADC_UNIT_1;
  cali_cfg.chan = ADC_CHANNEL_6;
  cali_cfg.atten = ADC_ATTEN_DB_11;
  cali_cfg.bitwidth = ADC_BITWIDTH_12;

  esp_err_t err = adc_cali_create_scheme_curve_fitting(&cali_cfg, &battery_cali_handle);
  if (err == ESP_OK) {
    batteryCalibrationAvailable = true;
  } else {
    batteryCalibrationAvailable = false;
    battery_cali_handle = nullptr;
  }

  checkInitialBattery();  // Check initial battery status

  pixels.setPixelColor(0, pixels.Color(PIXEL_BRIGHTNESS, 0, 0));  // Red (power on)
  pixels.show();

  // Create binary semaphore for ADC data ready signaling
  adc_data_semaphore = xSemaphoreCreateBinary();

  if (adc_data_semaphore == nullptr) {
    while (1)
      ;  // Halt
  }

  esp_read_mac(mac, ESP_MAC_EFUSE_FACTORY);

  // ----- BLE-only memory footprint (free Classic BT) -----
  esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT);

  // ----- Initialize BLE -----
  char deviceName[36];
  if (isBeastPlaymate)
    sprintf(deviceName, "NPG-Lite-Band-6CH:%02X:%02X", mac[4], mac[5]);
  else
    sprintf(deviceName, "NPG-Lite-Band-3CH:%02X:%02X", mac[4], mac[5]);
  BLEDevice::init(deviceName);

  BLEDevice::setCustomGapHandler(radio::gap);
  BLEDevice::setPower(BLE_TX_POWER, ESP_BLE_PWR_TYPE_DEFAULT);
  BLEDevice::setPower(BLE_TX_POWER, ESP_BLE_PWR_TYPE_ADV);
  BLEDevice::setPower(BLE_TX_POWER, ESP_BLE_PWR_TYPE_SCAN);

  // larger MTU for efficiency (doesn't change packet format)
  BLEDevice::setMTU(500);

  pBLEServer = BLEDevice::createServer();
  pBLEServer->setCallbacks(new MyServerCallbacks());
  BLEService *pService = pBLEServer->createService(BLEUUID(SERVICE_UUID), 32);

  // Data Characteristic (Notify only) for ADC data
  pDataCharacteristic = pService->createCharacteristic(
    DATA_CHAR_UUID,
    BLECharacteristic::PROPERTY_NOTIFY);
  addCCCD(pDataCharacteristic, &signalCCCD);

  // Control Characteristic (Read/Write/Notify)
  pControlCharacteristic = pService->createCharacteristic(
    CONTROL_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_NOTIFY);
  pControlCharacteristic->setCallbacks(new ControlCallback());
  addCCCD(pControlCharacteristic);

  // IMU Characteristic (notify only) for raw accel and gyro
  pIMUCharacteristic = pService->createCharacteristic(
    IMU_CHAR_UUID,
    BLECharacteristic::PROPERTY_NOTIFY);
  addCCCD(pIMUCharacteristic, &motionCCCD);

  // Battery Characteristic (Read/Notify)
  pBatteryCharacteristic = pService->createCharacteristic(
    BATTERY_CHAR_UUID,
    BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  addCCCD(pBatteryCharacteristic);

  // Finish sensor discovery before a client can read INFO.
  if (Wire.begin(SDA, SCL)) {
    Wire.setClock(400000);
    imu_task_setup();
  }
  if (!motionReady) {
    pixels.setPixelColor(2, pixels.Color(PIXEL_BRIGHTNESS, 0, 0));
    pixels.show();
  }
  BLECharacteristic *info = pService->createCharacteristic(chords::infoUuid, BLECharacteristic::PROPERTY_READ);
  info->setCallbacks(new InfoCallbacks());
  auto *health = pService->createCharacteristic("ccda99dc-7cc6-458e-ab71-55c54d749304", BLECharacteristic::PROPERTY_READ);
  health->setCallbacks(new radio::Health());
  auto *queues = pService->createCharacteristic("ccda99dc-7cc6-458e-ab71-55c54d749305", BLECharacteristic::PROPERTY_READ);
  queues->setCallbacks(new QueueHealth());
  pEnhanced = pService->createCharacteristic("ccda99dc-7cc6-458e-ab71-55c54d749307",
      BLECharacteristic::PROPERTY_READ | BLECharacteristic::PROPERTY_NOTIFY);
  pEnhanced->setValue("CDP2");
  addCCCD(pEnhanced, &enhancedCCCD);
  pService->start();

  // Advertise the device name at a fixed 185 ms interval (same API on Bluedroid and NimBLE)
  BLEAdvertising *pAdvertising = BLEDevice::getAdvertising();
  pAdvertising->setMinInterval(ADV_INTERVAL);
  pAdvertising->setMaxInterval(ADV_INTERVAL);
  BLEDevice::startAdvertising();


}
static uint32_t scanTime;
static bool startPending;
static uint32_t lastReport;
static uint16_t seenAdc, seenFifo;
static void syncSession() {
  const uint32_t next = streaming.snapshot();
  const bool framed = StreamEpoch::tag(next) != 0;
  const uint32_t signal = framed ? enhancedSubscription.snapshot() : signalSubscription.snapshot();
  const uint32_t motion = framed ? signal : motionSubscription.snapshot();
  bool restart = sessionEpoch != next;
  if (restart && framed) { seenAdc = adcOverflow; seenFifo = fifoOverflow; }
  if (restart || signalEpoch != signal) {
    // Recreate the DMA pool too: queued conversions predate this epoch.
    adc_dma_stop();
    resetSampleState();
    signalRows.reset();
    signalEpoch = signal;
    scanTime = micros();
    if (next & 1) adc_dma_start();  // battery acquisition even without a CCCD
  }
  if (restart || motionEpoch != motion) {
    motionRows.reset();
    motionClock.reset();
    motionEpoch = motion;
    if (motionReady) {
      IMU.fifoEnd();
      if (next & motion & 1) IMU.fifoStartRec();
      lastMotionPoll = millis();
    }
  }
  if (restart) {
    if (framed) {
      signalRows.dropped.n.store(0); motionRows.dropped.n.store(0);
      startPending = true; lastReport = millis();
    } else if (StreamEpoch::tag(sessionEpoch)) pEnhanced->setValue("CDP2");
    sampleIndex = 0;
    batteryWinStartMs = millis();
    batteryWinSum = batteryWinCount = batteryAvgToSend = isCharging = 0;
    lastBatteryPct = 255;
    sessionEpoch = next;
  }
}

static bool currentSession() {
  return (sessionEpoch & 1) && streaming.snapshot() == sessionEpoch &&
         (StreamEpoch::tag(sessionEpoch) ? ((signalEpoch & 1) && enhancedSubscription.snapshot()==signalEpoch) :
          (signalSubscription.snapshot() == signalEpoch && motionSubscription.snapshot() == motionEpoch));
}

static void pumpStreams() {
  static bool motionFirst = false;
  const uint32_t id = peerId.load();
  if (id == UINT16_MAX) return;
  // Bound work per pass and alternate first choice even after a rejection.
  // Zero credits is backpressure, not a failed submission.
  for (unsigned budget = 0; budget < 4 && currentSession(); ++budget) {
    static bool waiting = false;
    if (!esp_ble_get_cur_sendable_packets_num(id)) {
      if (!waiting && (signalRows.size() || motionRows.size())) { blocked.increment(); waiting = true; }
      return;
    }
    waiting = false;
    bool motion = motionFirst;
    auto submit = [&](uint8_t *bytes, unsigned length) {
      BLECharacteristic *c = StreamEpoch::tag(sessionEpoch) ? pEnhanced : (motion ? pIMUCharacteristic : pDataCharacteristic);
      c->setValue(bytes, length);
      if (!currentSession() || peerId != id) return false;
      if (c->getLength() != length) { submitFailures.increment(); return false; }
      submitStatus.accepted = false;
      c->notify();
      if (!submitStatus.accepted) submitFailures.increment();
      return submitStatus.accepted;
    };
    const uint8_t tag = StreamEpoch::tag(sessionEpoch);
    const bool drain = tag && markRequest.load()==sessionEpoch;
    const bool marker = drain && !signalRows.size() && !motionRows.size() && !startPending;
    if (tag && (startPending || marker || millis()-lastReport >= 1000)) {
      const uint16_t a=adcOverflow, m=fifoOverflow;
      uint8_t status[19] = {3,tag};
      cdp::put(status+2,signalRows.next()); cdp::put(status+6,micros());
      // Once saturated, an unchanged counter can no longer certify integrity.
      const bool uncertain = a != seenAdc || m != seenFifo || a == UINT16_MAX || m == UINT16_MAX ||
                             signalRows.dropped == UINT16_MAX || motionRows.dropped == UINT16_MAX;
      status[10] = (startPending ? 16 : marker ? 32 : 0) | (uncertain ? 4 : 0);
      cdp::put(status+11,motionRows.next());
      cdp::put(status+15,signalRows.dropped,2); cdp::put(status+17,motionRows.dropped,2);
      if (!submit(status,sizeof(status))) return;
      // A successfully submitted notification can still be lost. Keep the
      // overflow latch through the boundary that authorizes normal export.
      if (marker) { markRequest.store(0); seenAdc=a; seenFifo=m; }
      startPending=false; lastReport=millis();
      continue;
    }
    auto send = [&]() {
      if (motion) return (motionEpoch & 1) ? motionRows.send(peerMtu, drain && motionRows.size()<5 ? motionRows.size() : 5, submit, millis(), chords::motionHz, tag, 2) : Tx::Waiting;
      return (signalEpoch & 1) ? signalRows.send(peerMtu, drain && signalRows.size()<BLOCK_COUNT ? signalRows.size() : BLOCK_COUNT, submit, millis(), chords::signalHz, tag, 1) : Tx::Waiting;
    };
    Tx result = send();
    if (result == Tx::Waiting) {
      motion = !motion;
      result = send();
    }
    motionFirst = !motion;
    if (result != Tx::Accepted) return;
  }
}

void loop() {
  syncSession();
  if (!(sessionEpoch & 1)) {
    depths = 0;
    vTaskDelay(pdMS_TO_TICKS(10));
    return;
  }
  // Wake on DMA or a short timeout for FIFO polling and congestion recovery.
  xSemaphoreTake(adc_data_semaphore, pdMS_TO_TICKS(2));
  if (!currentSession()) return;
  handle_adc_dma_and_notify();
  drainMotion();
  const uint32_t prev = peaks.load();
  const uint32_t s = signalRows.size(), m = motionRows.size();
  peaks = (s > (prev & 65535u) ? s : (prev & 65535u)) |
          ((m > (prev >> 16) ? m : (prev >> 16)) << 16);
  pumpStreams();
  depths = signalRows.size() | (motionRows.size() << 16);
  unsigned long currentMillis = millis();
  if (currentSession() && currentMillis - lastBatteryCheck >= BATTERY_CHECK_INTERVAL) {
    lastBatteryCheck = currentMillis;
    checkBatteryAndDisconnect();
  }
}

// ----- ADC DMA implementation -----

// Maps physical ADC channel id → logical index 0..NUM_CHANNELS-1
static int8_t hw2idx[10];

static const uint8_t hw_chs_4[4] = { 0, 1, 2, 6 };           // Configuration for 3 BioAmp Channels
static const uint8_t hw_chs_7[7] = { 0, 1, 2, 3, 4, 5, 6 };  // Configuration for 6 BioAmp Channels

static void adc_dma_init() {

  static adc_digi_pattern_config_t pattern[NUM_CHANNELS_MAX];
  const uint8_t *hw_chs = (NUM_CHANNELS == 7) ? hw_chs_7 : hw_chs_4;  // Use appropriate channel configuration

  // Build pattern from the single channel list
  for (int i = 0; i < NUM_CHANNELS; i++) {
    pattern[i].atten = ADC_ATTEN_DB_11;
    pattern[i].channel = hw_chs[i];  // Use physical channel id
    pattern[i].unit = ADC_UNIT_1;
    pattern[i].bit_width = ADC_BITWIDTH_12;
  }

  for (int i = 0; i < (int)sizeof(hw2idx); i++)
    hw2idx[i] = -1;
  for (int i = 0; i < NUM_CHANNELS; i++)
    hw2idx[hw_chs[i]] = i;

  // Create driver handle and configure continuous conversion
  adc_continuous_handle_cfg_t handle_cfg = {
    .max_store_buf_size = NUM_CHANNELS * SOC_ADC_DIGI_RESULT_BYTES * BLOCK_COUNT * 5,
    .conv_frame_size = NUM_CHANNELS * SOC_ADC_DIGI_RESULT_BYTES * BLOCK_COUNT,
#if defined(ESP_IDF_VERSION) && (ESP_IDF_VERSION >= ESP_IDF_VERSION_VAL(5, 3, 0))
    .flags = { .flush_pool = 1 },  // Only for newer IDF that supports it
#endif
  };
  if (adc_handle == nullptr) {
    ESP_ERROR_CHECK(adc_continuous_new_handle(&handle_cfg, &adc_handle));
  }

  adc_continuous_evt_cbs_t cbs = {
    .on_conv_done = [](adc_continuous_handle_t handle,
                       const adc_continuous_evt_data_t *edata,
                       void *user_data) -> bool {
      BaseType_t xHigherPriorityTaskWoken = pdFALSE;
      xSemaphoreGiveFromISR(adc_data_semaphore, &xHigherPriorityTaskWoken);
      return (xHigherPriorityTaskWoken == pdTRUE);  // Yield if higher priority task woken
    },
    .on_pool_ovf = [](adc_continuous_handle_t, const adc_continuous_evt_data_t *, void *) -> bool {
      adcOverflow.increment();
      return false;
    },
  };
  ESP_ERROR_CHECK(adc_continuous_register_event_callbacks(adc_handle, &cbs, nullptr));

  adc_continuous_config_t dig_cfg = {
    .pattern_num = NUM_CHANNELS,
    .adc_pattern = pattern,
    // total sample rate = per-channel * number of channels
    .sample_freq_hz = (uint32_t)(chords::signalHz * NUM_CHANNELS),  // Includes battery
    .conv_mode = ADC_CONV_SINGLE_UNIT_1,
    .format = ADC_OUTPUT_TYPE,  // TYPE2 (unit, channel, data)
  };
  ESP_ERROR_CHECK(adc_continuous_config(adc_handle, &dig_cfg));
}

static void adc_dma_start() {
  // Reinitialize ADC if it was deinited
  if (adc_handle == nullptr) {
    adc_dma_init();
  }

  if (adc_handle && !adc_started) {
    ESP_ERROR_CHECK(adc_continuous_start(adc_handle));
    adc_started = true;
  }
}

static void adc_dma_stop() {
  if (adc_handle && adc_started) {
    ESP_ERROR_CHECK(adc_continuous_stop(adc_handle));
    adc_started = false;

    // DEINITIALIZE ADC to save power
    ESP_ERROR_CHECK(adc_continuous_deinit(adc_handle));
    adc_handle = nullptr;
  }
}

static inline uint16_t fix_raw_if_needed(uint16_t raw) {
#if defined(CONFIG_IDF_TARGET_ESP32C6)
  // Optional: match your prior scaling workaround for C6 rev1 if needed
  if (chiprev == 1) {
    // scale raw (0..~3249) to 0..4095
    uint32_t v = (uint32_t)raw * 4095u / 3249u;
    if (v > 4095u)
      v = 4095u;
    return (uint16_t)v;
  }
#endif
  return raw;
}

static void handle_adc_dma_and_notify() {
  // Assemble Channel data into sample packets
  // use global last_vals/have_mask
  const uint32_t FULL_MASK = (1u << NUM_CHANNELS) - 1;
  alignas(4) uint8_t dma_buf[NUM_CHANNELS_MAX * SOC_ADC_DIGI_RESULT_BYTES * BLOCK_COUNT];

  // Five frames fit in the pool. Always finish each read, even if full.
  for (unsigned read = 0; read < 5; ++read) {
    // Read whatever DMA has buffered
    uint32_t ret_len = 0;

    esp_err_t ret = adc_continuous_read(adc_handle, dma_buf, sizeof(dma_buf), &ret_len, 0);
    if (ret != ESP_OK || ret_len == 0) {
      break;
    }

    for (uint32_t i = 0; i + SOC_ADC_DIGI_RESULT_BYTES <= ret_len; i += SOC_ADC_DIGI_RESULT_BYTES) {
      auto *p = (const adc_digi_output_data_t *)&dma_buf[i];
      uint8_t ch_hw = ADC_GET_CHANNEL(p);  // physical channel id from TYPE2
      uint16_t raw = ADC_GET_DATA(p);

      // map physical channel → logical index (0..NUM_CHANNELS-1)
      int8_t idx = (ch_hw < (uint8_t)sizeof(hw2idx)) ? hw2idx[ch_hw] : -1;
      if (idx >= 0 && idx < (int8_t)NUM_CHANNELS) {
        // Never combine an incomplete scan and a subsequent conversion.
        if (have_mask != ((1u << idx)-1u)) {
          have_mask = 0;
          fifoOverflow.increment(); // unknown discontinuity, not a dropped-row count
          if (idx != 0) continue;
        }
        // Apply fix only to BioAmp channels (A0-A5), NOT battery (A6)
        if (idx < (NUM_CHANNELS - 1)) {
          last_vals[idx] = fix_raw_if_needed(raw);
        } else {
          last_vals[idx] = raw;  // Battery channel: use raw value
        }
        have_mask |= (1u << idx);

        // Track latest battery raw for reference/debug (averaging happens per completed packet)
        if (idx == (NUM_CHANNELS - 1)) {
          latestBatteryRaw = last_vals[idx];
        }
      }

      if (have_mask == FULL_MASK) {
        // Queue service time is not sample time. Anchor the nominal conversion
        // clock once per DMA start, not once per read of a backlogged pool.
        scanTime += 1000000u/chords::signalHz;
        if (signalEpoch & 1) signalRows.push(last_vals, NUM_CHANNELS - 1, scanTime);
        sampleIndex++;

        if (sampleIndex >= BLOCK_COUNT) {
          sampleIndex = 0;

          // Log one battery value per completed packet, using the mode selected at boot.
          if (NUM_CHANNELS > 0) {
            uint16_t batt = last_vals[NUM_CHANNELS - 1];
            int mv = 0;
            if (!batteryCalibrationAvailable || adc_cali_raw_to_voltage(battery_cali_handle,batt,&mv) != ESP_OK || mv <= 0) {
              streaming.set(false);
              adc_dma_stop();
              sleepWhenLowBattery();
              return;
            }
            batteryWinSum += mv;
            batteryWinCount++;
          }

          // Every BATTERY_CHECK_INTERVAL, compute window average and update latch (decreasing-only)
          uint32_t nowMs = millis();
          if ((uint32_t)(nowMs - batteryWinStartMs) >= (uint32_t)BATTERY_CHECK_INTERVAL) {
            if (batteryWinCount > 0) {
              uint16_t currentAvg = (uint16_t)(batteryWinSum / batteryWinCount);
              batteryAvgToSend = currentAvg;
            }

            // Reset window
            batteryWinStartMs = nowMs;
            batteryWinSum = 0;
            batteryWinCount = 0;
          }

        }
        have_mask = 0;  // reset for next triplet
      }
    }
  }
}
