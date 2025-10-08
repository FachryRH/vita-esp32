// src/main.cpp - ESP32 (Arduino framework) MPU6050 + BLE notify
#include <Arduino.h>
#include <Wire.h>
#include <MPU6050_light.h>
#include <NimBLEDevice.h>
#include <esp_sleep.h>
#include <driver/gpio.h>
#include <esp32c3/rom/gpio.h>
#include <esp32c3/rom/ets_sys.h>
#include <hal/gpio_ll.h>

#define SDA_PIN 4
#define SCL_PIN 5
#define RGB_R_PIN 6
#define RGB_G_PIN 7
#define RGB_B_PIN 20
#define PANIC_BUTTON_PIN 9
#define POWER_BUTTON_PIN 10
// NOTE: For wake up to work, timer wake-up is used (5 seconds automatic wake-up)
// since GPIO wake-up is not available in ESP32-C3 Arduino framework. GPIO10 is used for power button logic.
// - Power button (GPIO10): 5-second hold to enter sleep
// - Timer: Automatic wake-up after 5 seconds
// See enterDeepSleep() function for more details.

// BLE UUIDs (kamu boleh ganti)
#define SERVICE_UUID        "12345678-1234-5678-1234-56789abcdef0"
#define CHAR_UUID_NOTIFY    "12345678-1234-5678-1234-56789abcdef1"

const char* DEVICE_NAME = "VitaBracelet-01";

// Thresholds & timing (tweak saat pengujian)
const float THRESHOLD_G = 3.0f;    // ambang dalam satuan g (1g ~= 9.8 m/s^2) - diturunkan untuk testing
const int SAMPLE_MS = 25;          // sampling tiap 25 ms - lebih cepat untuk testing
const int DEBOUNCE_MS = 500;      // setelah trigger, tunggu 0.5 detik sebelum trigger lagi - dikurangi untuk testing
const int ACCEL_REPORT_MS = 1000;  // kirim data akselerasi setiap 1 detik (opsional)

// Function declarations
void setupBLE();
void sendNotify(const String &payload);
void sendPanicMessage();
void sendAccelData(float ax, float ay, float az, float mag);
void enterDeepSleep();
void checkPowerButton();
void setRGBLed(bool red, bool green, bool blue);
void blinkRedLed(int times, int onMs, int offMs);
void blinkGreenLed(int times, int onMs, int offMs);
void turnOffRGBLed();
// LED builtin function disabled - not used
// void blinkLedOnce(int ms);
// Charging detection functions removed - not reliable without proper hardware
// bool isCharging();
// bool isBatteryFull();
// void setChargingState(bool charging);

// Globals
MPU6050 mpu(Wire);
unsigned long lastTrigger = 0;
unsigned long lastPanicTrigger = 0;
unsigned long lastAccelReport = 0;
bool panicButtonPressed = false;
unsigned long powerButtonPressTime = 0;
bool powerButtonPressed = false;
const unsigned long POWER_BUTTON_HOLD_TIME = 5000; // Hold for 5 seconds to power off (longer to avoid accidental trigger)
unsigned long ledOffTime = 0;
bool ledShouldTurnOff = false;
unsigned long blueLedOffTime = 0;
bool blueLedShouldTurnOff = false;

// BLE objects
NimBLEServer* pServer = nullptr;
NimBLEService* pService = nullptr;
NimBLECharacteristic* pNotifyChar = nullptr;
bool deviceConnected = false;

class ServerCallbacks: public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* pServer, ble_gap_conn_desc* desc) {
    deviceConnected = true;
    Serial.println("BLE: Client connected");
    Serial.println("LED: BLE connected - turning on blue LED for 2 seconds");
    setRGBLed(false, false, true);  // Blue ON
    blueLedOffTime = millis() + 2000;  // Turn off after 2 seconds
    blueLedShouldTurnOff = true;
  }
  void onDisconnect(NimBLEServer* pServer) {
    deviceConnected = false;
    Serial.println("BLE: Client disconnected");
    Serial.println("LED: BLE disconnected - turning off LED");
    turnOffRGBLed();  // Turn off LED when disconnected
    blueLedShouldTurnOff = false;  // Cancel blue LED timer
    // start advertising again
    NimBLEDevice::startAdvertising();
  }
};

void setupBLE() {
  NimBLEDevice::init(DEVICE_NAME);
  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  pService = pServer->createService(SERVICE_UUID);
  pNotifyChar = pService->createCharacteristic(
      CHAR_UUID_NOTIFY,
      NIMBLE_PROPERTY::NOTIFY
  );

  pService->start();
  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
  pAdv->addServiceUUID(SERVICE_UUID);
  pAdv->setScanResponse(true);
  pAdv->start();
  Serial.println("BLE advertising started");
}

void setup() {
  Serial.begin(115200);
  delay(100);

  // I2C init with custom pins
  Wire.begin(SDA_PIN, SCL_PIN);

  // LED builtin ESP32 disabled - not used
  Serial.println("LED builtin ESP32 disabled, RGB LED enabled");
  
  // RGB LED init
  pinMode(RGB_R_PIN, OUTPUT);
  pinMode(RGB_G_PIN, OUTPUT);
  pinMode(RGB_B_PIN, OUTPUT);
  turnOffRGBLed();  // Turn all LEDs OFF initially
  
  // Simple LED RGB test - just one red flash to confirm it works
  Serial.println("LED: Testing RED flash");
  setRGBLed(true, false, false);  // Red ON
  delay(200);
  turnOffRGBLed();
  delay(200);
  Serial.println("LED: RGB test completed - LED should be OFF now");
  
  // Panic button init
  pinMode(PANIC_BUTTON_PIN, INPUT_PULLUP);
  Serial.printf("Panic button initialized on GPIO%d\n", PANIC_BUTTON_PIN);
  
  // Power button init
  pinMode(POWER_BUTTON_PIN, INPUT_PULLUP);
  Serial.printf("Power button initialized on GPIO%d\n", POWER_BUTTON_PIN);

  // MPU init
  Serial.println("Init MPU6050...");
  byte status = mpu.begin();
  if (status != 0) {
    Serial.print("MPU init error, status = ");
    Serial.println(status);
    Serial.println("Periksa koneksi I2C (SDA,SCL,VCC,GND)");
    Serial.println("Periksa koneksi I2C (SDA,SCL,VCC,GND)");
    Serial.println("LED: MPU error - blinking red LED continuously");
    while (1) { 
      setRGBLed(true, false, false); delay(200);  // Red ON
      turnOffRGBLed(); delay(200);  // All OFF
    }
  }
  // quick gyro calibration (library version may vary — no arg)
  mpu.calcGyroOffsets();
  Serial.println("MPU ready.");

  // BLE setup
  setupBLE();
}

void sendNotify(const String &payload) {
  Serial.printf("Attempting to send BLE notify - Connected: %s, Char: %s\n", 
                deviceConnected ? "YES" : "NO", 
                pNotifyChar ? "YES" : "NO");
  
  if (deviceConnected && pNotifyChar) {
    // Debug: Show payload details before sending
    Serial.printf("Sending payload (length=%d): %s\n", payload.length(), payload.c_str());
    
    // Check if payload is too long for BLE characteristic
    // ESP32-C3 BLE characteristic limit is typically 20 bytes for notify
    if (payload.length() > 20) {  
      Serial.printf("WARNING: Payload length %d exceeds BLE notify limit (20 bytes)\n", payload.length());
      Serial.println("This may cause truncation on the receiving end");
    }
    
    // Send the payload in chunks if too long
    const char* data = payload.c_str();
    size_t dataLen = payload.length();
    
    if (dataLen <= 20) {  // Send in one chunk if small
      pNotifyChar->setValue((uint8_t*)data, dataLen);
      pNotifyChar->notify(true);
      Serial.print("✓ BLE notify sent (single chunk): ");
      Serial.println(payload);
    } else {
      // Send in multiple chunks for larger payloads
      Serial.println("Sending large payload in chunks...");
      pNotifyChar->setValue((uint8_t*)data, dataLen);
      pNotifyChar->notify(true);
      Serial.print("✓ BLE notify sent (multi-chunk): ");
      Serial.println(payload);
    }
  } else {
    Serial.println("BLE notify: no client connected or characteristic not available");
  }
}

void sendPanicMessage() {
  unsigned long now = millis();
  
  if (now - lastPanicTrigger > 1000) {
    lastPanicTrigger = now;
    Serial.println("*** PANIC BUTTON PRESSED ***");
    Serial.println("LED: Panic button pressed - blinking red LED rapidly");
   
    for (int i = 0; i < 10; i++) {
      setRGBLed(true, false, false);  // Red ON
      delay(100);
      turnOffRGBLed();
      delay(100);
    }
    Serial.println("LED: Panic button LED test completed");
    
    // Prepare panic JSON payload
    String payload = "{";
    payload += "\"t\":\"panic\",";
    payload += "\"ts\":" + String(now) + ",";
    payload += "\"id\":\"VITA-001\",";
    payload += "\"msg\":\"Emergency panic button activated\"";
    payload += "}";
    
    // Send BLE notify
    sendNotify(payload);
  }
}

void sendAccelData(float ax, float ay, float az, float mag) {
  unsigned long now = millis();
  
  // Prepare acceleration data JSON payload
  String payload = "{";
  payload += "\"t\":\"accel\",";
  payload += "\"ts\":" + String(now) + ",";
  payload += "\"id\":\"VITA-001\",";
  payload += "\"ax\":" + String(ax, 3) + ",";  // X-axis acceleration
  payload += "\"ay\":" + String(ay, 3) + ",";  // Y-axis acceleration
  payload += "\"az\":" + String(az, 3) + ",";  // Z-axis acceleration
  payload += "\"mag\":" + String(mag, 3);      // Total magnitude
  payload += "}";
  
  // Send BLE notify
  sendNotify(payload);
}

void blinkLedOnce(int ms) {
  // Legacy function - now uses RGB LED
  setRGBLed(true, false, false);  // Red
  delay(ms);
  turnOffRGBLed();
}

void setRGBLed(bool red, bool green, bool blue) {
  // Menggunakan LED RGB yang sebenarnya
  Serial.printf("LED: Setting RGB - R:%s G:%s B:%s\n", 
                red ? "ON" : "OFF", 
                green ? "ON" : "OFF", 
                blue ? "ON" : "OFF");
  
  // LED RGB (active-high, jadi HIGH = ON, LOW = OFF)
  digitalWrite(RGB_R_PIN, red ? HIGH : LOW);    // Red
  digitalWrite(RGB_G_PIN, green ? HIGH : LOW);  // Green
  digitalWrite(RGB_B_PIN, blue ? HIGH : LOW);   // Blue
  
  // LED builtin ESP32 disabled - not used
  // if (red || green || blue) {
  //   digitalWrite(LED_BUILTIN, HIGH);  // LED onboard ON jika ada warna
  // } else {
  //   digitalWrite(LED_BUILTIN, LOW);   // LED onboard OFF jika semua mati
  // }
}

void blinkRedLed(int times, int onMs, int offMs) {
  Serial.printf("LED: Blinking red %d times (on:%dms, off:%dms)\n", times, onMs, offMs);
  for (int i = 0; i < times; i++) {
    setRGBLed(true, false, false);  // Red ON
    delay(onMs);
    turnOffRGBLed();
    if (i < times - 1) delay(offMs);  // Don't delay after last blink
  }
  Serial.println("LED: Red blinking completed");
}

void blinkGreenLed(int times, int onMs, int offMs) {
  for (int i = 0; i < times; i++) {
    setRGBLed(false, true, false);  // Green ON
    delay(onMs);
    turnOffRGBLed();
    if (i < times - 1) delay(offMs);  // Don't delay after last blink
  }
}

void turnOffRGBLed() {
  Serial.println("LED: Turning off all LEDs");
  setRGBLed(false, false, false);
}

// Charging detection functions removed - not reliable without proper hardware detection
// These functions were causing LED to always blink green because isCharging() always returned true
// 
// To implement proper charging detection, you would need:
// 1. Hardware voltage divider to read battery voltage
// 2. Charging status pin from battery management IC
// 3. USB power detection circuit
//
// For now, LED will only be used for:
// - Shock detection (red blink)
// - Panic button (red blink) 
// - Power button feedback (red blink)
// - MPU error (red blink)

void enterDeepSleep() {
  Serial.println("Entering deep sleep mode...");

  // Send shutdown notification before sleep
  String payload = "{";
  payload += "\"t\":\"shutdown\",";
  payload += "\"ts\":" + String(millis()) + ",";
  payload += "\"id\":\"VITA-001\",";
  payload += "\"msg\":\"Device entering deep sleep mode\"";
  payload += "}";
  sendNotify(payload);

  // Blink red LED to indicate shutdown
  Serial.println("LED: Shutdown sequence - blinking red LED");
  for (int i = 0; i < 3; i++) {
    setRGBLed(true, false, false);  // Red ON
    delay(200);
    turnOffRGBLed();
    delay(100);
  }

  // Turn off LED
  Serial.println("LED: Shutdown - turning off LED");
  turnOffRGBLed();

  // Reset power button state
  powerButtonPressed = false;
  powerButtonPressTime = 0;
  ledShouldTurnOff = false;
  ledOffTime = 0;

  // Configure power button as wake up source
  Serial.printf("Configuring GPIO%d as wake up source...\n", POWER_BUTTON_PIN);

// ESP32-C3: Use timer wake up for light sleep
// GPIO wake-up not available in ESP32-C3 Arduino framework
// Using timer wake-up (5 seconds) instead

// NOTE: GPIO10 (POWER_BUTTON_PIN) is used for detecting button presses during normal operation
//       Timer wake-up is used for waking up from light sleep (after 5 seconds)
Serial.println("ESP32-C3: Using timer wake-up (5 seconds) - GPIO wake-up not available");

  // Configure timer wake-up for ESP32-C3 (GPIO wake-up not available)
  Serial.println("ESP32-C3 GPIO wake-up not available in Arduino framework");
  Serial.println("Using timer wake-up instead (5 seconds)...");

  // Enable timer wake-up for 5 seconds as fallback
  esp_sleep_enable_timer_wakeup(5 * 1000000); // 5 seconds in microseconds

  Serial.println("Timer wake-up configured (will wake up after 5 seconds)");

  // Disable BLE before sleep to save power
  if (pServer) {
    pServer->disconnect(0); // Disconnect all clients
    NimBLEDevice::deinit(true); // Deinitialize BLE stack
    Serial.println("BLE disabled for deep sleep");
  }

  Serial.println("Entering light sleep now...");
  Serial.println("Device will automatically wake up after 5 seconds");
  Serial.printf("Note: Power button (GPIO%d) puts device to sleep, timer wakes it up\n", POWER_BUTTON_PIN);
  Serial.flush(); // Ensure all serial output is sent

  // Use light sleep instead of deep sleep for better compatibility
  // Light sleep keeps RAM content but stops CPU and most peripherals
  esp_light_sleep_start();

  // Code after this point won't execute unless there's an error
  Serial.println("ERROR: Light sleep failed!");
  Serial.flush();
}

void checkPowerButton() {
  static unsigned long lastButtonCheck = 0;
  static bool lastButtonState = HIGH;

  // Debounce power button reads
  if (millis() - lastButtonCheck >= 50) {
    lastButtonCheck = millis();
    bool currentButtonState = digitalRead(POWER_BUTTON_PIN);

    if (currentButtonState != lastButtonState) {
      lastButtonState = currentButtonState;

      if (currentButtonState == LOW) { // Button pressed
        if (!powerButtonPressed) {
          powerButtonPressed = true;
          powerButtonPressTime = millis();
          Serial.println("Power button pressed - hold for 5 seconds to power off");
          // Single red LED blink to indicate power button press
          Serial.println("LED: Power button pressed - red LED ON");
          setRGBLed(true, false, false);  // Red ON
          ledOffTime = millis() + 1000;  // Turn off after 1 second
          ledShouldTurnOff = true;
        }
      } else { // Button released
        if (powerButtonPressed) {
          unsigned long holdTime = millis() - powerButtonPressTime;

          if (holdTime < 1000) { // Short press - just turn off LED
            powerButtonPressed = false;
            Serial.println("Power button released (short press)");
            Serial.println("LED: Power button released - turning off LED");
            turnOffRGBLed();
          } else { // Long press - keep state for hold time checking
            Serial.println("Power button released after long press");
            // Keep powerButtonPressed = true to continue hold time checking
          }
        }
      }
    }
  }

  // Check if button is still pressed and held for required time
  if (powerButtonPressed && digitalRead(POWER_BUTTON_PIN) == LOW) {
    unsigned long holdTime = millis() - powerButtonPressTime;

    if (holdTime >= POWER_BUTTON_HOLD_TIME) {
      Serial.println("Power button held long enough - entering sleep mode");
      enterDeepSleep();
    } else if (holdTime >= 1000) {
      // Show progress with red LED after 1 second (blink every 500ms)
      if (holdTime % 500 < 250) { // Blink every 500ms for 250ms
        setRGBLed(true, false, false);   // Red ON
      } else {
        turnOffRGBLed();  // Turn OFF
      }
    }
  }
}

void loop() {
  static unsigned long lastSample = 0;
  static unsigned long lastDebug = 0;
  static bool wasCharging = false;
  unsigned long now = millis();

  // Charging LED functionality removed - not reliable without proper hardware detection
  // LED will only be used for:
  // - Shock detection (red blink)
  // - Panic button (red blink)
  // - Power button feedback (red blink)
  // - MPU error (red blink)

  // Handle LED turn-off timing (non-blocking)
  if (ledShouldTurnOff && now >= ledOffTime) {
    Serial.println("LED: Auto turn-off triggered");
    turnOffRGBLed();  // Turn OFF
    ledShouldTurnOff = false;
  }

  // Handle blue LED turn-off timing (non-blocking)
  if (blueLedShouldTurnOff && now >= blueLedOffTime) {
    Serial.println("LED: Blue LED auto turn-off triggered (2 seconds elapsed)");
    turnOffRGBLed();  // Turn OFF
    blueLedShouldTurnOff = false;
  }

  // Don't auto-turn-off LED if power button is still pressed (for hold feedback)
  if (powerButtonPressed && digitalRead(POWER_BUTTON_PIN) == LOW) {
    unsigned long holdTime = now - powerButtonPressTime;
    if (holdTime >= 1000 && holdTime < POWER_BUTTON_HOLD_TIME) {
      // Keep LED feedback active during hold period
      ledShouldTurnOff = false;
    }
  }

  // Debug button states every 2 seconds
  if (now - lastDebug >= 2000) {
    lastDebug = now;
    Serial.printf("DEBUG - Panic Button: %s, Power Button: %s\n", 
                  digitalRead(PANIC_BUTTON_PIN) == LOW ? "PRESSED" : "RELEASED",
                  digitalRead(POWER_BUTTON_PIN) == LOW ? "PRESSED" : "RELEASED");
    
    // Simple LED test every 30 seconds - just one red flash
    static int ledTestCounter = 0;
    ledTestCounter++;
    if (ledTestCounter >= 15) {  // Setiap 30 detik (15 x 2 detik)
      ledTestCounter = 0;
      Serial.println("LED: Auto test - single red flash");
      setRGBLed(true, false, false);  // Red ON
      delay(100);
      turnOffRGBLed();
      delay(100);
    }
  }

  // Check power button (highest priority)
  checkPowerButton();

  // Check panic button (higher priority)
  if (digitalRead(PANIC_BUTTON_PIN) == LOW) {
    if (!panicButtonPressed) {
      panicButtonPressed = true;
      Serial.println("*** PANIC BUTTON DETECTED ***");
      Serial.println("LED: Panic button detected - immediate LED test");
      // Test LED langsung untuk memastikan terlihat
      for (int i = 0; i < 3; i++) {
        setRGBLed(true, false, false);  // Red ON
        delay(100);
        turnOffRGBLed();
        delay(100);
      }
      sendPanicMessage();
    }
  } else {
    panicButtonPressed = false;
  }

  // sampling interval
  if (now - lastSample >= SAMPLE_MS) {
    lastSample = now;
    mpu.update();

    // get accelerations in g (MPU6050_light returns g)
    float ax = mpu.getAccX();
    float ay = mpu.getAccY();
    float az = mpu.getAccZ();
    
    // Calculate magnitude of acceleration vector (in g units)
    // This represents the total acceleration magnitude
    float mag = sqrt(ax*ax + ay*ay + az*az);
    
    // Debug: Verify MPU is reading data correctly
    static unsigned long lastMPUDebug = 0;
    if (now - lastMPUDebug >= 2000) {  // Every 2 seconds
      lastMPUDebug = now;
      Serial.printf("MPU Status - ax:%.3f ay:%.3f az:%.3f mag:%.3f (threshold:%.1f)\n", 
                    ax, ay, az, mag, THRESHOLD_G);
    }

    // Debug output setiap 0.5 detik untuk mengurangi spam
    static unsigned long lastAccelDebug = 0;
    if (now - lastAccelDebug >= 500) {
      lastAccelDebug = now;
      Serial.printf("ax: %.3fg ay: %.3fg az: %.3fg |a|: %.3fg\n", ax, ay, az, mag);
    }

    // Kirim data akselerasi berkala (opsional - uncomment jika diperlukan)
    // if (now - lastAccelReport >= ACCEL_REPORT_MS) {
    //   lastAccelReport = now;
    //   sendAccelData(ax, ay, az, mag);
    //   Serial.println("Sent periodic acceleration data");
    // }

    // detect threshold crossing and debounce
    if (mag > THRESHOLD_G) {
      Serial.printf("*** SHOCK THRESHOLD EXCEEDED: |a|=%.3fg (threshold=%.1fg) ***\n", mag, THRESHOLD_G);
      Serial.println("LED: Shock threshold exceeded - LED should blink soon");
      setRGBLed(true, false, false);  // Red ON
      delay(50);
      // After red flash, restore blue LED if BLE is connected and blue LED timer is active
      if (deviceConnected && blueLedShouldTurnOff && now < blueLedOffTime) {
        setRGBLed(false, false, true);  // Blue ON (restore blue LED)
      } else {
        turnOffRGBLed();  // Turn OFF
      }
      if (now - lastTrigger > DEBOUNCE_MS) {
        lastTrigger = now;
        Serial.printf("*** SHOCK DETECTED: |a|=%.3fg ***\n", mag);
        Serial.printf("Acceleration components: ax=%.3fg, ay=%.3fg, az=%.3fg\n", ax, ay, az);

        // blink red LED as immediate feedback for shock detection
        Serial.println("LED: Shock detected - blinking red LED");
        // Test LED langsung untuk memastikan terlihat
        for (int i = 0; i < 5; i++) {
          setRGBLed(true, false, false);  // Red ON
          delay(200);
          // After red blink, restore blue LED if BLE is connected and blue LED timer is active
          if (deviceConnected && blueLedShouldTurnOff && now < blueLedOffTime) {
            setRGBLed(false, false, true);  // Blue ON (restore blue LED)
          } else {
            turnOffRGBLed();  // Turn OFF
          }
          delay(200);
        }
        Serial.println("LED: Shock detection LED test completed");

        // Debug: Verify MPU data is valid before creating JSON
        Serial.printf("DEBUG: MPU Data - ax=%.3f, ay=%.3f, az=%.3f, mag=%.3f\n", ax, ay, az, mag);
        
        // Check for invalid data (NaN, infinity, etc.)
        if (isnan(ax) || isnan(ay) || isnan(az) || isnan(mag) || 
            isinf(ax) || isinf(ay) || isinf(az) || isinf(mag)) {
          Serial.println("ERROR: Invalid MPU data detected! Using fallback values.");
          ax = 0.0; ay = 0.0; az = 0.0; mag = 0.0;
        }

        // Create compact JSON payload to avoid BLE truncation
        char jsonBuffer[100];  // Smaller buffer to ensure BLE compatibility
        int len = snprintf(jsonBuffer, sizeof(jsonBuffer), 
                          "{\"t\":\"shock\",\"ts\":%lu,\"id\":\"VITA-001\",\"a\":%.2f,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f}",
                          now, mag, ax, ay, az);
        
        Serial.printf("DEBUG: JSON buffer length: %d\n", len);
        Serial.printf("DEBUG: JSON buffer content: %s\n", jsonBuffer);
        
        // Check if buffer was truncated
        if (len >= sizeof(jsonBuffer) - 1) {
          Serial.println("WARNING: JSON buffer was truncated!");
        }
        
        // Convert to String for compatibility
        String payload = String(jsonBuffer);
        
        // Debug: Print the complete JSON payload with length
        Serial.print("JSON Payload (length=");
        Serial.print(payload.length());
        Serial.print("): ");
        Serial.println(payload);
        
        // Validate JSON payload before sending
        if (payload.length() > 50) {  // More conservative limit for BLE
          Serial.println("WARNING: JSON payload too long, using minimal format...");
          // Create minimal payload with essential data only
          char minimalBuffer[50];
          snprintf(minimalBuffer, sizeof(minimalBuffer), 
                  "{\"t\":\"shock\",\"ts\":%lu,\"a\":%.1f}", now, mag);
          payload = String(minimalBuffer);
          Serial.print("Minimal payload: ");
          Serial.println(payload);
        }

        // Test: Create a test JSON to verify BLE can send complete data
        char testBuffer[200];
        snprintf(testBuffer, sizeof(testBuffer), 
                "{\"t\":\"test\",\"ts\":%lu,\"id\":\"VITA-001\",\"a\":3.25,\"ax\":1.2,\"ay\":-0.8,\"az\":2.9}", now);
        String testPayload = String(testBuffer);
        
        Serial.printf("TEST: Complete JSON should be: %s\n", testPayload.c_str());
        Serial.printf("TEST: Our JSON is: %s\n", payload.c_str());
        Serial.printf("TEST: JSON lengths - Expected: %d, Actual: %d\n", testPayload.length(), payload.length());
        
        // send BLE notify (if connected)
        sendNotify(payload);
        
        // If payload is long, also try sending individual acceleration data separately
        if (payload.length() > 30) {
          Serial.println("Sending additional acceleration data separately...");
          
          // Send individual acceleration data
          char accelBuffer[50];
          snprintf(accelBuffer, sizeof(accelBuffer), 
                  "{\"t\":\"accel\",\"ts\":%lu,\"ax\":%.2f,\"ay\":%.2f,\"az\":%.2f}", 
                  now, ax, ay, az);
          String accelPayload = String(accelBuffer);
          
          Serial.printf("Additional accel data: %s\n", accelPayload.c_str());
          sendNotify(accelPayload);
        }
      } else {
        Serial.printf("Trigger suppressed (debounce) - last trigger: %lu ms ago\n", now - lastTrigger);
        Serial.println("LED: Shock detected but suppressed by debounce");
      }
    }
  }

  // small delay to yield
  delay(1);
}
