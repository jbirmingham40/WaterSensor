// Built using a 3.3V Arduino Pro Mini running at 8MHz
// Be sure to select Optiboot on 32-pin CPUs, atmega328p, 8MHz
// Do NOT select Optiboot 328p -- this will not work

#include <SoftwareSerial.h>
#include <avr/wdt.h>
#include "RunningMedian.h"

#include <RFM69.h>
#include <SPI.h>

// Make sure to program with the processor set to the 3.3V 8 MHz version
// Cable to sensor - Brown is GND and Red/Orange is VCC
// Baud rate is 9600 to debug

#define DEBUG  // comment me out to disable Serial Debug
#ifdef DEBUG
#define DEBUG_BEGIN(x) Serial.begin(x)  // in your case you are using Serial1
#define DEBUG_PRINT(x) Serial.print(x)
#define DEBUG_PRINTLN(x) Serial.println(x)
#else
#define DEBUG_BEGIN(x)
#define DEBUG_PRINT(x)
#define DEBUG_PRINTLN(x)
#endif

#define BATTERY_PIN A0
#define DONE_PIN A2

#define TX_PIN 6  // White
#define RX_PIN 7  // Yellow Divide

#define MAX_BATTERY_VOLTAGE 3.3                    // maximum battery voltage
#define HOLE_DEPTH          12.5                   // depth of the hole in inches

// **** Radio Settings *****
#define RFM69_INT_PIN 2 // Green
#define RFM69_CS_PIN 10 // Purple  
#define RFM69_RST_PIN 3 // Yellow
#define RF69_FREQ RF69_915MHZ  // Use RF69_433MHZ or RF69_868MHZ to match the receiver.
#define SENSOR_NODE 1
#define CONTROLLER_NODE 2
// Full HCW power (+20dBm) pulls ~130mA in bursts, more than an FTDI adapter's
// 3.3V output or a weak battery can supply. Raise this if range needs it.
#define RADIO_TX_POWER_DBM 5

// The sensor is battery-powered, so never wait indefinitely for a valid frame
// or for the controller to acknowledge a packet. The ACK is a nice-to-have:
// packets usually arrive even when it's lost, so after these attempts the
// message is assumed delivered and the sensor goes back to sleep.
// Keep the longest retry delay (INITIAL_RETRY_DELAY_MS << (MESSAGE_ATTEMPTS - 2))
// well under the 8s watchdog, or it reboots the sensor mid-retry.
#define SENSOR_FRAME_TIMEOUT_MS 250
#define MESSAGE_ATTEMPTS 3
#define INITIAL_RETRY_DELAY_MS 200

RFM69 radio;

struct PayloadStruct {
  float waterLevel;
  float batteryVoltage;
};
PayloadStruct payload;

SoftwareSerial sensorSerial(TX_PIN, RX_PIN);  // RX, TX

// After a watchdog reset, WDRF stays set in MCUSR and forces the WDT back on
// (at ~16 ms) after every later reset, which kills the bootloader mid-upload.
// Clear it and disable the WDT before setup() runs; setup() re-enables it.
uint8_t resetFlags __attribute__((section(".noinit")));
void clearWdtAtBoot() __attribute__((naked, used, section(".init3")));
void clearWdtAtBoot() {
  resetFlags = MCUSR;
  MCUSR = 0;
  wdt_disable();
}

// Forward declarations (the Arduino IDE generated these automatically for .ino files)
bool initRadio();
void sendDone();
bool sendMessage(float voltage, float waterLevel);
void getBatteryLevel(float &voltage);
void getWaterLevel(float &waterLevel);
int readSensorInMM();
float accurateSensorReadInIN();

void setup() {
  float voltage, waterLevel;

  // Hold DONE low during startup; a low-to-high transition signals completion.
  digitalWrite(DONE_PIN, LOW);
  pinMode(DONE_PIN, OUTPUT);

  DEBUG_BEGIN(9600);
  DEBUG_PRINTLN("Woke up from sleep");

  wdt_enable(WDTO_8S);  // enable watchdog timer

  if (!initRadio()) {
    // A failed radio initialization must not leave the sensor powered forever.
    sendDone();
    return;
  }

  sensorSerial.begin(9600);  // enable sensor

  getBatteryLevel(voltage);
  getWaterLevel(waterLevel);
  const bool ackReceived = sendMessage(voltage, waterLevel);
  if (!ackReceived) {
    // No ACK after bounded retries: assume the controller got the message
    // anyway and go back to sleep rather than drain the battery retrying.
    sendDone();
  }

  DEBUG_PRINTLN(ackReceived ? "ACK received; sensor shutdown signaled"
                            : "No ACK; assuming delivered, sensor shutdown signaled");
}

void loop() {
  // // TODO: add a way to know if it is still running?
  // float voltage, waterLevel;
  // //  getBatteryLevel(voltage);
  //  getWaterLevel(waterLevel);
  DEBUG_PRINTLN("Looping");
  delay(250);
  sendDone();
}

void sendDone() {
  wdt_reset();
  pinMode(DONE_PIN, OUTPUT);
  digitalWrite(DONE_PIN, LOW);
  delay(100);
  digitalWrite(DONE_PIN, HIGH);
}

bool initRadio() {
  // initialize RF69 with default settings
  DEBUG_PRINT(F("Initializing radio... "));

  pinMode(RFM69_RST_PIN,OUTPUT);
  digitalWrite(RFM69_RST_PIN,LOW);
  delay(1);
  digitalWrite(RFM69_RST_PIN,HIGH);
  delay(1);
  digitalWrite(RFM69_RST_PIN,LOW);
  delay(10);

  radio.setIrq(RFM69_INT_PIN);
  radio.setCS(RFM69_CS_PIN);

  if (radio.initialize(RF69_FREQ, SENSOR_NODE, 0)) {
    DEBUG_PRINTLN(F("succeeded!"));
    radio.setHighPower();
    radio.setPowerDBm(RADIO_TX_POWER_DBM);
    radio.encrypt("TOPSECRETPASSWRD");
    return true;
  } else {
    DEBUG_PRINTLN(F("failed"));
    return false;
  }
}


bool sendMessage(float voltage, float waterLevel) {
  wdt_reset();
  payload.batteryVoltage = voltage;
  payload.waterLevel = waterLevel;

  uint16_t retryDelay = INITIAL_RETRY_DELAY_MS;
  for (uint8_t attempt = 0; attempt < MESSAGE_ATTEMPTS; ++attempt) {
    DEBUG_PRINTLN(F("Sending message"));
    // The library makes three radio transmissions per call.
    if (radio.sendWithRetry(CONTROLLER_NODE, &payload, sizeof(payload))) {
      // Signal shutdown before any potentially slow diagnostic serial output.
      sendDone();
      return true;
    }

    if (attempt + 1 < MESSAGE_ATTEMPTS) {
      DEBUG_PRINTLN(F("No ACK; retrying"));
      // SYNC1 should read 0x2D; anything else means the radio reset (brownout).
      // IRQFLAGS2 bit 0x04 (PayloadReady) set means a packet arrived but the
      // DIO0 interrupt on D2 never fired.
      DEBUG_PRINT(F("  SYNC1=0x"));
      DEBUG_PRINT(String(radio.readReg(0x2F), HEX));
      DEBUG_PRINT(F(" IRQFLAGS2=0x"));
      DEBUG_PRINT(String(radio.readReg(0x28), HEX));
      // DIO0 is driven high while PayloadReady is set, so D2 should read 1 then.
      DEBUG_PRINT(F(" D2="));
      DEBUG_PRINTLN(digitalRead(RFM69_INT_PIN));
      wdt_reset();
      delay(retryDelay);
      retryDelay *= 2;
    }
  }

  return false;
}

void getBatteryLevel(float &voltage) {
  const byte NUM_SAMPLES = 10;

  pinMode(BATTERY_PIN, INPUT);

  RunningMedian runningMedian = RunningMedian(NUM_SAMPLES);
  for (int i = 0; i < NUM_SAMPLES; i++) {
    runningMedian.add(analogRead(BATTERY_PIN));
    delay(10);
  }
  voltage = (float)(runningMedian.getAverage(3) / 1024.0) * MAX_BATTERY_VOLTAGE;

  DEBUG_PRINT(F("Battery voltage normalized is: "));
  DEBUG_PRINTLN(voltage);
}

int readSensorInMM() {
  const int MIN_SENSOR_READING = 30;
  uint8_t sensorValues[4] = {};
  uint8_t bytesRead = 0;
  const uint32_t startedAt = millis();

  // Seek the 0xFF frame header and collect the remaining bytes without
  // blocking on SoftwareSerial::read() when its receive buffer is empty.
  while (millis() - startedAt < SENSOR_FRAME_TIMEOUT_MS) {
    if (sensorSerial.available() <= 0) {
      continue;
    }

    const int incoming = sensorSerial.read();
    if (bytesRead == 0) {
      if (incoming == 0xFF) {
        sensorValues[bytesRead++] = static_cast<uint8_t>(incoming);
      }
      continue;
    }

    sensorValues[bytesRead++] = static_cast<uint8_t>(incoming);
    if (bytesRead == sizeof(sensorValues)) {
      const uint8_t checksum = static_cast<uint8_t>(sensorValues[0] + sensorValues[1] + sensorValues[2]);
      const int reading = (static_cast<int>(sensorValues[1]) << 8) | sensorValues[2];
      if (checksum == sensorValues[3] && reading >= MIN_SENSOR_READING) {
        return reading;
      }

      // A bad frame may contain the next frame's header in its last byte.
      bytesRead = sensorValues[3] == 0xFF ? 1 : 0;
      if (bytesRead == 1) {
        sensorValues[0] = 0xFF;
      }
    }
  }

  return -1;
}

float accurateSensorReadInIN() {
  const int MAX_READINGS = 15;
  const int MIN_GOOD_READINGS = 5;
  const float MM_TO_INCHES = 0.03937;
  const int MIN_SENSOR_READING = 30;
  const int ONE_INCH_IN_MM = 26;

  int numGoodReadings = 0;

  RunningMedian runningMedian = RunningMedian(MAX_READINGS);
  for (int i=0; i < MAX_READINGS; i++) {
    int sensorReading = readSensorInMM();

    //DEBUG_PRINT("Sensor reading ");
    //DEBUG_PRINTLN(sensorReading);
    
    if(sensorReading > -1) {
        runningMedian.add(sensorReading);
        numGoodReadings++;
    }

    delay(100);
  }
  
  if(numGoodReadings >= MIN_GOOD_READINGS) {
    int median = runningMedian.getMedian();   // get the middle value which should be -1 or an integer between 30 and some upper number like 512
    int avg = runningMedian.getAverage(5);    // get the average of the 5 middle values which should be -1 if all values or negative or an integer between 30 and some upper number like 512
    int distribution = abs(median - avg);     // determine how far off our median is from the average of the 5 middle values

    // DEBUG_PRINTLN("median, avg, distribution");
    // DEBUG_PRINTLN(median);
    // DEBUG_PRINTLN(avg);
    // DEBUG_PRINTLN(distribution);

    // only allow averages that produce numbers in the valid range of 30 to some upper number like 512
    // only allow values where the median is within 26 millimeters of the average or 1 inch
    if(avg > MIN_SENSOR_READING && distribution < ONE_INCH_IN_MM) {
      //DEBUG_PRINT("Settled on sensor reading of ");
      //DEBUG_PRINTLN(median);
      return median * MM_TO_INCHES;   // return the result in inches
    }
  }

  
  DEBUG_PRINTLN("Unable to get a valid sensor reading.");
  return -1;
}

void getWaterLevel(float &waterLevel) {
  float distanceToWaterInIN = accurateSensorReadInIN();
  
  DEBUG_PRINT(F("Accurate sensor reading "));
  DEBUG_PRINTLN(distanceToWaterInIN);

  if (distanceToWaterInIN < 0) {
    waterLevel = -1;
    DEBUG_PRINTLN(F("Sensor returned a negative number.   Too close?"));
  } else if (distanceToWaterInIN > HOLE_DEPTH) {
    waterLevel = HOLE_DEPTH;
    DEBUG_PRINTLN(F("Sensor returned a distance greater than the hole distance.  Too far?"));
  } else {
    waterLevel = HOLE_DEPTH - (float)distanceToWaterInIN;
    DEBUG_PRINT(F("Water Level: "));
    DEBUG_PRINTLN(waterLevel);
  }
}