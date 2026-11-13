#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
//#include <utility/imumaths.h>
#include <Adafruit_MLX90614.h>
#include <RH_RF95.h>
#include <SPI.h>
#include <SD.h>
#include "utils.h"
#include "LoRa_tx.h"
#include "packet_struct.h"
#include "run_index.h"

#define SAMPLE_RATE_HZ 80 

const int   PIN        = 26;       // A12
const float VREF       = 3.3f;     // Teensy ADC reference
const float DIV_RATIO  = 0.66f;   // (1k + 2k) / 2k
const float V_MIN      = 0.5f;     // sensor output at 0 psi
const float V_MAX      = 4.5f;     // sensor output at full scale
const float PSI_MAX    = 1500.0f;
const int  pinNum     = 20;       // hall effect sensor pin
const int PULSES_PER_REV = 1;  // Change if more than one pulse per revolution

const uint32_t MIN_PULSE_US = 1000;     // Ignore pulses closer than 1 ms
const uint32_t RPM_TIMEOUT_US = 1000000; // Zero RPM after 1 second

volatile uint32_t lastPulseUs = 0;
volatile uint32_t pulsePeriodUs = 0;
volatile uint32_t pulseCount = 0;


// should be around 12.5ms per sample (80Hz)

//Adafruit_BNO055 bno = Adafruit_BNO055(55, 0x28, &Wire1); // BNO055 object, 0x28 is the I2C address

char Filename[32];
File dataFile; // Instantiate the file

// Sampling timer & flag
IntervalTimer sampleTimer; //creates a timer isolated from the rest of the code
volatile bool sampleDue = false; // voltatile used to indicate that the variable changes
// sampleDue: should we check for a sample? 
bool running = false; // checks if the teensy is running/sampling

// only sending every xth sample
// kind of need to fix the issue where it's not listening... idk how though
// may do something to randomize the time difference between the STOP cmd sends 
static uint8_t num_send = 0;

// sets sampleDue to true, which tells the main loop to read the MPU sensor
void SampleNow()
{
  sampleDue = true;
}

void hallPulse()
{
    uint32_t now = micros();

    uint32_t elapsed = now - lastPulseUs;

    // Ignore unrealistically fast pulses / electrical noise
    if (lastPulseUs != 0 && elapsed < MIN_PULSE_US) {
        return;
    }

    // Calculate time between valid pulses
    if (lastPulseUs != 0 && elapsed <= RPM_TIMEOUT_US) {
        pulsePeriodUs = elapsed;
    } else {
        pulsePeriodUs = 0;
    }

    lastPulseUs = now;
    pulseCount++;
}

// float readRPM()
// {
//   unit32_t last;
//   unit32_t period;

//   NoInterrupts();
//   last = lastPulseUs;
//   period = pulsePeriodUs;
//   Interrupts();

//   unit32_t now = micros();

//       if (last == 0 ||
//         period == 0 ||
//         (uint32_t)(now - last) > RPM_TIMEOUT_US) {
//         return 0.0f;
//     }

//     return 60000000.0f /
//            (period * PULSES_PER_REV);

// }

// // LED Blinking, flags since we cannot use delay() in the main loop (it would interfere with the sampling rate)
// const int ledPin = 2;
// bool ledOn = false;
// unsigned long ledCycleStart = 0;

// const unsigned long ledPeriod   = 1000; // blink once every 1000ms
// const unsigned long ledOnTime   = 50;   // LED stays on for 50ms each blink

// void updateLED()
// {
//   unsigned long now = millis();
//   unsigned long elapsed = now - ledCycleStart;

//   if (elapsed >= ledPeriod)
//   {
//     // Start a new blink cycle
//     ledCycleStart = now;
//     ledOn = true;
//     digitalWrite(ledPin, HIGH);
//   }
//   else if (elapsed >= ledOnTime && ledOn)
//   {
//     // Turn it back off after the short "on" window
//     ledOn = false;
//     digitalWrite(ledPin, LOW);
//   }
// }


void buildFilename()
{
  strcpy(Filename, "sample_accel.csv"); // copies the string "sample_accel.csv" into Filename
  int suffix = 0;
  while (SD.exists(Filename)) // checks if file exists
  {
    snprintf(Filename, sizeof(Filename), "sample_accel_%d.csv", suffix); // print specified string to specific length
    suffix++;
  }

}

// tells the teensy to start logging data
void startLogging(){
  buildFilename();

  dataFile = SD.open(Filename, FILE_WRITE); //open the file
  // check if it exists, then creates it if it doesn't
  if (!dataFile)
  {
    Serial.println("ERROR: could not open file.");
    while (true) delay(1000);
  }

  // set up file headers
  dataFile.println("Time(ms),BrakePressure(PSI)");
  dataFile.flush();

  Serial.println("Logging BNO055 data...");

  // start sampling timer
  sampleTimer.begin(SampleNow, 1000000UL / SAMPLE_RATE_HZ);
  
  running = true;

}

// tells the teensy to stop logging 
void stopLogging(){
  sampleTimer.end();
  dataFile.flush();
  dataFile.close();
  running = false;
  if (!refreshRunIndex(Filename)) {
    Serial.println("ERROR: could not update the CSV run index.");
  }
}

// main() functions
// run by arduino (generally runs init(), setup(), and then loop)

void setup()
{


  // initializes serial communication, Serial.bein(baud)
  Serial.begin(115200); //baud rate: rate at which information is transferred, 115200 is standard in UART (like TX/RX lines), Teensy has physical UART pins
  // Note: baud rate must match for both the sender and reciever 
  while (!Serial && millis() < 3000) {}
  analogReadResolution(12);
  analogReadAveraging(16);
  pinMode(pinNum, INPUT_PULLUP);
  attachInterrupt(
    digitalPinToInterrupt(pinNum),
    hallPulse,
    FALLING); // triggers hallPulse() when pinNum goes from HIGH to LOW
  pinMode(16, INPUT);
  pinMode(17, INPUT);

  while (!Serial && (millis() < 5000));
  // millis() returns number of ms since the board started running the program
  // essentially checks if the serial port is connected, and if not, it waits
  // empty loop until the port is connected or 5 seconds have passed (if there is no port connected, like if it's only powered by battery)
  Serial.println("TEENSY BOOTED");
  Wire.begin(); // initializes I2C bus controller (since it's dedicated I2C, we don't need to specifiy pins)


  // SD Card initialization
  if (!SD.begin(BUILTIN_SDCARD)) // same as above
  {
    Serial.println("ERROR: SD init failed.");
    while (true) delay(1000);
  }

  Serial.println("Initializing LoRa...");
  // LoRA initialization
  if (!loraTxInit()) {
    Serial.println("LoRa (TEENSY) init FAILED");
    while (true) delay(1000);
  }
  else{
    Serial.println("LoRa init SUCCESSFUL");
  }

}


void loop()
{
  int pinState = digitalRead(pinNum);
  int raw = analogRead(PIN);
  float vPin    = raw * VREF / 4095.0f;
  float vSensor = vPin * DIV_RATIO;
  float psi     = (vSensor - V_MIN) / (V_MAX - V_MIN) * PSI_MAX;
  static uint32_t lastDebug = 0;

  if (millis() - lastDebug >= 1000) {
    lastDebug = millis();
    Serial.println("TEENSY LOOP IS RUNNING");
  }

  uint8_t cmd = loraTxCheckCommand();

  // if the teensy is not running, wait for an incoming start command
  // if there is no incoming start command, continue looping 
  if (!running){
    pollRunMetadata();
    if (cmd == CMD_START) 
    {
      Serial.println("Teensy received START command");
      startLogging();
    }
    else if (cmd == CMD_STOP) {
      Serial.println("Teensy received STOP command");
      loraTxSendAcknowledgement(CMD_ACKNOLWEDGED); // sends STOPPED signal
    }
    return;
  }
  // if running, check for the stop command on every loop
  // if CMD_STOP is read, stop logging and loop
  if (cmd == CMD_STOP){
    stopLogging();
    loraTxSendAcknowledgement(CMD_ACKNOLWEDGED); // sends STOPPED signal
    return;
  }

  // checks if we have flagged that a sample is due 
  if (sampleDue)
  {

    
    sampleDue = false; // if we need to sample, reset the flag to false

    int raw = analogRead(PIN);

    float vPin = raw * VREF / 4095.0f;
    float vSensor = vPin * DIV_RATIO;

    float brakePSI = (vSensor - V_MIN)
                    / (V_MAX - V_MIN)
                    * PSI_MAX;

    brakePSI = constrain(brakePSI, 0.0f, PSI_MAX);
     // instantiate variables for acceleration and angular velocity

    // sensors_event_t orientationData, linearAccelData, gyroData; 
    // bno.getEvent(&orientationData, Adafruit_BNO055::VECTOR_EULER);
    // bno.getEvent(&linearAccelData, Adafruit_BNO055::VECTOR_LINEARACCEL);
    // bno.getEvent(&gyroData, Adafruit_BNO055::VECTOR_GYROSCOPE);

    /*std::tuple<float, float, float, float, float, float> center_scale = calculate_center_scale(-9.32988, 10.38357, -9.93997, 9.63586, -11.0305, 9.19797);
    float c_x = std::get<0>(center_scale);
    float Q_x = std::get<1>(center_scale);
    float c_y = std::get<2>(center_scale);
    float Q_y = std::get<3>(center_scale);
    float c_z = std::get<4>(center_scale);
    float Q_z = std::get<5>(center_scale);

    ax = calibrate_acceleration(ax, c_x, Q_x);
    ay = calibrate_acceleration(ay, c_y, Q_y);
    az = calibrate_acceleration(az, c_z, Q_z); */

    unsigned long timeMs = millis();

    // Write readings to SD card
    dataFile.print(timeMs);
    dataFile.print(",");

    dataFile.println(brakePSI, 1);

    // // Linear acceleration
    // dataFile.print(linearAccelData.acceleration.x, 3);
    // dataFile.print(",");
    // dataFile.print(linearAccelData.acceleration.y, 3);
    // dataFile.print(",");
    // dataFile.print(linearAccelData.acceleration.z, 3);
    // dataFile.print(",");

    // // Angular velocity
    // dataFile.print(gyroData.gyro.x, 3);
    // dataFile.print(",");
    // dataFile.print(gyroData.gyro.y, 3);
    // dataFile.print(",");
    // dataFile.print(gyroData.gyro.z, 3);
    // dataFile.print(",");

    // // Orientation
    // dataFile.print(orientationData.orientation.x, 2);
    // dataFile.print(",");
    // dataFile.print(orientationData.orientation.y, 2);
    // dataFile.print(",");
    // dataFile.print(orientationData.orientation.z, 2);
    // dataFile.print(",");

    // dataFile.print((int)orientationData.calSys);
    // dataFile.print(",");
    // dataFile.print((int)orientationData.calGyro);
    // dataFile.print(",");
    // dataFile.print((int)orientationData.calAccel);
    // dataFile.print(",");
    // dataFile.println((int)orientationData.calMag);

    // Data Transmission
    if (++num_send >= 5){
      num_send = 0;
      loraTxUpdate(timeMs, brakePSI);

      // Give the radio time to receive a command after transmitting.
      uint32_t listenStart = millis();

      while (millis() - listenStart < 30) {
          uint8_t command = loraTxCheckCommand();

          if (command == CMD_STOP) {
              stopLogging();
              loraTxSendAcknowledgement(CMD_ACKNOLWEDGED);
              return;
          }
      }
    }
    // Serial.println("Transmission Finished");
  }

  //dataFile.flush(); // flushes data to the SD card (basically ensures data isn't lost if power is lost)

  static uint32_t lastFlush = 0;

  if (running && millis() - lastFlush >= 1000) {
      dataFile.flush();
      lastFlush = millis();
  }


}
