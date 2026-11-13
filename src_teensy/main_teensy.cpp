#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
//#include <utility/imumaths.h>
#include <RH_RF95.h>
#include <SPI.h>
#include <SD.h>
#include "utils.h"
#include "LoRa_tx.h"
#include "packet_struct.h"
#include "run_index.h"
#include <Adafruit_BNO08x.h>
#include <HX711.h>
#include "Adafruit_MLX90614.h"

// Rapid JSON library
#include "rapidjson/document.h"
#include "rapidjson/writer.h"
#include "rapidjson/stringbuffer.h"

#define SAMPLE_RATE_HZ 80 
#define HX711_1_SCK 41
#define HX711_1_DAT 40
#define HX711_2_SCK 39
#define HX711_2_DAT 38
#define BNO085_CS   14
#define BNO085_INT  15
#define BNO085_RST  16


const int   PIN        = 26;       // A12
const float VREF       = 3.3f;     // Teensy ADC reference
const float DIV_RATIO  = 2.0/3.0f;   // (1k + 2k) / 2k
const float V_MIN      = 0.5f;     // sensor output at 0 psi
const float V_MAX      = 5.0f;     // sensor output at full scale
const float PSI_MAX    = 1500.0f;
const float PN   = 260.0f;
const float ATM  = 1.013f;
const int ADC_MAX = 1023; 
const int  pinNum     = 20;       // hall effect sensor pin
const int PULSES_PER_REV = 1;  // Change if more than one pulse per revolution

const uint32_t MIN_PULSE_US = 1000;     // Ignore pulses closer than 1 ms
const uint32_t RPM_TIMEOUT_US = 1000000; // Zero RPM after 1 second

volatile uint32_t lastPulseUs = 0;
volatile uint32_t pulsePeriodUs = 0;
volatile uint32_t pulseCount = 0;
bool bnoReady = false;

// should be around 12.5ms per sample (80Hz)



// Initialization for HX711
HX711 SG1;
HX711 SG2;
float GF = 2.3;
float adc_gain = 128.0;
double strain_reading_1;
double strain_reading_2;
long strain_raw_1;
long strain_raw_2;


double brake_temp_ambient;
double brake_temp;
Adafruit_MLX90614 MLX_BRAKE = Adafruit_MLX90614();
Adafruit_BNO08x bno08x(BNO085_RST);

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

float readRPM()
{
  uint32_t last;
  uint32_t period;

  noInterrupts();
  last = lastPulseUs;
  period = pulsePeriodUs;
  interrupts();

  uint32_t now = micros();

      if (last == 0 ||
        period == 0 ||
        (uint32_t)(now - last) > RPM_TIMEOUT_US) {
        return 0.0f;
    }

    return 60000000.0f /
           (period * PULSES_PER_REV);
}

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



bool enableBNO085Reports() {
    bool accelOK = bno08x.enableReport(
        SH2_ACCELEROMETER, 12500
    );

    bool gyroOK = bno08x.enableReport(
        SH2_GYROSCOPE_CALIBRATED, 12500
    );

    if (!accelOK || !gyroOK) {
        Serial.println("ERROR: Failed to enable BNO085 reports");
        return false;
    }

    return true;
}

bool initBNO085() {
    Serial.println("Starting BNO085 SPI...");

    if (!bno08x.begin_SPI(
            BNO085_CS,
            BNO085_INT,
            &SPI
        )) {
        Serial.println("ERROR: BNO085 SPI init failed!");
        return false;
    }

    Serial.println("BNO085 SPI initialized!");

    if (!enableBNO085Reports()) {
        return false;
    }

    Serial.println("BNO085 reports enabled!");
    return true;
}



void readBNO085(float &ax, float &ay, float &az,
                float &gx, float &gy, float &gz)
{
    static float lastAx = 0.0f;
    static float lastAy = 0.0f;
    static float lastAz = 0.0f;

    static float lastGx = 0.0f;
    static float lastGy = 0.0f;
    static float lastGz = 0.0f;

    // Reconfigure reports if BNO085 resets
    if (bno08x.wasReset()) {
        Serial.println("BNO085 reset detected!");

        if (!enableBNO085Reports()) {
            Serial.println("Failed to restore sensor reports");
            bnoReady = false;
            return;
        }
    }

    sh2_SensorValue_t event;

    while (bno08x.getSensorEvent(&event)) {
        switch (event.sensorId) {

            case SH2_ACCELEROMETER:
                lastAx = event.un.accelerometer.x;
                lastAy = event.un.accelerometer.y;
                lastAz = event.un.accelerometer.z;
                break;

            case SH2_GYROSCOPE_CALIBRATED:
                lastGx = event.un.gyroscope.x;
                lastGy = event.un.gyroscope.y;
                lastGz = event.un.gyroscope.z;
                break;

            default:
                break;
        }
    }

    ax = lastAx;
    ay = lastAy;
    az = lastAz;

    gx = lastGx;
    gy = lastGy;
    gz = lastGz;
}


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
  dataFile.println("Time(ms),BrakePressure(PSI),AccelX(m/s^2),AccelY(m/s^2),AccelZ(m/s^2),GyroX(rad/s),GyroY(rad/s),GyroZ(rad/s),BrakeTempAmbient(C),BrakeTemp(C)");
  dataFile.flush();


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
  
  while (!Serial && (millis() < 5000));
  // millis() returns number of ms since the board started running the program
  // essentially checks if the serial port is connected, and if not, it waits
  // empty loop until the port is connected or 5 seconds have passed (if there is no port connected, like if it's only powered by battery)
  Serial.println("TEENSY BOOTED");

  // Initialize the I2C buses for other sensors
  Wire.begin();
  Wire.setClock(100000);
  Wire2.begin();

  // Configure both SPI devices' chip selects
  pinMode(10, OUTPUT);         // LoRa chip select
  digitalWrite(10, HIGH);

  pinMode(BNO085_CS, OUTPUT);  // BNO085 chip select
  digitalWrite(BNO085_CS, HIGH);

  // Initialize shared SPI bus
  SPI.begin();

  Serial.println("Shared SPI bus initialized");

  // SD Card initialization
  if (!SD.begin(BUILTIN_SDCARD)) // same as above
  {
    Serial.println("ERROR: SD init failed.");
    while (true) delay(1000);
  }

  Serial.println("Initializing LoRa...");
  // Initialize MLX Sensor, Brakes
  if (!MLX_BRAKE.begin(0x5A, &Wire2)){
    Serial.println("ERROR: MLX_BRAKE init failed.");
    while (true) delay(1000);
  }


  // LoRA initialization
  if (!loraTxInit()) {
    Serial.println("LoRa (TEENSY) init FAILED");
    while (true) delay(1000);
  }
  else{
    Serial.println("LoRa init SUCCESSFUL");
  }

  Serial.println("Initializing BNO085...");

  bnoReady = initBNO085();

  if (!bnoReady) {
      Serial.println("WARNING: BNO085 unavailable.");
      Serial.println("Continuing with brake pressure and LoRa.");
  } else {
      Serial.println("BNO085 ready!");
  }

//   // HX711 intialization 
//   SG1.begin(HX711_1_DAT, HX711_1_SCK);
//   SG2.begin(HX711_2_DAT, HX711_2_SCK);
//   SG1.tare(10); // tares by reading 10 values
//   SG2.tare(10); 

  Serial.println("SETUP DONE");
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

    float v_sensor = (raw * VREF / ADC_MAX) / DIV_RATIO;   // algebra
    float p_bar = PN * (v_sensor / V_MAX - 0.1) / 0.8 - ATM;  // datasheet equation, assuming we want gauge pressure
    float brakePSI = p_bar * 14.5038; // conversion

    float ax = 0.0f;
    float ay = 0.0f;
    float az = 0.0f;
    float gx = 0.0f;
    float gy = 0.0f;
    float gz = 0.0f;
    if (bnoReady){
      readBNO085(ax, ay, az, gx, gy, gz);
    }

    unsigned long timeMs = millis();
    // STRAIN -------------------------------------------------
    
    // if (SG1.is_ready() & SG2.is_ready()){

    //   strain_raw_1 = SG1.read();
    //   strain_raw_2 = SG2.read();

    //   strain_reading_1 = SG1.get_value();
    //   strain_reading_2 = SG2.get_value();

    //   Serial.printf("Raw Reading for SG1: %ld \n", strain_raw_1);
    //   Serial.printf("Raw Reading for SG2: %ld \n", strain_raw_2);
    // }
    // else{
    //   Serial.println("Strain Gauges Not Ready");
    // }

    // Temperature, BRAKES
    brake_temp_ambient = MLX_BRAKE.readAmbientTempF();
    brake_temp = MLX_BRAKE.readObjectTempF();

    // BY CHAT ===========================================================
    // float bridgeRatio = (float)strain_reading_1 / (16777216.0 * adc_gain);

    // float strain = bridgeRatio / GF;

    // float microstrain = strain * 1000000.0f;

    // Serial.print("Strain: ");
    // Serial.print(microstrain, 2);
    // Serial.println(" microstrain");

    // Serial.print("Time(ms)=");
    // Serial.println(timeMs);
    // Serial.print("a_x=");
    // Serial.print(ax, 3);
    // Serial.print(",a_y=");
    // Serial.print(ay, 3);
    // Serial.print(",a_z=");
    // Serial.println(az, 3);
    // Serial.print("w_x=");
    // Serial.print(wx, 3);
    // Serial.print(",w_y=");
    // Serial.print(wy, 3);
    // Serial.print(",w_z=");
    // Serial.println(wz, 3);

    // print new lines are wrong 

   

    // Write readings to SD card
    dataFile.print(timeMs);
    dataFile.print(",");
    dataFile.print(brakePSI, 1);
    dataFile.print(",");
    dataFile.print(ax, 3);
    dataFile.print(",");
    dataFile.print(ay, 3);
    dataFile.print(",");
    dataFile.print(az, 3);
    dataFile.print(",");
    dataFile.print(gx, 3);
    dataFile.print(",");
    dataFile.print(gy, 3);
    dataFile.print(",");
    dataFile.print(gz, 3);
    dataFile.print(",");
    dataFile.print(brake_temp_ambient);
    dataFile.print(",");
    dataFile.println(brake_temp);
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
    //dataFile.print(strain_reading_1);
    //dataFile.print(",");
    //dataFile.print(strain_reading_2);
    //dataFile.print(",");
    //dataFile.print(strain_raw_1);
    //dataFile.print(",");
    //dataFile.println(strain_raw_2);


    // Data Transmission
    if (++num_send >= 5){
      num_send = 0;
      loraTxUpdate(timeMs, brakePSI, ax, ay, az, gx, gy, gz, brake_temp_ambient, brake_temp);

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
