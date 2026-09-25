#include <Arduino.h>
#include "mpu.h"
#include <SPI.h>
#include <SD.h>
#include <Wire.h>

#define SAMPLE_RATE_HZ 80 
// should be around 12.5ms per sample (80Hz)

// teensy pins connected to the ESP32 TX and RX pins
const int ESP32_RX_PIN = 24; // constant expression, 
const int ESP32_TX_PIN = 25;

char Filename[32];
File dataFile; // Instantiate the file

// Sampling timer & flag
IntervalTimer sampleTimer; //creates a timer isolated from the rest of the code
volatile bool sampleDue = false; // voltatile used to indicate that the variable changes
// sampleDue: should we check for a sample? 

// sets sampleDue to true, which tells the main loop to read the MPU sensor
void SampleNow()
{
  sampleDue = true;
}


// LED Blinking, flags since we cannot use delay() in the main loop (it would interfere with the sampling rate)
const int ledPin = LED_BUILTIN;
bool ledOn = false;
unsigned long ledCycleStart = 0;

const unsigned long ledPeriod   = 1000; // blink once every 1000ms
const unsigned long ledOnTime   = 50;   // LED stays on for 50ms each blink

void updateLED()
{
  unsigned long now = millis();
  unsigned long elapsed = now - ledCycleStart;

  if (elapsed >= ledPeriod)
  {
    // Start a new blink cycle
    ledCycleStart = now;
    ledOn = true;
    digitalWrite(ledPin, HIGH);
  }
  else if (elapsed >= ledOnTime && ledOn)
  {
    // Turn it back off after the short "on" window
    ledOn = false;
    digitalWrite(ledPin, LOW);
  }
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
// main() functions
// run by arduino (generally runs init(), setup(), and then loop)

void setup()
{
  // initializes serial communication, Serial.bein(baud)
  Serial.begin(115200); //baud rate: rate at which information is transferred, 115200 is standard in UART (like TX/RX lines), Teensy has physical UART pins
  // Note: baud rate must match for both the sender and reciever 
  if (ESP32_RX_PIN >= 0)
  {
    Serial1.setRX(ESP32_RX_PIN);
  }
  if (ESP32_TX_PIN >= 0)
  {
    Serial1.setTX(ESP32_TX_PIN);
  }
  Serial1.begin(115200);
  
  while (!Serial && (millis() < 5000));
  // millis() returns number of ms since the board started running the program
  // essentially checks if the serial port is connected, and if not, it waits
  // empty loop until the port is connected or 5 seconds have passed (if there is no port connected, like if it's only powered by battery)

  Wire.begin(); // initializes I2C bus controller (since it's dedicated I2C, we don't need to specifiy pins)
  pinMode(ledPin, OUTPUT); // sets pin 13 as an output pin (for the LED)

  // MPU6050 initialization
  if (!initMPU()) // check if it's initialized properly
  {
    Serial.println("ERROR: MPU6050 not found."); // if not initialized, print error message
    while (true) delay(1000);
  }

  // SD Card initialization
  if (!SD.begin(BUILTIN_SDCARD)) // same as above
  {
    Serial.println("ERROR: SD init failed.");
    while (true) delay(1000);
  }


  buildFilename();

  dataFile = SD.open(Filename, FILE_WRITE); //open the file
  // check if it exists, then creates it if it doesn't
  if (!dataFile)
  {
    Serial.println("ERROR: could not open file.");
    while (true) delay(1000);
  }

  // set up file headers
  dataFile.println("Time(ms), a_x, a_y, a_z, w_x, w_y, w_z");
  dataFile.flush();

  Serial.println("Logging MPU data...");

  // start sampling timer
  sampleTimer.begin(SampleNow, 1000000UL / SAMPLE_RATE_HZ);
}


void loop()
{

  // checks if we have flagged that a sample is due 
  if (sampleDue)
  {
    sampleDue = false; // if we need to sample, reset the flag to false

    float ax, ay, az, wx, wy, wz; // instantiate variables for acceleration and angular velocity
    readMPU(ax, ay, az, wx, wy, wz); // reads information from sensor 

    unsigned long timeMs = millis();

    Serial.print("Time(ms)=");
    Serial.println(timeMs);
    Serial.print("a_x=");
    Serial.print(ax, 3);
    Serial.print(", a_y=");
    Serial.print(ay, 3);
    Serial.print(", a_z=");
    Serial.println(az, 3);
    Serial.print("w_x=");
    Serial.print(wx, 3);
    Serial.print(", w_y=");
    Serial.print(wy, 3);
    Serial.print(", w_z=");
    Serial.println(wz, 3);

    Serial1.print("Time(ms)=");
    Serial1.println(timeMs);
    Serial1.print("a_x=");
    Serial1.print(ax, 3);
    Serial1.print(", a_y=");
    Serial1.print(ay, 3);
    Serial1.print(", a_z=");
    Serial1.println(az, 3);
    Serial1.print("w_x=");
    Serial1.print(wx, 3);
    Serial1.print(", w_y=");
    Serial1.print(wy, 3);
    Serial1.print(", w_z=");
    Serial1.println(wz, 3);

    updateLED(); // checks if it's time to toggle LED
    dataFile.print(timeMs);
    dataFile.print(",");
    dataFile.print(ax, 3);
    dataFile.print(",");
    dataFile.print(ay, 3);
    dataFile.print(",");
    dataFile.print(az, 3);
    dataFile.print(",");
    dataFile.print(wx, 3);
    dataFile.print(",");
    dataFile.print(wy, 3);
    dataFile.print(",");
    dataFile.println(wz, 3);
  }

  dataFile.flush(); // flushes data to the SD card (basically ensures data isn't lost if power is lost)
}
