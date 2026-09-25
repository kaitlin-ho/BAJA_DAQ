#include <Arduino.h>
#include <HardwareSerial.h>
#include "wifi_access_point.h"

// Assign the ESP32 pins connected to the Teensy TX and RX pins.
const int ESP_TX_PIN = 5; // GPIO pins, not the D pins 
const int ESP_RX_PIN = 6;
const int led = 8;

HardwareSerial uartTeensy(2);

void setup()
{
    Serial.begin(115200);
    uartTeensy.begin(115200, SERIAL_8N1, ESP_RX_PIN, ESP_TX_PIN);

    pinMode(led, OUTPUT);
    delay(2000);

    wifiAccessPointSetup();
    
}

void loop()
{
    while (uartTeensy.available())
    {
        Serial.write(uartTeensy.read());
    }

    digitalWrite(led, HIGH);

    //delay(1000);
    //Serial.println("Loop is running...");

    

    wifiAccessPointLoop();

}
