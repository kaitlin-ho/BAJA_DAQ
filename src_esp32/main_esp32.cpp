#include <Arduino.h>
#include <HardwareSerial.h>
#include "wifi_access_point.h"
#include "LoRa_rx.h"
#include <SPI.h>


uint32_t lastCMDSend = 0;
int startResends = 0; // number of times the ESP will send the cmd
bool lastWant = false;
bool send_stopping = false;

// PROTOTYPING =======================================================
#define CMD_PIN 7 // makeshift switch. GND = STOP, 3.3V  START
// checks for the switch pin voltage, 50ms min to activate
bool ctrlPinWantsRun() {
    static bool stable = false;
    static bool lastRaw = false;
    static uint32_t changedAt = 0;

    bool raw = digitalRead(CMD_PIN);
    if (raw != lastRaw) { lastRaw = raw; changedAt = millis(); }
    if (millis() - changedAt > 50) stable = lastRaw;
    return stable;
}

void setup()
{
    pinMode(CMD_PIN, INPUT_PULLDOWN);

    Serial.begin(115200);
    unsigned long t0 = millis();
    while (!Serial && millis() - t0 < 5000) delay(10);
    delay(1000);
    
    if (!loraRxInit()) {
        while (true) {
            Serial.println("LoRa (ESP32) init FAILED");
            delay(1000);
        }
    }
    Serial.println("LoRa (ESP32) init OK");
    wifiAccessPointSetup();
    
}

void loop()
{

    packet p;
    bool isData = false;
    uint8_t acknolwedgement = 0;
    
    wifiAccessPointLoop();

    if (loraRxPoll(p, isData, acknolwedgement)){ // if the packet is data, print it
        if (isData) {
            Serial.printf("seq=%u t=%lu ax=%.3f\n", p.seq_no, (unsigned long)p.t_ms, p.ax);
            wifiSetData(p);
        }
        else if (acknolwedgement == CMD_ACKNOLWEDGED){
            send_stopping = false; // stop sending STOP, since it was acknowledged
            Serial.println("Teensy Stopped");
        }
    }

    bool on_switch = ctrlPinWantsRun(); // if the switch is set to START, send the start command 
    bool on_wifi = wifiWantsRun(); // testing wifi

    // also, reset the send counter
    if (on_switch != lastWant){
        lastWant = on_switch;
        if (on_switch){
            send_stopping = false;
            startResends = 20;
        }
        else{
            startResends = 0;
            send_stopping = true;
        }
    }

    if (millis() - lastCMDSend > 150){
        if (send_stopping){
            loraSendCommand(CMD_STOP);
            lastCMDSend = millis();
        }
        else if (startResends > 0){
            loraSendCommand(CMD_START);
            lastCMDSend = millis();
            startResends--;
        }
    }

}
