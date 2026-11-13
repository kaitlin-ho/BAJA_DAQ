
#include <Arduino.h>
#include <HardwareSerial.h>
#include "wifi_access_point.h"
#include "LoRa_rx.h"
#include <SPI.h>

uint32_t lastCMDSend = 0;
int startResends = 0;
bool lastWant = false;
bool send_stopping = false;

// Physical START/STOP switch
#define CMD_PIN 7

bool ctrlPinWantsRun() {
    static bool stable = false;
    static bool lastRaw = false;
    static uint32_t changedAt = 0;

    bool raw = digitalRead(CMD_PIN);

    if (raw != lastRaw) {
        lastRaw = raw;
        changedAt = millis();
    }

    if (millis() - changedAt > 50) {
        stable = lastRaw;
    }

    return stable;
}

void setup() {
    pinMode(CMD_PIN, INPUT_PULLDOWN);

    Serial.begin(115200);

    unsigned long t0 = millis();

    while (!Serial && millis() - t0 < 5000) {
        delay(10);
    }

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

void loop() {

    packet p = {};
    bool isData = false;
    uint8_t acknowledgement = 0;

    // Keep the Wi-Fi server running
    wifiAccessPointLoop();

    // Check for incoming LoRa packets
    if (loraRxPoll(p, isData, acknowledgement)) {


        if (isData) {
            startResends = 0;

            Serial.printf(
                "seq=%u | t=%lu ms | Brake Pressure=%.1f PSI\n",
                p.seq_no,
                (unsigned long)p.t_ms,
                p.brakePSI
            );

            wifiSetData(p);
        }

        else if (acknowledgement == CMD_ACKNOLWEDGED) {

            send_stopping = false;

            Serial.println("Teensy Stopped");
        }
    }

    // Read physical switch
    bool on_switch = ctrlPinWantsRun();

    // Existing Wi-Fi control state
    bool on_wifi = wifiWantsRun();
    (void)on_wifi; // Suppress unused-variable warning

    // Detect switch changes
    if (on_switch != lastWant) {

        Serial.printf(
            "Switch changed to: %s\n",
            on_switch ? "START" : "STOP"
        );

        lastWant = on_switch;

        if (on_switch) {
            send_stopping = false;
            startResends = 20;
        }
        else {
            startResends = 0;
            send_stopping = true;
        }
    }

    // Transmit START/STOP commands
    if (millis() - lastCMDSend > 100) {

        if (send_stopping) {

            loraSendCommand(CMD_STOP);

            lastCMDSend = millis();
        }

        else if (startResends > 0) {

            Serial.println("ESP32 SENDING START");

            loraSendCommand(CMD_START);

            lastCMDSend = millis();

            startResends--;
        }
    }
}
