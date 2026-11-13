#include <Arduino.h>
#include <SPI.h>
#include <RH_RF95.h>
#include "packet_struct.h"
#include "LoRa_tx.h"

#define RFM95_CS   10 // CS pin 10 on Teensy 4.1 
#define RFM95_INT  6 // G0 pin, pin 6
#define RFM95_RST  9 // RST pin 9
#define RF95_FREQ  915.0

static RH_RF95 rf95(RFM95_CS, RFM95_INT); // initiates the object (slave pin, interrupt pin, genertic SPI and SPI)
static bool ready = false; // to check if the lora is ready to transmit
static uint16_t seq_no = 0; // holds the sequence number 
static uint32_t lastSend = 0; // time since last packet was sent 
static const uint32_t interval_ms = 100; // ms between packets, 5 packets per second

bool loraTxInit(){
    pinMode(RFM95_RST, OUTPUT);
    // Resets the LoRa, active low
    digitalWrite(RFM95_RST, HIGH);
    delay(10);
    digitalWrite(RFM95_RST, LOW);
    delay(10);
    digitalWrite(RFM95_RST, HIGH);
    delay(10);

    SPI.begin();

    ready = rf95.init() && rf95.setFrequency(RF95_FREQ); // checks if the object is initalized and the frequnecy is set to the req freq
    if (!ready) return false;
    rf95.setTxPower(13, false); 
    return true;
}

void loraTxUpdate(uint32_t t_ms, float brakePSI, float ax, float ay, float az, float gx, float gy, float gz, double brake_temp_ambient, double brake_temp){

    if (!ready || (t_ms - lastSend < interval_ms)) return; // lora not ready
    lastSend = t_ms; // tracking time last packet was sent 

    packet p = {}; // init packet

    p.seq_no = seq_no++;
    p.t_ms = t_ms;
    p.brakePSI = brakePSI;
    p.ax = ax;
    p.ay = ay;
    p.az = az;
    p.wx = gx;
    p.wy = gy;
    p.wz = gz;
    p.brake_temp_ambient = brake_temp_ambient;
    p.brake_temp = brake_temp;

    bool sent = rf95.send((uint8_t*)&p, sizeof(p)); // p must be of data type uint8_t
    Serial.println("Packet sending...");
    rf95.waitPacketSent(); // lets the transmssion finish
    Serial.printf("send ok=%d\n", sent);
    Serial.println("Packet sent!");
}

uint8_t loraTxCheckCommand(){
    if (!rf95.available()) return 0;
    uint8_t buf[RH_RF95_MAX_MESSAGE_LEN]; // creates a buffer for the length of the packet 
    uint8_t len = sizeof(buf); 
    if (!rf95.recv(buf, &len) || len != 1) return 0; // checks if they match and ensure packet is 1 byte

    return buf[0]; // check for the 1 byte command at the beginning of the buffer
}

void loraTxSendAcknowledgement(uint8_t cmd){
    rf95.send(&cmd, 1);
    rf95.waitPacketSent();
}

