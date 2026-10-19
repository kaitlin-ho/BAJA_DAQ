#include <Arduino.h>
#include <SPI.h>
#include <RH_RF95.h>
#include "packet_struct.h"
#include "LoRa_rx.h"

// DEFINE these pins as the DX pins
#define RFM95_CS   4 // CS pin 4 on ESP32
#define RFM95_INT  3 // G0 pin, pin 3
#define RFM95_RST  5 // RST pin 5
#define RF95_FREQ  915.0
#define RFM95_EN   2

static RH_RF95 rf95(RFM95_CS, RFM95_INT); // initiates the object (slave pin, interrupt pin, genertic SPI and SPI)
static bool ready;

bool loraRxInit(){
    pinMode(RFM95_EN, OUTPUT);
    digitalWrite(RFM95_EN, HIGH);   // enable the radio
    delay(10);

    pinMode(RFM95_RST, OUTPUT);
    
    // Resets the LoRa, active low
    digitalWrite(RFM95_RST, HIGH);
    delay(10);
    digitalWrite(RFM95_RST, LOW);
    delay(10);
    digitalWrite(RFM95_RST, HIGH);
    delay(10);

    SPI.begin();

    ready = rf95.init() && rf95.setFrequency(RF95_FREQ);
    return ready;

    // ready = rf95.init() && rf95.setFrequency(RF95_FREQ); // checks if the object is initalized and the frequnecy is set to the req freq
    // if (!ready) return false; 
    // return true;
}

bool loraRxPoll(packet &out, bool &isData, uint8_t &acknowledgement){

    if (!rf95.available()) return false; //checks if the LoRa is in TX mode, if it is, do not continue
    uint8_t buf[RH_RF95_MAX_MESSAGE_LEN]; // RadioHead defines this as 251 bytes
    uint8_t len = sizeof(buf);

    if (!rf95.recv(buf, &len)){
        return false; // checks the transmitted package, must be smaller than the max length of the buffer 
    } // if packet is valid, overwrites the  buffer len with the actual length 

    if (len == sizeof(packet)){
        memcpy(&out, buf, sizeof(out)); // copies data from memory loc if the length is data (bytes defined in packet struct)
        isData = true; 
        return true;
    }
    if (len == 1){ // if the packet is the size of the command (1 byte)
        // if we want to change the ack to something other than a single byte, we need to use a byte array and copy mem
        acknowledgement = buf[0];
        isData = false;
        return true;
    }
    
    return false;
}

// may need to add a beginning byte instead of just a 1 or 2 one byte command (if there are other signals)
void loraSendCommand(uint8_t cmd){
    rf95.send(&cmd, 1); // send cmd, length 1 byte
    rf95.waitPacketSent();
}
