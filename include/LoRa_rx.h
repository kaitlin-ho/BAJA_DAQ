#pragma once
#include <stdint.h>
#include "packet_struct.h"

bool loraRxInit(); // checks if setup properly
bool loraRxPoll(packet &out, bool &isData, uint8_t &acknowledgement); //checks if the packet was received, non blocking

bool loraRxAvailable();
int  loraRxRssi();
uint8_t loraRxIrqFlags();
uint8_t loraRxRssiNow();
void loraSendCommand(uint8_t cmd);
