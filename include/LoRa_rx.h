#pragma once
#include <stdint.h>
#include "packet_struct.h"

bool loraRxInit(); // Checks if radio is initialized properly
bool loraRxPoll(packet &out, bool &isData, uint8_t &acknowledgement); //Checks if the packet was received (is non blocking)

bool loraRxAvailable(); // Determines if the receiving radio is available (to receive messages)
void loraSendCommand(uint8_t cmd); // Sends a command from the receiving radio
