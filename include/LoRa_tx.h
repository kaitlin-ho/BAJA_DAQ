#pragma once
#include <stdint.h>

bool loraTxInit(); // Checks if the radio is initialized properly
void loraTxUpdate(uint32_t t_ms, float ax, float ay, float az,
        float wx, float wy, float wz); // Sends the recent sample 
uint8_t loraTxCheckCommand(); // Checks for a STOP command from the receiver
void loraTxSendAcknowledgement(uint8_t code); // Acknowledges commands from the receiver
