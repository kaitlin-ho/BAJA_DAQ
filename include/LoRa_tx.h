#pragma once
#include <stdint.h>

bool loraTxInit(); // checks if setup properly
void loraTxUpdate(uint32_t t_ms, float ax, float ay, float az,
        float wx, float wy, float wz); // new sample
uint8_t loraTxCheckCommand();
void loraTxSendAcknowledgement(uint8_t code);
