#pragma once
#include <stdint.h>

bool loraTxInit(); // checks if setup properly
void loraTxUpdate(uint32_t t_ms, float brakePSI); // new sample
uint8_t loraTxCheckCommand();
void loraTxSendAcknowledgement(uint8_t code);
