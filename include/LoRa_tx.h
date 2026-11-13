#pragma once
#include <stdint.h>

bool loraTxInit(); // checks if setup properly
void loraTxUpdate(uint32_t t_ms, float brakePSI, float ax, float ay, float az, float gx, float gy, float gz, double brake_temp_ambient, double brake_temp); // new sample
uint8_t loraTxCheckCommand();
void loraTxSendAcknowledgement(uint8_t code);
