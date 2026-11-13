#pragma once
#include "packet_struct.h"

void wifiAccessPointSetup();
void wifiAccessPointLoop();

bool wifiWantsRun(); // Send a command from a device on the wifi access point 
void wifiSetStatus(const char* s); // Depicts sampling status
void wifiSetData(const packet &p); // Displays sample data 
