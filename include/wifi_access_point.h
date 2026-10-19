#pragma once
#include "packet_struct.h"

void wifiAccessPointSetup();
void wifiAccessPointLoop();

bool wifiWantsRun();
void wifiSetStatus(const char* s);
void wifiSetData(const packet &p);
