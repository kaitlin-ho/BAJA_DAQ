#pragma once
#include <stdint.h>

// defines the start and stop commands in bytes
#define CMD_START 0x01 // 1, start
#define CMD_STOP  0x02 // 2, stop
#define CMD_ACKNOLWEDGED 0x03 // 3, command received 


struct __attribute__((packed)) packet {
    uint16_t seq_no;
    uint32_t t_ms;
    float brakePSI;
    float ax;
    float ay;
    float az;
    float wx;
    float wy;
    float wz;
    double brake_temp_ambient;
    double brake_temp;
};
