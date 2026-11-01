#pragma once
#include <stdint.h>

// defines the start and stop commands in bytes
#define CMD_START 0x01 // 1, start
#define CMD_STOP  0x02 // 2, stop
#define CMD_ACKNOLWEDGED 0x03 // 3, command received 


// Packet Structure
struct __attribute((packed)) packet{
    uint16_t seq_no; // Sequence number, 2 bytes, using unsigned 
    uint32_t t_ms; //4 bytes
    float ax, ay, az, wx, wy, wz; // 4 bytes each
    // total bytes: 30
};
