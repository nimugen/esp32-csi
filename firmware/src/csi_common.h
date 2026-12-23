#pragma once
#include <stdint.h>

#ifndef CSI_WIFI_CHANNEL
#define CSI_WIFI_CHANNEL 6
#endif

#ifndef CSI_TX_RATE_HZ
#define CSI_TX_RATE_HZ 80
#endif

// Locally-administered unicast MAC assigned to our dedicated ESP32-U transmitter
static const uint8_t CSI_TX_MAC[6] = {0x1A, 0x2B, 0x3C, 0x4D, 0x5E, 0x6F};

static const uint32_t CSI_PACKET_MAGIC = 0x50554C53; // "PULS"

struct __attribute__((packed)) CsiBeaconPacket {
    uint32_t magic;
    uint32_t seq;
    uint32_t tx_ms;
};
