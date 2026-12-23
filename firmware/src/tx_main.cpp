#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include "csi_common.h"

static uint32_t g_seq = 0;
static uint32_t g_last_tx_us = 0;
static uint32_t g_last_log_ms = 0;
static uint32_t g_tx_ok = 0;
static uint32_t g_tx_err = 0;

static const uint32_t TX_INTERVAL_US = 1000000UL / CSI_TX_RATE_HZ;
static const uint8_t BROADCAST_MAC[6] = {0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF};

void setup() {
    Serial.begin(921600);
    delay(300);
    Serial.println("\n[CSI-TX] Starting ESP32-U CSI Transmitter...");

    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false); // Keep Wi-Fi ON (wifioff=false)
    delay(100);

    // Assign fixed locally-administered MAC so RX can filter strictly for this TX
    esp_err_t mac_err = esp_wifi_set_mac(WIFI_IF_STA, const_cast<uint8_t *>(CSI_TX_MAC));

    // Lock channel, enable OFDM HT20, and disable power saving
    esp_wifi_set_ps(WIFI_PS_NONE);
    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_11B | WIFI_PROTOCOL_11G | WIFI_PROTOCOL_11N);
    esp_wifi_set_bandwidth(WIFI_IF_STA, WIFI_BW20);
    esp_wifi_set_promiscuous(true);
    esp_err_t ch_err = esp_wifi_set_channel(CSI_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);
    esp_wifi_set_promiscuous(false);

    // Slightly moderate TX power for clean indoor room sensing (max is 84 = 21 dBm)
    // 60 = 15 dBm; increase up to 78 if rooms are large
    esp_wifi_set_max_tx_power(60);

    if (esp_now_init() != ESP_OK) {
        Serial.println("[CSI-TX] ERROR: esp_now_init failed!");
        while (true) {
            delay(1000);
        }
    }

    esp_now_peer_info_t peer = {};
    memcpy(peer.peer_addr, BROADCAST_MAC, 6);
    peer.channel = CSI_WIFI_CHANNEL;
    peer.ifidx = WIFI_IF_STA;
    peer.encrypt = false;
    if (esp_now_add_peer(&peer) != ESP_OK) {
        Serial.println("[CSI-TX] ERROR: esp_now_add_peer failed!");
        while (true) {
            delay(1000);
        }
    }

    // Force HT20 OFDM rate for ESP-NOW broadcasts so RX hardware always generates full CSI
    esp_now_rate_config_t rate_cfg = {
        .phymode = WIFI_PHY_MODE_HT20,
        .rate = WIFI_PHY_RATE_MCS0_LGI,
        .ersu = false,
        .dcm = false,
    };
    esp_err_t rate_err = esp_now_set_peer_rate_config(BROADCAST_MAC, &rate_cfg);

    uint8_t actual_ch = 0;
    wifi_second_chan_t second_ch;
    esp_wifi_get_channel(&actual_ch, &second_ch);
    Serial.printf("[CSI-TX] mac_err=%d ch_err=%d rate_err=%d actual_ch=%d actual_mac=%s\n",
                  (int)mac_err, (int)ch_err, (int)rate_err, actual_ch, WiFi.macAddress().c_str());

    Serial.printf("[CSI-TX] Ready. Channel=%d, Rate=%d Hz, MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",
                  CSI_WIFI_CHANNEL, CSI_TX_RATE_HZ,
                  CSI_TX_MAC[0], CSI_TX_MAC[1], CSI_TX_MAC[2],
                  CSI_TX_MAC[3], CSI_TX_MAC[4], CSI_TX_MAC[5]);
    g_last_tx_us = micros();
    g_last_log_ms = millis();
}

void loop() {
    uint32_t now_us = micros();
    if ((uint32_t)(now_us - g_last_tx_us) >= TX_INTERVAL_US) {
        g_last_tx_us += TX_INTERVAL_US;
        // Prevent drift if delayed
        if ((uint32_t)(now_us - g_last_tx_us) > TX_INTERVAL_US * 4) {
            g_last_tx_us = now_us;
        }

        CsiBeaconPacket pkt;
        pkt.magic = CSI_PACKET_MAGIC;
        pkt.seq = g_seq++;
        pkt.tx_ms = millis();

        esp_err_t res = esp_now_send(BROADCAST_MAC, reinterpret_cast<const uint8_t *>(&pkt), sizeof(pkt));
        if (res == ESP_OK) {
            g_tx_ok++;
        } else {
            g_tx_err++;
        }
    }

    uint32_t now_ms = millis();
    if (now_ms - g_last_log_ms >= 5000) {
        g_last_log_ms = now_ms;
        Serial.printf("[CSI-TX] seq=%lu ok=%lu err=%lu\n",
                      (unsigned long)g_seq, (unsigned long)g_tx_ok, (unsigned long)g_tx_err);
    }
}
