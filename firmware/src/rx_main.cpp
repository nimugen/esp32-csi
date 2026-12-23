#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <esp_wifi.h>
#include <math.h>
#include "csi_common.h"

// Ring buffer for lock-free handoff from Wi-Fi CSI callback to main loop
static constexpr size_t CSI_RING_SIZE = 32;
static constexpr size_t CSI_MAX_BYTES = 256; // Up to 128 complex subcarriers

struct CsiFrame {
    uint32_t seq;
    uint32_t rx_ms;
    int8_t rssi;
    uint16_t len;
    int8_t buf[CSI_MAX_BYTES];
};

static CsiFrame g_ring[CSI_RING_SIZE];
static volatile uint32_t g_write_idx = 0;
static volatile uint32_t g_read_idx = 0;
static volatile uint32_t g_frame_seq = 0;
static volatile uint32_t g_dropped = 0;
static volatile uint32_t g_seen_other = 0;
static volatile uint32_t g_espnow_rx = 0;
static uint8_t g_last_other_mac[6] = {0};
static uint8_t g_last_espnow_mac[6] = {0};

static void on_espnow_recv(const esp_now_recv_info_t *recv_info, const uint8_t *data, int len) {
    (void)data;
    (void)len;
    g_espnow_rx = g_espnow_rx + 1;
    if (recv_info && recv_info->src_addr) {
        memcpy(g_last_espnow_mac, recv_info->src_addr, 6);
    }
}

// Accept either the custom TX MAC or the ESP32-U's factory MAC (00:70:07:82:B6:80)
static const uint8_t ESP32U_FACTORY_MAC[6] = {0x00, 0x70, 0x07, 0x82, 0xB6, 0x80};

// Set to true to capture ONLY packets from our ESP32-U TX.
// Send 'a' over serial to toggle "all MACs" mode, '1'..'11' (or 'c') to test channels.
static volatile bool g_filter_tx_mac = true;
static uint8_t g_current_channel = CSI_WIFI_CHANNEL;

static void IRAM_ATTR csi_rx_callback(void *ctx, wifi_csi_info_t *info) {
    if (!info || !info->buf || info->len <= 0) {
        return;
    }

    if (g_filter_tx_mac) {
        bool is_tx = (memcmp(info->mac, CSI_TX_MAC, 6) == 0) ||
                     (memcmp(info->mac, ESP32U_FACTORY_MAC, 6) == 0);
        if (!is_tx) {
            g_seen_other = g_seen_other + 1;
            memcpy(g_last_other_mac, info->mac, 6);
            return;
        }
    }

    uint32_t next_write = (g_write_idx + 1) % CSI_RING_SIZE;
    if (next_write == g_read_idx) {
        g_dropped = g_dropped + 1;
        return;
    }

    CsiFrame &slot = g_ring[g_write_idx];
    uint32_t seq = g_frame_seq;
    g_frame_seq = seq + 1;
    slot.seq = seq;
    slot.rx_ms = millis();
    slot.rssi = info->rx_ctrl.rssi;
    uint16_t copy_len = (info->len > (int)CSI_MAX_BYTES) ? CSI_MAX_BYTES : (uint16_t)info->len;
    slot.len = copy_len;
    memcpy(slot.buf, info->buf, copy_len);

    g_write_idx = next_write;
}

static void promiscuous_rx_cb(void *buf, wifi_promiscuous_pkt_type_t type) {
    // Promiscuous callback required so Wi-Fi hardware delivers CSI for non-associated frames
    (void)buf;
    (void)type;
}

void setup() {
    Serial.begin(921600);
    delay(300);
    Serial.println("\n[CSI-RX] Starting ESP32S NodeMCU32 CSI Receiver...");

    WiFi.mode(WIFI_STA);
    WiFi.disconnect(false); // Keep Wi-Fi ON (wifioff=false)
    delay(100);
    esp_wifi_set_ps(WIFI_PS_NONE);

    // Enable promiscuous mode on the fixed channel + ESP-NOW so TX broadcast frames always trigger CSI
    esp_now_init();
    esp_now_register_recv_cb(on_espnow_recv);
    esp_wifi_set_promiscuous(true);
    wifi_promiscuous_filter_t filt = {
        .filter_mask = WIFI_PROMIS_FILTER_MASK_MGMT | WIFI_PROMIS_FILTER_MASK_DATA
    };
    esp_wifi_set_promiscuous_filter(&filt);
    esp_wifi_set_promiscuous_rx_cb(&promiscuous_rx_cb);
    esp_wifi_set_channel(CSI_WIFI_CHANNEL, WIFI_SECOND_CHAN_NONE);

    wifi_csi_config_t csi_config = {
        .lltf_en = true,
        .htltf_en = true,
        .stbc_htltf2_en = true,
        .ltf_merge_en = true,
        .channel_filter_en = true,
        .manu_scale = false,
        .shift = 0,
    };

    ESP_ERROR_CHECK(esp_wifi_set_csi_config(&csi_config));
    ESP_ERROR_CHECK(esp_wifi_set_csi_rx_cb(&csi_rx_callback, nullptr));
    ESP_ERROR_CHECK(esp_wifi_set_csi(true));

    Serial.printf("[CSI-RX] Ready. Channel=%d, Filtering TX MAC=%02X:%02X:%02X:%02X:%02X:%02X\n",
                  CSI_WIFI_CHANNEL,
                  CSI_TX_MAC[0], CSI_TX_MAC[1], CSI_TX_MAC[2],
                  CSI_TX_MAC[3], CSI_TX_MAC[4], CSI_TX_MAC[5]);
    Serial.println("[CSI-RX] Commands: 'a' = toggle filter (TX-only vs all Wi-Fi packets)");
    Serial.println("[CSI-RX] Output format: CSI,seq,ms,rssi,n_subcarriers,amp_0,amp_1,...");
}

void loop() {
    static uint32_t last_rx_ms = 0;
    static uint32_t last_diag_ms = 0;

    // Handle simple serial toggle commands
    while (Serial.available()) {
        int c = Serial.read();
        if (c == 'a' || c == 'A') {
            g_filter_tx_mac = !g_filter_tx_mac;
            Serial.printf("[CSI-RX] TX MAC filter: %s\n", g_filter_tx_mac ? "ON (TX-only)" : "OFF (ALL Wi-Fi)");
        } else if (c == 'c' || c == 'C') {
            g_current_channel = (g_current_channel == 6) ? 1 : 6;
            esp_wifi_set_channel(g_current_channel, WIFI_SECOND_CHAN_NONE);
            Serial.printf("[CSI-RX] Switched to channel %d\n", g_current_channel);
        }
    }

    // Drain ring buffer and stream amplitudes as CSV
    while (g_read_idx != g_write_idx) {
        last_rx_ms = millis();
        const CsiFrame &f = g_ring[g_read_idx];
        uint16_t n_sc = f.len / 2;

        // Build line in a local buffer for fast single Serial.write
        static char line_buf[1024];
        int pos = snprintf(line_buf, sizeof(line_buf), "CSI,%lu,%lu,%d,%u",
                           (unsigned long)f.seq,
                           (unsigned long)f.rx_ms,
                           (int)f.rssi,
                           (unsigned)n_sc);

        for (uint16_t i = 0; i < n_sc && pos < (int)sizeof(line_buf) - 12; i++) {
            float imag = (float)f.buf[2 * i];
            float real = (float)f.buf[2 * i + 1];
            float amp = sqrtf(real * real + imag * imag);
            pos += snprintf(line_buf + pos, sizeof(line_buf) - pos, ",%.2f", amp);
        }

        if (pos < (int)sizeof(line_buf) - 2) {
            line_buf[pos++] = '\n';
            line_buf[pos] = '\0';
        }
        Serial.write(reinterpret_cast<const uint8_t *>(line_buf), pos);

        g_read_idx = (g_read_idx + 1) % CSI_RING_SIZE;
    }

    uint32_t now_ms = millis();
    if (now_ms - last_rx_ms > 3000 && now_ms - last_diag_ms > 3000) {
        last_diag_ms = now_ms;
        Serial.printf("[CSI-RX] Waiting for TX on ch %d... (espnow_rx=%lu from %02X:%02X:%02X:%02X:%02X:%02X | other_csi=%lu last=%02X:%02X:%02X:%02X:%02X:%02X)\n",
                      g_current_channel,
                      (unsigned long)g_espnow_rx,
                      g_last_espnow_mac[0], g_last_espnow_mac[1], g_last_espnow_mac[2],
                      g_last_espnow_mac[3], g_last_espnow_mac[4], g_last_espnow_mac[5],
                      (unsigned long)g_seen_other,
                      g_last_other_mac[0], g_last_other_mac[1], g_last_other_mac[2],
                      g_last_other_mac[3], g_last_other_mac[4], g_last_other_mac[5]);
    }
}
