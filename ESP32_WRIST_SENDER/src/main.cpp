#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <string.h>
#include <math.h>

#include "config.h"
#include "audio_reader.h"

#define AUDIO_PACKET_SAMPLES 100

// MAC của ESP32_AI_RECEIVER
uint8_t receiverMac[] = {0xFC, 0xE8, 0xC0, 0xE0, 0xB9, 0xD0};

typedef struct __attribute__((packed)) {
    uint32_t frame_id;
    uint16_t packet_id;
    uint16_t total_packets;
    int16_t samples[AUDIO_PACKET_SAMPLES];
} AudioPacket;

static int16_t audio_buffer[num_samples];

static uint32_t frame_id = 0;
static bool is_first_run = true;

static uint32_t send_ok_count = 0;
static uint32_t send_fail_count = 0;

static volatile bool send_done = false;
static volatile esp_now_send_status_t last_send_status = ESP_NOW_SEND_FAIL;

// Đọc mic theo chunk nhỏ giống code gốc, tránh lỗi allocation
static bool read_pcm_exact(int16_t *dst, size_t sample_count) {
    uint8_t *out = reinterpret_cast<uint8_t *>(dst);
    size_t bytes_remaining = sample_count * sizeof(int16_t);

    while (bytes_remaining > 0) {
        size_t chunk_bytes = bytes_remaining;

        if (chunk_bytes > audio_reader::kPcmPayloadBytes) {
            chunk_bytes = audio_reader::kPcmPayloadBytes;
        }

        size_t bytes_read = audio_reader::readPcm(out, chunk_bytes);

        if (bytes_read == 0) {
            memset(out, 0, bytes_remaining);
            return false;
        }

        out += bytes_read;
        bytes_remaining -= bytes_read;
    }

    return true;
}

void calc_audio_stats(
    float *rms_out,
    float *mean_abs_out,
    int16_t *min_out,
    int16_t *max_out
) {
    int16_t min_val = 32767;
    int16_t max_val = -32768;
    int64_t sum_abs = 0;
    int64_t sum_sq = 0;

    for (int i = 0; i < num_samples; i++) {
        int16_t s = audio_buffer[i];

        if (s < min_val) {
            min_val = s;
        }

        if (s > max_val) {
            max_val = s;
        }

        sum_abs += abs((int)s);
        sum_sq += (int64_t)s * s;
    }

    *mean_abs_out = (float)sum_abs / num_samples;
    *rms_out = sqrt((float)sum_sq / num_samples);
    *min_out = min_val;
    *max_out = max_val;
}

void onDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
    last_send_status = status;
    send_done = true;
}

bool send_packet_wait(AudioPacket *packet) {
    send_done = false;
    last_send_status = ESP_NOW_SEND_FAIL;

    esp_err_t result = esp_now_send(
        receiverMac,
        reinterpret_cast<uint8_t *>(packet),
        sizeof(AudioPacket)
    );

    if (result != ESP_OK) {
        return false;
    }

    unsigned long start = millis();

    while (!send_done) {
        if (millis() - start > 50) {
            return false;
        }

        delay(1);
    }

    return last_send_status == ESP_NOW_SEND_SUCCESS;
}

void capture_audio_frame() {
    size_t samples_to_read;
    size_t start_idx;

    if (is_first_run) {
        // Lần đầu đọc đủ 1 giây audio
        samples_to_read = num_samples;
        start_idx = 0;
        is_first_run = false;
    } else {
        // Các lần sau: sliding window giống code GitHub gốc
        // Giữ lại nửa sau frame cũ, đọc thêm nửa frame mới
        memmove(
            audio_buffer,
            audio_buffer + SLIDING_STEP,
            (num_samples - SLIDING_STEP) * sizeof(audio_buffer[0])
        );

        samples_to_read = SLIDING_STEP;
        start_idx = num_samples - SLIDING_STEP;
    }

    bool ok = read_pcm_exact(audio_buffer + start_idx, samples_to_read);

    if (!ok) {
        Serial.println("WARNING: audio read failed, filled remaining with zero");
    }
}

void send_audio_frame() {
    const uint16_t total_packets = num_samples / AUDIO_PACKET_SAMPLES;

    send_ok_count = 0;
    send_fail_count = 0;

    for (uint16_t packet_id = 0; packet_id < total_packets; packet_id++) {
        AudioPacket packet;

        packet.frame_id = frame_id;
        packet.packet_id = packet_id;
        packet.total_packets = total_packets;

        int start_index = packet_id * AUDIO_PACKET_SAMPLES;

        memcpy(
            packet.samples,
            &audio_buffer[start_index],
            AUDIO_PACKET_SAMPLES * sizeof(int16_t)
        );

        bool ok = send_packet_wait(&packet);

        if (ok) {
            send_ok_count++;
        } else {
            send_fail_count++;
        }

        // 100 samples ở 16 kHz ≈ 6.25 ms audio.
        // Delay này giúp ESP-NOW không bị nghẽn queue.
        delay(6);
    }
}

void setup() {
    Serial.begin(921600);
    delay(1000);

    Serial.println("========================================");
    Serial.println("  ESP32 Wrist Sender - Sliding Audio TX");
    Serial.println("  ESP-NOW reliable packet mode");
    Serial.println("========================================");

    if (!audio_reader::begin()) {
        Serial.println("ERROR: INMP441 init failed");
        while (true) {
            delay(1000);
        }
    }

    Serial.println("INMP441 init OK");

    WiFi.mode(WIFI_STA);

    Serial.print("WRIST_SENDER MAC: ");
    Serial.println(WiFi.macAddress());

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW init failed");
        while (true) {
            delay(1000);
        }
    }

    esp_now_register_send_cb(onDataSent);

    esp_now_peer_info_t peerInfo = {};
    memcpy(peerInfo.peer_addr, receiverMac, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    if (esp_now_add_peer(&peerInfo) != ESP_OK) {
        Serial.println("Failed to add peer");
        while (true) {
            delay(1000);
        }
    }

    Serial.println("ESP-NOW audio sender ready");
}

void loop() {
    capture_audio_frame();

    float rms = 0.0f;
    float mean_abs = 0.0f;
    int16_t min_val = 0;
    int16_t max_val = 0;

    calc_audio_stats(&rms, &mean_abs, &min_val, &max_val);

    send_audio_frame();

    Serial.printf(
        "Sent frame %lu | packets=%u | min=%d max=%d mean_abs=%.1f rms=%.1f | send_ok=%lu send_fail=%lu\n",
        frame_id,
        num_samples / AUDIO_PACKET_SAMPLES,
        min_val,
        max_val,
        mean_abs,
        rms,
        send_ok_count,
        send_fail_count
    );

    frame_id++;
}