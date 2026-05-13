#include <Arduino.h>
#include <WiFi.h>
#include <esp_now.h>
#include <math.h>
#include <string.h>

#include "config.h"
#include "features.h"
#include "inference.h"
#include "model.h"

#ifndef FEATURE_COUNT
#define FEATURE_COUNT N_FEATURES
#endif

#define AUDIO_PACKET_SAMPLES 100
#define MAX_PACKETS 160

typedef struct __attribute__((packed)) {
    uint32_t frame_id;
    uint16_t packet_id;
    uint16_t total_packets;
    int16_t samples[AUDIO_PACKET_SAMPLES];
} AudioPacket;

// Chỉ dùng 1 audio buffer để tránh tràn DRAM.
// ESP-NOW ghi audio vào đây.
// features.cpp cũng đọc audio từ đây qua get_audio().
static int16_t audio_buffer[num_samples];

int16_t* get_audio() {
    return audio_buffer;
}

static bool packet_received[MAX_PACKETS];

static volatile bool frame_ready = false;
static volatile bool processing_frame = false;

static uint32_t current_frame_id = 0xFFFFFFFF;
static uint16_t expected_packets = 0;
static uint16_t received_count = 0;

// Alert state
static int consecutive_abnormal = 0;
static const int ALERT_CONSECUTIVE = 3;
static const int LED_PIN = 2;

// Nếu RMS thấp hơn ngưỡng này thì coi là phòng im lặng bình thường.
// Với log của bạn, phòng im lặng rms khoảng 8-10.
// Ta đặt 25 trước. Nếu cần, có thể chỉnh lên 40 hoặc 60.
static const float SILENCE_RMS_THRESHOLD = 25.0f;

void reset_frame(uint32_t frame_id, uint16_t total_packets) {
    current_frame_id = frame_id;
    expected_packets = total_packets;
    received_count = 0;

    memset(packet_received, 0, sizeof(packet_received));
    memset(audio_buffer, 0, sizeof(audio_buffer));
}

// Callback kiểu cũ cho Arduino-ESP32 core cũ
void onDataRecv(const uint8_t *mac_addr, const uint8_t *incomingData, int len) {
    if (len != sizeof(AudioPacket)) {
        return;
    }

    // Khi đang xử lý AI hoặc frame trước đã sẵn sàng,
    // bỏ packet mới để tránh ghi đè audio_buffer.
    if (frame_ready || processing_frame) {
        return;
    }

    AudioPacket packet;
    memcpy(&packet, incomingData, sizeof(packet));

    if (packet.total_packets != MAX_PACKETS) {
        return;
    }

    if (packet.packet_id >= MAX_PACKETS) {
        return;
    }

    if (packet.frame_id != current_frame_id) {
        reset_frame(packet.frame_id, packet.total_packets);
    }

    if (!packet_received[packet.packet_id]) {
        int start_index = packet.packet_id * AUDIO_PACKET_SAMPLES;

        memcpy(
            &audio_buffer[start_index],
            packet.samples,
            AUDIO_PACKET_SAMPLES * sizeof(int16_t)
        );

        packet_received[packet.packet_id] = true;
        received_count++;
    }

    if (received_count >= expected_packets) {
        frame_ready = true;
    }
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

void setup() {
    Serial.begin(921600);
    delay(1000);

    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW);

    WiFi.mode(WIFI_STA);

    Serial.println("========================================");
    Serial.println("  ESP32 AI Receiver - Audio + AI");
    Serial.println("  One-buffer + silence gate version");
    Serial.println("========================================");
    Serial.print("AI_RECEIVER MAC: ");
    Serial.println(WiFi.macAddress());

    Serial.printf("  Features:   %d\n", N_FEATURES);
    Serial.printf("  Components: %d\n", N_COMPONENTS);
    Serial.printf("  Gamma:      %.10f\n", GAMMA);
    Serial.printf("  Intercept:  %.4f\n", INTERCEPT);
    Serial.printf("  Threshold1: %.4f\n", THRESHOLD_1);
    Serial.printf("  Threshold2: %.4f\n", THRESHOLD_2);
    Serial.printf("  Silence RMS threshold: %.1f\n", SILENCE_RMS_THRESHOLD);
    Serial.println("========================================");

    if (esp_now_init() != ESP_OK) {
        Serial.println("ESP-NOW init failed");
        while (true) {
            delay(1000);
        }
    }

    esp_now_register_recv_cb(onDataRecv);

    features_init();

    Serial.println("ESP-NOW audio receiver ready");
    Serial.println("Waiting for audio frames...\n");
}

void loop() {
    if (!frame_ready) {
        delay(1);
        return;
    }

    processing_frame = true;

    uint32_t processed_frame_id = current_frame_id;
    uint16_t processed_packets = received_count;
    uint16_t processed_expected = expected_packets;

    // Đánh dấu frame này đã lấy ra xử lý.
    frame_ready = false;

    float rms = 0.0f;
    float mean_abs = 0.0f;
    int16_t min_val = 0;
    int16_t max_val = 0;

    calc_audio_stats(&rms, &mean_abs, &min_val, &max_val);

    // Gate im lặng:
    // Nếu âm lượng quá nhỏ, coi là bình thường và bỏ qua AI.
    if (rms < SILENCE_RMS_THRESHOLD) {
        consecutive_abnormal = 0;
        digitalWrite(LED_PIN, LOW);

        Serial.printf(
            "[FRAME %lu] packets=%u/%u | audio: min=%d max=%d mean_abs=%.1f rms=%.1f | [NORMAL_SILENCE] skipped AI\n",
            processed_frame_id,
            processed_packets,
            processed_expected,
            min_val,
            max_val,
            mean_abs,
            rms
        );

        processing_frame = false;
        return;
    }

    unsigned long t1 = millis();

    float features[FEATURE_COUNT];
    extract_features(features);

    unsigned long t2 = millis();

    float score = ocsvm_score(features);

    unsigned long t3 = millis();

    const char *label;

    if (score >= THRESHOLD_2) {
        label = "NORMAL";
        consecutive_abnormal = 0;
        digitalWrite(LED_PIN, LOW);
    } else if (score <= THRESHOLD_1) {
        label = "ABNORMAL";
        consecutive_abnormal++;
    } else {
        label = "UNCERTAIN";
    }

    bool alert = consecutive_abnormal >= ALERT_CONSECUTIVE;

    if (alert) {
        digitalWrite(LED_PIN, HIGH);
    }

    Serial.printf(
        "[FRAME %lu] packets=%u/%u | audio: min=%d max=%d mean_abs=%.1f rms=%.1f | [%s] score=%.4f | feat=%lums infer=%lums",
        processed_frame_id,
        processed_packets,
        processed_expected,
        min_val,
        max_val,
        mean_abs,
        rms,
        label,
        score,
        t2 - t1,
        t3 - t2
    );

    if (alert) {
        Serial.printf(" *** ALERT (%d consecutive) ***", consecutive_abnormal);
    }

    Serial.println();

    Serial.printf(
        "  features[0..4]: %.2f, %.2f, %.2f, %.2f, %.2f\n",
        features[0],
        features[1],
        features[2],
        features[3],
        features[4]
    );

    processing_frame = false;
}