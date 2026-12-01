// Standalone ESP32-S3 BNO080 acquisition. Wire protocol is decoded by bridge.py.
#include <Arduino.h>
#include <Wire.h>
#include <SparkFun_BNO08x_Arduino_Library.h>
#include <esp_timer.h>
#include <esp_rom_crc.h>

namespace {
constexpr int sdaPin = 1, sclPin = 2, interruptPin = 14;
constexpr uint32_t busHz = 100000;
constexpr uint32_t retryMs = 1000, staleMs = 250;
BNO08x imu;
esp_timer_handle_t operationTimer;
bool online;
RTC_DATA_ATTR uint8_t firstAddress = 0x4A;
uint32_t retryAt, nextPacket, missing, invalid, dropped;

//struct Stream {
  //  float value[4];
    //uint64_t time;
    //uint32_t received;
    //uint8_t sequence, accuracy;
    //bool fresh;
};
Stream streams[3]; // game rotation, gyro, accel

void report(void *, sh2_SensorEvent_t *event) {
    int id = event->reportId;
    int index;
    if (id == SH2_GAME_ROTATION_VECTOR) index = 0;
    else if (id == SH2_GYROSCOPE_CALIBRATED) index = 1;
    else if (id == SH2_ACCELEROMETER) index = 2;
    else return;

    sh2_SensorValue_t v{};
    if (event->len < (index == 0 ? 12 : 10) || sh2_decodeSensorEvent(&v, event) != SH2_OK) {
        ++invalid;
        return;
    }
    auto &s = streams[index];
    const uint64_t arrivalUs = esp_timer_get_time();
    if (s.time && v.sequence == s.sequence) {
        ++invalid;
        return;
    }
    float data[4]{};
    if (index == 0) {
        auto q = v.un.gameRotationVector;
        float norm = sqrtf(q.i*q.i + q.j*q.j + q.k*q.k + q.real*q.real);
        if (!(norm >= 0.95f && norm <= 1.05f)) { ++invalid; return; }
        data[0]=q.i/norm; data[1]=q.j/norm; data[2]=q.k/norm; data[3]=q.real/norm;
    } else {
        if (index == 1) {
            auto g = v.un.gyroscope;
            data[0]=g.x; data[1]=g.y; data[2]=g.z;
        } else {
            auto a = v.un.accelerometer;
            data[0]=a.x; data[1]=a.y; data[2]=a.z;
        }
        for (int i=0; i<3; ++i) {
            if (!isfinite(data[i]) || fabsf(data[i]) > (index == 1 ? 35.1f : 79.0f)) {
                ++invalid;
                return;
            }
        }
    }
    if (s.fresh) ++dropped;
    if (s.time) missing += uint8_t(v.sequence - s.sequence - 1);
    memcpy(s.value, data, sizeof(data));
    s.sequence=v.sequence; s.time=arrivalUs; s.accuracy=v.status;
    s.received=millis(); s.fresh=true;
}

bool configure() {
    memset(streams, 0, sizeof(streams));
    for (auto &s : streams) s.received = millis();
    uint8_t mask = SH2_CAL_ACCEL | SH2_CAL_GYRO, actual = 0;
    return sh2_setSensorCallback(report, nullptr) == SH2_OK &&
           sh2_setCalConfig(mask) == SH2_OK && sh2_getCalConfig(&actual) == SH2_OK &&
           actual == mask && imu.enableGameRotationVector(10) &&
           imu.enableGyro(10) && imu.enableAccelerometer(10);
}

bool connectSensor() {
    const uint8_t addresses[] = {firstAddress, uint8_t(firstAddress ^ 1)};
    for (uint8_t address : addresses) {
        Wire.beginTransmission(address);
        if (Wire.endTransmission() != 0) continue;
        // Some upstream SH-2 control operations wait indefinitely for a reply.
        // Restart this standalone MCU if a handshake loses the sensor midway.
        firstAddress = address ^ 1; // Try the other strap first after a handshake reboot.
        ESP_ERROR_CHECK(esp_timer_start_once(operationTimer, 3000000));
        if (!imu.begin(address, Wire)) { ESP.restart(); }
        imu.wasReset();
        bool ok = configure();
        esp_timer_stop(operationTimer);
        if (ok) { firstAddress = address; return true; }
        sh2_close();
    }
    return false;
}

void emit() {
    for (auto &s : streams) if (!s.fresh) return;
    auto earliest = streams[0].time, latest = earliest;
    for (auto &s : streams) {
        earliest = std::min(earliest, s.time);
        latest = std::max(latest, s.time);
    }
    if (latest - earliest > 10000) {
        for (auto &s : streams) if (s.time == earliest) s.fresh=false;
        ++dropped;
        return;
    }
    // Little-endian binary payload, followed by ESP ROM CRC32 (IEEE).
    uint8_t frame[75] = {'B','N','O','1'};
    size_t offset = 4;
    auto append = [&](const void *p, size_t n) { memcpy(frame+offset,p,n); offset+=n; };
    append(&nextPacket,4); ++nextPacket;
    append(&streams[0].time,8);
    for (int i=0;i<3;++i) append(streams[i].value, i == 0 ? 16 : 12);
    for (auto &s : streams) { append(&s.accuracy,1); s.fresh=false; }
    append(&missing,4); append(&invalid,4); append(&dropped,4);
    uint32_t crc = esp_rom_crc32_le(0,frame,offset);
    append(&crc,4);
    if (Serial.availableForWrite() >= int(offset)) Serial.write(frame,offset);
    else ++dropped;
}
}

void setup() {
    Serial.setTxBufferSize(1024);
    Serial.begin(460800);
    pinMode(interruptPin, INPUT_PULLUP);
    esp_timer_create_args_t timer{};
    timer.callback = [](void*) { ESP.restart(); };
    timer.name = "imu-control";
    ESP_ERROR_CHECK(esp_timer_create(&timer,&operationTimer));
    Wire.begin(sdaPin,sclPin,busHz);
    Wire.setTimeOut(20);
}

void loop() {
    if (!online) {
        if (int32_t(millis()-retryAt) < 0) { vTaskDelay(1); return; }
        online=connectSensor();
        retryAt=millis()+retryMs;
        return;
    }
    if (digitalRead(interruptPin) == LOW) sh2_service();
    else vTaskDelay(1);
    bool stale = false;
    for (auto &s : streams) stale |= millis()-s.received > staleMs;
    if (imu.wasReset() || stale) {
        sh2_close();
        online=false;
        retryAt=millis()+retryMs;
        return;
    }
    emit();
}
