#pragma once

// Two INMP441 MEMS microphones on ONE shared I2S bus (ESP32-S3, I2S RX master).
// Updated for ESP-IDF 5.x/6.x channel-based I2S API (driver/i2s_std.h).

#include <cstddef>
#include <cstdint>
#include <vector>

#include <driver/i2s_std.h>

#include "audio/AudioSource.h"

namespace sdl {

struct Inmp441Config {
    int bclkPin = 4;           // I2S SCK / BCLK
    int wsPin = 5;             // I2S WS / LRCLK
    int dataPin = 6;           // I2S SD (shared by both mics)
    int sampleRate = 48000;    // 48 kHz -> 3.072 MHz BCLK
    int port = I2S_NUM_0;
    int dmaBufCount = 8;       // 8 x 256 frames = 2048 frames (~43 ms)
    int dmaBufLen = 256;       // frames per DMA buffer
    bool swapChannels = false;
};

inline float inmp441SlotToFloat(int32_t slot) {
    return static_cast<float>(slot >> 8) * (1.0f / 8388608.0f);
}

class Inmp441I2sSource : public IStereoSource {
public:
    explicit Inmp441I2sSource(const Inmp441Config& cfg) : cfg_(cfg) {}
    ~Inmp441I2sSource() override { end(); }

    esp_err_t begin();
    void end();

    int sampleRate() const override { return cfg_.sampleRate; }
    bool read(StereoBlock& out, std::size_t frames) override;
    bool discard(std::size_t frames);

    const Inmp441Config& config() const { return cfg_; }
    uint64_t framesRead() const { return framesRead_; }

private:
    bool readRaw(std::size_t frames);

    Inmp441Config cfg_;
    i2s_chan_handle_t rxChan_ = nullptr;
    bool installed_ = false;
    std::vector<int32_t> raw_;
    uint64_t framesRead_ = 0;
};

} // namespace sdl