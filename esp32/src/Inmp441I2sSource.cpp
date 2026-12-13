#include "Inmp441I2sSource.h"

#include <algorithm>

namespace sdl {

esp_err_t Inmp441I2sSource::begin() {
    if (installed_) return ESP_OK;

    i2s_chan_config_t chanCfg = I2S_CHANNEL_DEFAULT_CONFIG(cfg_.port, I2S_ROLE_MASTER);
    chanCfg.dma_desc_num = cfg_.dmaBufCount;
    chanCfg.dma_frame_num = cfg_.dmaBufLen;

    esp_err_t err = i2s_new_channel(&chanCfg, nullptr, &rxChan_);
    if (err != ESP_OK) return err;

    i2s_std_config_t stdCfg = {};
    stdCfg.clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(static_cast<uint32_t>(cfg_.sampleRate));
    stdCfg.slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_32BIT, I2S_SLOT_MODE_STEREO);
    stdCfg.gpio_cfg.mclk = I2S_GPIO_UNUSED;
    stdCfg.gpio_cfg.bclk = static_cast<gpio_num_t>(cfg_.bclkPin);
    stdCfg.gpio_cfg.ws   = static_cast<gpio_num_t>(cfg_.wsPin);
    stdCfg.gpio_cfg.dout = I2S_GPIO_UNUSED;
    stdCfg.gpio_cfg.din  = static_cast<gpio_num_t>(cfg_.dataPin);
    stdCfg.gpio_cfg.invert_flags.mclk_inv = false;
    stdCfg.gpio_cfg.invert_flags.bclk_inv = false;
    stdCfg.gpio_cfg.invert_flags.ws_inv   = false;

    err = i2s_channel_init_std_mode(rxChan_, &stdCfg);
    if (err != ESP_OK) {
        i2s_del_channel(rxChan_);
        rxChan_ = nullptr;
        return err;
    }

    err = i2s_channel_enable(rxChan_);
    if (err != ESP_OK) {
        i2s_del_channel(rxChan_);
        rxChan_ = nullptr;
        return err;
    }

    installed_ = true;
    return ESP_OK;
}

void Inmp441I2sSource::end() {
    if (!installed_) return;
    if (rxChan_) {
        i2s_channel_disable(rxChan_);
        i2s_del_channel(rxChan_);
        rxChan_ = nullptr;
    }
    installed_ = false;
}

bool Inmp441I2sSource::readRaw(std::size_t frames) {
    if (!installed_ || !rxChan_) return false;

    raw_.resize(frames * 2);
    const std::size_t bytesNeeded = frames * 2 * sizeof(int32_t);
    std::size_t totalRead = 0;
    auto* dst = reinterpret_cast<uint8_t*>(raw_.data());

    while (totalRead < bytesNeeded) {
        std::size_t bytesRead = 0;
        const esp_err_t err = i2s_channel_read(
            rxChan_, dst + totalRead, bytesNeeded - totalRead, &bytesRead, 1000);
        if (err != ESP_OK || bytesRead == 0) return false;
        totalRead += bytesRead;
    }
    return true;
}

bool Inmp441I2sSource::read(StereoBlock& out, std::size_t frames) {
    if (!readRaw(frames)) return false;

    out.sampleRate = cfg_.sampleRate;
    out.left.resize(frames);
    out.right.resize(frames);

    for (std::size_t i = 0; i < frames; ++i) {
        const float ch0 = inmp441SlotToFloat(raw_[2 * i]);
        const float ch1 = inmp441SlotToFloat(raw_[2 * i + 1]);
        if (cfg_.swapChannels) {
            out.left[i]  = ch1;
            out.right[i] = ch0;
        } else {
            out.left[i]  = ch0;
            out.right[i] = ch1;
        }
    }

    framesRead_ += frames;
    return true;
}

bool Inmp441I2sSource::discard(std::size_t frames) {
    std::size_t remaining = frames;
    while (remaining > 0) {
        const std::size_t chunk = std::min<std::size_t>(remaining, 256);
        if (!readRaw(chunk)) return false;
        remaining -= chunk;
    }
    return true;
}

} // namespace sdl