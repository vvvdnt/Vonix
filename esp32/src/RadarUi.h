#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include <algorithm>
#include <cmath>

#include "direction/DirectionEngine.h"

class RadarUi {
public:
    struct Pins {
        int ledLeft   = 12;
        int ledCenter = 13;
        int ledRight  = 14;
        int buzzer    = 21;
        int i2cSda    = 8;
        int i2cScl    = 9;
    };

    RadarUi() : display_(128, 64, &Wire, -1) {}

    void begin(float micSpacingMeters) { begin(micSpacingMeters, Pins{}); }
    void begin(float micSpacingMeters, const Pins& pins) {
        pins_ = pins;
        micSpacingMeters_ = micSpacingMeters;

        pinMode(pins_.ledLeft, OUTPUT);
        pinMode(pins_.ledCenter, OUTPUT);
        pinMode(pins_.ledRight, OUTPUT);
        showLeds(sdl::Direction::Silent);

        pinMode(pins_.buzzer, OUTPUT);
        noTone(pins_.buzzer);

        Wire.begin(pins_.i2cSda, pins_.i2cScl);
        Wire.setClock(400000); // Fast-mode I2C keeps OLED updates under ~8 ms
        oledReady_ = display_.begin(SSD1306_SWITCHCAPVCC, 0x3C);

        drawListeningScreen();
    }

    // Call after each live audio block. LEDs update immediately; OLED is rate-limited
    // so I2C traffic does not drop incoming I2S microphone frames.
    void update(const sdl::DirectionResult& r, bool smoothed = true) {
        showLeds(r.direction);

        const bool dirChanged = (r.direction != lastDirection_);
        if (dirChanged) {
            playAlertTone(r.direction);
            lastDirection_ = r.direction;
        }

        const uint32_t now = millis();
        if (oledReady_ && (dirChanged || (now - lastDrawMs_ >= 120))) {
            lastDrawMs_ = now;
            const float angleDeg = estimateAngleDeg(r.delayMs);
            drawRadar(r, angleDeg, smoothed);
        }
    }

private:
    static constexpr float kPi = 3.14159265f;

    Pins pins_{};
    float micSpacingMeters_ = 0.18f;
    Adafruit_SSD1306 display_;
    bool oledReady_ = false;
    sdl::Direction lastDirection_ = sdl::Direction::Silent;
    uint32_t lastDrawMs_ = 0;

    void showLeds(sdl::Direction d) {
        digitalWrite(pins_.ledLeft,   d == sdl::Direction::Left   ? HIGH : LOW);
        digitalWrite(pins_.ledCenter, d == sdl::Direction::Center ? HIGH : LOW);
        digitalWrite(pins_.ledRight,  d == sdl::Direction::Right  ? HIGH : LOW);
    }

    void playAlertTone(sdl::Direction d) {
        if (d == sdl::Direction::Left)        tone(pins_.buzzer, 523, 85);
        else if (d == sdl::Direction::Center) tone(pins_.buzzer, 784, 70);
        else if (d == sdl::Direction::Right)  tone(pins_.buzzer, 1046, 85);
        else                                  noTone(pins_.buzzer);
    }

    float estimateAngleDeg(float delayMs) const {
        const float ratio = (delayMs * 0.001f * 343.0f) / micSpacingMeters_;
        const float clamped = std::max(-1.0f, std::min(1.0f, ratio));
        return std::asin(clamped) * (180.0f / kPi);
    }

    static const char* dirShort(sdl::Direction d) {
        switch (d) {
            case sdl::Direction::Left:   return "LEFT";
            case sdl::Direction::Center: return "CENTER";
            case sdl::Direction::Right:  return "RIGHT";
            case sdl::Direction::Silent: return "SILENT";
            default:                     return "UNK?";
        }
    }

    void drawDialBase(int cx, int cy, int rOuter, int rInner) {
        int prevX = cx - rOuter;
        int prevY = cy;
        for (int deg = -84; deg <= 90; deg += 6) {
            const float rad = deg * (kPi / 180.0f);
            const int x = cx + static_cast<int>(std::lround(std::sin(rad) * rOuter));
            const int y = cy - static_cast<int>(std::lround(std::cos(rad) * rOuter));
            display_.drawLine(prevX, prevY, x, y, SSD1306_WHITE);
            prevX = x;
            prevY = y;
        }

        for (int deg = -90; deg <= 90; deg += 12) {
            const float rad = deg * (kPi / 180.0f);
            const int x = cx + static_cast<int>(std::lround(std::sin(rad) * rInner));
            const int y = cy - static_cast<int>(std::lround(std::cos(rad) * rInner));
            display_.drawPixel(x, y, SSD1306_WHITE);
        }

        display_.drawFastHLine(cx - rOuter, cy, rOuter * 2 + 1, SSD1306_WHITE);

        const int ticks[] = {-60, -30, 0, 30, 60};
        for (int deg : ticks) {
            const float rad = deg * (kPi / 180.0f);
            const int x1 = cx + static_cast<int>(std::lround(std::sin(rad) * (rOuter - 3)));
            const int y1 = cy - static_cast<int>(std::lround(std::cos(rad) * (rOuter - 3)));
            const int x2 = cx + static_cast<int>(std::lround(std::sin(rad) * rOuter));
            const int y2 = cy - static_cast<int>(std::lround(std::cos(rad) * rOuter));
            display_.drawLine(x1, y1, x2, y2, SSD1306_WHITE);
        }

        const int dzTicks[] = {-8, +8};
        for (int deg : dzTicks) {
            const float rad = deg * (kPi / 180.0f);
            const int x1 = cx + static_cast<int>(std::lround(std::sin(rad) * (rOuter - 6)));
            const int y1 = cy - static_cast<int>(std::lround(std::cos(rad) * (rOuter - 6)));
            const int x2 = cx + static_cast<int>(std::lround(std::sin(rad) * rOuter));
            const int y2 = cy - static_cast<int>(std::lround(std::cos(rad) * rOuter));
            display_.drawLine(x1, y1, x2, y2, SSD1306_WHITE);
        }

        display_.setTextSize(1);
        display_.setCursor(18, 41);
        display_.print("L");
        display_.setCursor(104, 41);
        display_.print("R");
        display_.fillCircle(cx, cy, 2, SSD1306_WHITE);
    }

    void drawListeningScreen() {
        if (!oledReady_) return;
        display_.clearDisplay();
        display_.setTextColor(SSD1306_WHITE);
        display_.setTextSize(1);
        display_.setCursor(8, 0);
        display_.print("LIVE MIC RADAR");
        drawDialBase(64, 48, 34, 18);
        display_.setCursor(14, 55);
        display_.print("Listening (I2S)...");
        display_.display();
    }

    void drawRadar(const sdl::DirectionResult& r, float angleDeg, bool smoothed) {
        display_.clearDisplay();
        display_.setTextColor(SSD1306_WHITE);

        const int confPct = static_cast<int>(
            std::max(0.0f, std::min(1.0f, r.confidence)) * 100.0f + 0.5f);
        display_.setTextSize(1);
        display_.setCursor(0, 0);
        display_.printf("%-6s %+3.0fd %s %3d%%",
                        dirShort(r.direction), angleDeg,
                        smoothed ? "SMT" : "RAW", confPct);

        constexpr int cx = 64;
        constexpr int cy = 48;
        constexpr int rOuter = 34;
        drawDialBase(cx, cy, rOuter, 18);

        const float clampedDeg = std::max(-85.0f, std::min(85.0f, angleDeg));
        const float rad = clampedDeg * (kPi / 180.0f);
        const bool locked = (r.direction == sdl::Direction::Left ||
                             r.direction == sdl::Direction::Center ||
                             r.direction == sdl::Direction::Right);

        if (locked) {
            const int tipX = cx + static_cast<int>(std::lround(std::sin(rad) * (rOuter - 3)));
            const int tipY = cy - static_cast<int>(std::lround(std::cos(rad) * (rOuter - 3)));
            const int px = static_cast<int>(std::lround(std::cos(rad) * 2.0f));
            const int py = static_cast<int>(std::lround(std::sin(rad) * 2.0f));
            display_.fillTriangle(cx - px, cy - py, cx + px, cy + py, tipX, tipY, SSD1306_WHITE);
            display_.fillCircle(tipX, tipY, 2, SSD1306_WHITE);
        } else if (r.direction == sdl::Direction::Unknown) {
            for (int step = 6; step <= rOuter - 4; step += 4) {
                const int gx = cx + static_cast<int>(std::lround(std::sin(rad) * step));
                const int gy = cy - static_cast<int>(std::lround(std::cos(rad) * step));
                display_.drawPixel(gx, gy, SSD1306_WHITE);
            }
            display_.setCursor(0, 22);
            display_.print("LOW");
            display_.setCursor(0, 31);
            display_.print("CNF");
        }

        // Confidence bar with 30% cutoff tick
        display_.drawRect(0, 53, 128, 10, SSD1306_WHITE);
        const int fillW = static_cast<int>(
            std::max(0.0f, std::min(1.0f, r.confidence)) * 124.0f);
        if (fillW > 0) display_.fillRect(2, 55, fillW, 6, SSD1306_WHITE);
        display_.drawFastVLine(2 + 37, 51, 13, SSD1306_WHITE);

        display_.display();
    }
};