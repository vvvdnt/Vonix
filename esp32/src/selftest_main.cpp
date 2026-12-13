// ESP32-S3 Sound Direction Radar Prototype
// 180-deg OLED Radar + Piezo Haptic Alert + RAW/SMOOTH TemporalSmoother Toggle

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <vector>

#include "direction/DirectionEngine.h"
#include "direction/TemporalSmoother.h"

using namespace sdl;

namespace {

constexpr int kLedLeft   = 12;
constexpr int kLedCenter = 13;
constexpr int kLedRight  = 14;

constexpr int kBtnLeft   = 15; // Red    (key 1)
constexpr int kBtnCenter = 16; // Yellow (key 2)
constexpr int kBtnRight  = 17; // Green  (key 3)
constexpr int kBtnNoise  = 18; // Blue   (key 4)

constexpr int kPotAngle  = 1;  // Top slider    (ADC1): -27..+27 samples
constexpr int kPotNoise  = 2;  // Bottom slider (ADC1): 0.00..0.40 noise

constexpr int kBuzzerPin = 21; // Piezo alert (simulates haptic pulse)
constexpr int kSwSmooth  = 10; // Slide switch: Left=RAW (HIGH), Right=SMOOTH (LOW)

constexpr int kI2cSda = 8;
constexpr int kI2cScl = 9;
constexpr int kScreenW = 128;
constexpr int kScreenH = 64;
constexpr int kPad = 64;
constexpr float kPi = 3.14159265f;

Adafruit_SSD1306 g_display(kScreenW, kScreenH, &Wire, -1);
bool g_oledReady = false;

struct DemoPreset {
    const char* label;
    int tdoaSamples;
    float farEarDb;
    float noiseAmp;
};

const DemoPreset kPresets[4] = {
    {"LEFT BURST",  -18, 5.0f, 0.00f},
    {"CENTER",        0, 0.0f, 0.00f},
    {"RIGHT BURST", +18, 5.0f, 0.00f},
    {"NOISY LEFT",  -18, 5.0f, 0.30f},
};

struct XorShift32 {
    uint32_t s;
    explicit XorShift32(uint32_t seed) : s(seed ? seed : 1u) {}
    float uniform() {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return static_cast<float>(s) * (2.0f / 4294967296.0f) - 1.0f;
    }
};

std::vector<float> g_src, g_left, g_right;
DirectionEngine g_engine;
TemporalSmoother g_smoother(g_engine.config());

int g_lastSliderTdoa = 0;
int g_lastSliderNoiseStep = 0;
bool g_lastSmoothMode = false;
Direction g_lastDirection = Direction::Silent;

// Remember last scenario so toggling RAW/SMOOTH immediately refreshes the radar
int g_curTdoa = 0;
float g_curFarDb = 0.0f;
float g_curNoise = 0.0f;
bool g_hasRunOnce = false;

void makeSource(std::vector<float>& src, std::size_t n, uint32_t seed) {
    src.resize(n);
    XorShift32 rng(seed);
    float lp = 0.0f, peak = 0.0f;
    for (std::size_t i = 0; i < n; ++i) {
        lp = 0.55f * rng.uniform() + 0.45f * lp;
        src[i] = lp;
        peak = std::max(peak, std::fabs(lp));
    }
    for (float& v : src) v /= peak;
}

void makeStereo(int tdoaSamples, float farEarDb, float noiseAmp,
                std::vector<float>& left, std::vector<float>& right) {
    constexpr std::size_t n = 2048;
    left.resize(n);
    right.resize(n);
    const float farGain = std::pow(10.0f, -std::fabs(farEarDb) / 20.0f);
    const int d = std::abs(tdoaSamples);
    XorShift32 noiseL(111), noiseR(222);

    for (std::size_t i = 0; i < n; ++i) {
        const float nearS = 0.3f * g_src[i + kPad];
        const float farS  = 0.3f * farGain * g_src[i + kPad - d];
        float l, r;
        if (tdoaSamples > 0)      { r = nearS; l = farS; }
        else if (tdoaSamples < 0) { l = nearS; r = farS; }
        else                      { l = nearS; r = nearS; }
        left[i]  = l + noiseAmp * noiseL.uniform();
        right[i] = r + noiseAmp * noiseR.uniform();
    }
}

void showDirectionLeds(Direction d) {
    digitalWrite(kLedLeft,   d == Direction::Left   ? HIGH : LOW);
    digitalWrite(kLedCenter, d == Direction::Center ? HIGH : LOW);
    digitalWrite(kLedRight,  d == Direction::Right  ? HIGH : LOW);
}

void playAlertTone(Direction d) {
    if (d == Direction::Left)        tone(kBuzzerPin, 523, 85);  // C5: Left alert
    else if (d == Direction::Center) tone(kBuzzerPin, 784, 70);  // G5: Center alert
    else if (d == Direction::Right)  tone(kBuzzerPin, 1046, 85); // C6: Right alert
    else                             noTone(kBuzzerPin);         // Silent on UNKNOWN/SILENT
}

float estimateAngleDeg(float delayMs) {
    const float spacing = g_engine.config().micSpacingMeters;
    const float ratio = (delayMs * 0.001f * 343.0f) / spacing;
    const float clamped = std::max(-1.0f, std::min(1.0f, ratio));
    return std::asin(clamped) * (180.0f / kPi);
}

const char* dirShort(Direction d) {
    switch (d) {
        case Direction::Left:   return "LEFT";
        case Direction::Center: return "CENTER";
        case Direction::Right:  return "RIGHT";
        case Direction::Silent: return "SILENT";
        default:                return "UNK?";
    }
}

int readSliderTdoa() {
    const int raw = analogRead(kPotAngle);
    return static_cast<int>(std::lround((raw / 4095.0f) * 54.0f)) - 27;
}

int readSliderNoiseStep() {
    const int raw = analogRead(kPotNoise);
    return static_cast<int>(std::lround((raw / 4095.0f) * 20.0f));
}

void drawRadarDialBase(int cx, int cy, int rOuter, int rInner) {
    // Outer 180-degree semicircle arc
    int prevX = cx - rOuter;
    int prevY = cy;
    for (int deg = -84; deg <= 90; deg += 6) {
        const float rad = deg * (kPi / 180.0f);
        const int x = cx + static_cast<int>(std::lround(std::sin(rad) * rOuter));
        const int y = cy - static_cast<int>(std::lround(std::cos(rad) * rOuter));
        g_display.drawLine(prevX, prevY, x, y, SSD1306_WHITE);
        prevX = x;
        prevY = y;
    }

    // Dotted inner range ring
    for (int deg = -90; deg <= 90; deg += 12) {
        const float rad = deg * (kPi / 180.0f);
        const int x = cx + static_cast<int>(std::lround(std::sin(rad) * rInner));
        const int y = cy - static_cast<int>(std::lround(std::cos(rad) * rInner));
        g_display.drawPixel(x, y, SSD1306_WHITE);
    }

    // Baseline
    g_display.drawFastHLine(cx - rOuter, cy, rOuter * 2 + 1, SSD1306_WHITE);

    // Major angle ticks (-60, -30, 0, +30, +60)
    const int ticks[] = {-60, -30, 0, 30, 60};
    for (int deg : ticks) {
        const float rad = deg * (kPi / 180.0f);
        const int x1 = cx + static_cast<int>(std::lround(std::sin(rad) * (rOuter - 3)));
        const int y1 = cy - static_cast<int>(std::lround(std::cos(rad) * (rOuter - 3)));
        const int x2 = cx + static_cast<int>(std::lround(std::sin(rad) * rOuter));
        const int y2 = cy - static_cast<int>(std::lround(std::cos(rad) * rOuter));
        g_display.drawLine(x1, y1, x2, y2, SSD1306_WHITE);
    }

    // +-8 deg center deadzone boundary markers
    const int dzTicks[] = {-8, +8};
    for (int deg : dzTicks) {
        const float rad = deg * (kPi / 180.0f);
        const int x1 = cx + static_cast<int>(std::lround(std::sin(rad) * (rOuter - 6)));
        const int y1 = cy - static_cast<int>(std::lround(std::cos(rad) * (rOuter - 6)));
        const int x2 = cx + static_cast<int>(std::lround(std::sin(rad) * rOuter));
        const int y2 = cy - static_cast<int>(std::lround(std::cos(rad) * rOuter));
        g_display.drawLine(x1, y1, x2, y2, SSD1306_WHITE);
    }

    g_display.setTextSize(1);
    g_display.setCursor(18, 41);
    g_display.print("L");
    g_display.setCursor(104, 41);
    g_display.print("R");
    g_display.fillCircle(cx, cy, 2, SSD1306_WHITE);
}

void drawReadyScreen(bool smoothMode) {
    if (!g_oledReady) return;
    g_display.clearDisplay();
    g_display.setTextColor(SSD1306_WHITE);
    g_display.setTextSize(1);
    g_display.setCursor(4, 0);
    g_display.printf("RADAR READY   [%s]", smoothMode ? "SMT" : "RAW");
    drawRadarDialBase(64, 48, 34, 18);
    g_display.setCursor(4, 55);
    g_display.print("Drag sliders / Btn1-4");
    g_display.display();
}

void drawRadarResult(const DirectionResult& r, float angleDeg, bool smoothMode) {
    if (!g_oledReady) return;
    g_display.clearDisplay();
    g_display.setTextColor(SSD1306_WHITE);

    // Top status strip: direction, angle, mode, confidence %
    const int confPct = static_cast<int>(std::max(0.0f, std::min(1.0f, r.confidence)) * 100.0f + 0.5f);
    g_display.setTextSize(1);
    g_display.setCursor(0, 0);
    g_display.printf("%-6s %+3.0fd %s %3d%%", dirShort(r.direction), angleDeg,
                     smoothMode ? "SMT" : "RAW", confPct);

    // 180-deg radar semicircle
    constexpr int cx = 64;
    constexpr int cy = 48;
    constexpr int rOuter = 34;
    drawRadarDialBase(cx, cy, rOuter, 18);

    // Radar beam / needle
    const float clampedDeg = std::max(-85.0f, std::min(85.0f, angleDeg));
    const float rad = clampedDeg * (kPi / 180.0f);
    const bool locked = (r.direction == Direction::Left ||
                         r.direction == Direction::Center ||
                         r.direction == Direction::Right);

    if (locked) {
        const int tipX = cx + static_cast<int>(std::lround(std::sin(rad) * (rOuter - 3)));
        const int tipY = cy - static_cast<int>(std::lround(std::cos(rad) * (rOuter - 3)));
        const int px = static_cast<int>(std::lround(std::cos(rad) * 2.0f));
        const int py = static_cast<int>(std::lround(std::sin(rad) * 2.0f));
        g_display.fillTriangle(cx - px, cy - py, cx + px, cy + py, tipX, tipY, SSD1306_WHITE);
        g_display.fillCircle(tipX, tipY, 2, SSD1306_WHITE);
    } else if (r.direction == Direction::Unknown) {
        // Dashed ghost ray shows rejected estimate under heavy noise
        for (int radStep = 6; radStep <= rOuter - 4; radStep += 4) {
            const int gx = cx + static_cast<int>(std::lround(std::sin(rad) * radStep));
            const int gy = cy - static_cast<int>(std::lround(std::cos(rad) * radStep));
            g_display.drawPixel(gx, gy, SSD1306_WHITE);
        }
        g_display.setCursor(0, 22);
        g_display.print("LOW");
        g_display.setCursor(0, 31);
        g_display.print("CNF");
    }

    // Bottom confidence bar with 30% safety cutoff tick
    g_display.drawRect(0, 53, 128, 10, SSD1306_WHITE);
    const int fillW = static_cast<int>(std::max(0.0f, std::min(1.0f, r.confidence)) * 124.0f);
    if (fillW > 0) g_display.fillRect(2, 55, fillW, 6, SSD1306_WHITE);
    g_display.drawFastVLine(2 + 37, 51, 13, SSD1306_WHITE);

    g_display.display();
}

void runScenario(const char* sourceTag, int tdoaSamples, float farEarDb,
                 float noiseAmp, bool alwaysBeep) {
    g_curTdoa = tdoaSamples;
    g_curFarDb = farEarDb;
    g_curNoise = noiseAmp;
    g_hasRunOnce = true;

    makeStereo(tdoaSamples, farEarDb, noiseAmp, g_left, g_right);

    const uint32_t t0 = micros();
    const DirectionResult raw = g_engine.process(g_left, g_right, 48000);
    const bool smoothMode = (digitalRead(kSwSmooth) == LOW);
    const DirectionResult out = smoothMode ? g_smoother.update(raw, 48000) : raw;
    const uint32_t us = micros() - t0;

    const float angleDeg = estimateAngleDeg(out.delayMs);

    showDirectionLeds(out.direction);
    drawRadarResult(out, angleDeg, smoothMode);

    if (alwaysBeep || out.direction != g_lastDirection) {
        playAlertTone(out.direction);
    }
    g_lastDirection = out.direction;

    Serial.printf("[%s | %-11s] -> %-7s | ang %+5.1fd | dly %+6.2fs | noise %.2f | conf %.2f | %lu us\n",
                  smoothMode ? "SMT" : "RAW", sourceTag, toString(out.direction),
                  angleDeg, out.delaySamples, noiseAmp, out.confidence,
                  static_cast<unsigned long>(us));
}

} // namespace

void setup() {
    Serial.begin(115200);
    analogReadResolution(12);

    pinMode(kLedLeft, OUTPUT);
    pinMode(kLedCenter, OUTPUT);
    pinMode(kLedRight, OUTPUT);
    showDirectionLeds(Direction::Silent);

    pinMode(kBuzzerPin, OUTPUT);
    noTone(kBuzzerPin);

    pinMode(kBtnLeft, INPUT_PULLUP);
    pinMode(kBtnCenter, INPUT_PULLUP);
    pinMode(kBtnRight, INPUT_PULLUP);
    pinMode(kBtnNoise, INPUT_PULLUP);
    pinMode(kSwSmooth, INPUT_PULLUP);

    pinMode(kPotAngle, INPUT);
    pinMode(kPotNoise, INPUT);

    Wire.begin(kI2cSda, kI2cScl);
    g_oledReady = g_display.begin(SSD1306_SWITCHCAPVCC, 0x3C);

    makeSource(g_src, 2048 + 2 * kPad, 42);
    g_left.reserve(2048);
    g_right.reserve(2048);

    g_lastSliderTdoa = readSliderTdoa();
    g_lastSliderNoiseStep = readSliderNoiseStep();
    g_lastSmoothMode = (digitalRead(kSwSmooth) == LOW);

    drawReadyScreen(g_lastSmoothMode);
    Serial.println("\n=== 180-deg Sound Radar + Haptic Buzzer + Smoother Ready ===");
    Serial.println("Top-left switch = RAW (left) vs SMOOTH (right)");
    Serial.println("Top slider      = Angle (-27..+27 samples)");
    Serial.println("Bottom slider   = Noise (0.00..0.40)");
    Serial.println("Buttons 1-4     = Presets with buzzer alert");
}

void loop() {
    // 1. Detect RAW / SMOOTH slide switch toggle
    const bool smoothMode = (digitalRead(kSwSmooth) == LOW);
    if (smoothMode != g_lastSmoothMode) {
        g_lastSmoothMode = smoothMode;
        if (g_hasRunOnce) {
            runScenario("MODE TOGGLE", g_curTdoa, g_curFarDb, g_curNoise, false);
        } else {
            drawReadyScreen(smoothMode);
        }
    }

    // 2. Check the 4 preset pushbuttons
    const int pins[4] = {kBtnLeft, kBtnCenter, kBtnRight, kBtnNoise};
    for (int i = 0; i < 4; ++i) {
        if (digitalRead(pins[i]) == LOW) {
            const DemoPreset& p = kPresets[i];
            runScenario(p.label, p.tdoaSamples, p.farEarDb, p.noiseAmp, true);
            while (digitalRead(pins[i]) == LOW) delay(20);
            delay(100);
        }
    }

    // 3. Check the 2 live sliders
    const int tdoa = readSliderTdoa();
    const int noiseStep = readSliderNoiseStep();
    if (tdoa != g_lastSliderTdoa || noiseStep != g_lastSliderNoiseStep) {
        g_lastSliderTdoa = tdoa;
        g_lastSliderNoiseStep = noiseStep;

        const float noiseAmp = noiseStep * 0.02f;
        const float farEarDb = 9.4f * (std::abs(tdoa) / 27.0f);
        char tag[14];
        std::snprintf(tag, sizeof(tag), "SLIDE N%.2f", noiseAmp);
        runScenario(tag, tdoa, farEarDb, noiseAmp, false);
    }

    delay(40);
}