/*
 * TapePreamp — Slow AGC Preamp with PGA2311
 *
 * Automatic level control for cassette tape playback.
 * Corrects tape-to-tape volume differences over seconds/minutes
 * without affecting musical dynamics (0.5 dB per 2 s = 15 dB/min max).
 *
 * Hardware:
 *   - PGA2311 stereo volume IC (SPI: CS=D10, MOSI=D11, SCK=D13)
 *   - Peak detector on PGA2311 left output -> A0
 *   - KY-040 rotary encoder (A=D2, B=D3, button=D4)
 *   - I2C 16x2 LCD at address 0x27
 *
 * Signal path is fully analog through PGA2311.
 * Arduino only reads the output envelope and adjusts gain via SPI.
 */

#include <SPI.h>
#include <Wire.h>
#include <I2C_LCD.h>
#include <EEPROM.h>

// ── Pin Definitions ──────────────────────────────────────────

#define PGA_CS      10
#define ENC_A        2    // Must be interrupt-capable
#define ENC_B        3
#define ENC_BTN      4
#define PEAK_PIN    A0

// ── AGC Parameters ───────────────────────────────────────────

const int          TARGET_LEVEL     = 512;    // ADC target (~2.5 V)
const int          DEAD_BAND        = 50;     // No adjust within +/-50
const float        GAIN_STEP        = 0.5f;   // dB per adjustment
const unsigned long ADJUST_INTERVAL = 2000;   // ms between AGC steps
const float        MIN_GAIN         = -20.0f; // dB floor
const float        MAX_GAIN         = 20.0f;  // dB ceiling
const int          SILENCE_THRESH   = 20;     // Below this = silence
const int          SMOOTH_N         = 64;     // ADC reads per measurement
const unsigned long MANUAL_COOLDOWN = 30000;  // Pause AGC after encoder turn

// ── PGA2311 ──────────────────────────────────────────────────

#define PGA_UNITY  192  // Byte value for 0 dB gain

const SPISettings pgaSPI(1000000, MSBFIRST, SPI_MODE0);

uint8_t dBtoByte(float dB) {
    if (dB <= -95.5f) return 0;  // Mute
    int val = (int)(dB * 2.0f) + PGA_UNITY;
    return (uint8_t)constrain(val, 1, 255);
}

void pgaWrite(float dBL, float dBR) {
    SPI.beginTransaction(pgaSPI);
    digitalWrite(PGA_CS, LOW);
    SPI.transfer(dBtoByte(dBR));  // Right channel first (PGA2311 protocol)
    SPI.transfer(dBtoByte(dBL));  // Left channel second
    digitalWrite(PGA_CS, HIGH);
    SPI.endTransaction();
}

// ── LCD ──────────────────────────────────────────────────────

I2C_LCD lcd(0x27);

#define BAR_COLS  16
#define MAX_BAR   (BAR_COLS * 5)  // 80 sub-pixels

// Bar fill characters: 1/5 through 5/5 pixels
uint8_t bar1[8] = {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10};
uint8_t bar2[8] = {0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18};
uint8_t bar3[8] = {0x1C, 0x1C, 0x1C, 0x1C, 0x1C, 0x1C, 0x1C, 0x1C};
uint8_t bar4[8] = {0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E};
uint8_t bar5[8] = {0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F};

byte prevBar[BAR_COLS];  // Dirty-tracking for bar graph row

// ── EEPROM Layout ────────────────────────────────────────────

#define EE_MAGIC_ADDR  0
#define EE_GAIN_ADDR   1  // int16_t (2 bytes): gain * 2
#define EE_AGC_ADDR    3  // uint8_t: AGC enabled
#define EE_MAGIC       0xA5

// ── State ────────────────────────────────────────────────────

float          currentGain      = 0.0f;
bool           agcEnabled       = true;
bool           muted            = false;
float          premuteGain      = 0.0f;
int            currentLevel     = 0;

unsigned long  lastAdjustTime   = 0;
unsigned long  lastManualAdjust = 0;
unsigned long  lastLCDUpdate    = 0;
unsigned long  lastChangeTime   = 0;
bool           eepromDirty      = false;

// Encoder (ISR-shared)
volatile int8_t encDelta = 0;

// Button
bool           btnDown          = false;
unsigned long  btnDownTime      = 0;
bool           btnHandled       = false;

// ── Encoder ISR ──────────────────────────────────────────────
// Triggers on FALLING edge of ENC_A; reads ENC_B for direction.
// Gives one count per detent on typical KY-040 encoders.
// If your encoder gives two counts per click, change FALLING to
// RISING below, or halve the delta in the main loop.
// If direction is reversed, swap the ++ and --.

void encoderISR() {
    if (digitalRead(ENC_B))
        encDelta++;   // Clockwise  -> louder
    else
        encDelta--;   // Counter-CW -> quieter
}

// ── Peak Detector ────────────────────────────────────────────

int readLevel() {
    long sum = 0;
    for (int i = 0; i < SMOOTH_N; i++)
        sum += analogRead(PEAK_PIN);
    return (int)(sum / SMOOTH_N);
}

// ── EEPROM ───────────────────────────────────────────────────

void eepromSave() {
    int16_t g = (int16_t)(currentGain * 2.0f);
    EEPROM.update(EE_MAGIC_ADDR, EE_MAGIC);
    EEPROM.put(EE_GAIN_ADDR, g);
    EEPROM.update(EE_AGC_ADDR, agcEnabled ? 1 : 0);
    eepromDirty = false;
}

void eepromLoad() {
    if (EEPROM.read(EE_MAGIC_ADDR) == EE_MAGIC) {
        int16_t g;
        EEPROM.get(EE_GAIN_ADDR, g);
        currentGain = constrain(g / 2.0f, MIN_GAIN, MAX_GAIN);
        agcEnabled  = EEPROM.read(EE_AGC_ADDR) != 0;
    } else {
        currentGain = 0.0f;
        agcEnabled  = true;
        eepromSave();
    }
}

// ── Gain Application ─────────────────────────────────────────

void applyGain() {
    if (muted)
        pgaWrite(-95.5f, -95.5f);
    else
        pgaWrite(currentGain, currentGain);
}

// ── LCD Drawing ──────────────────────────────────────────────

void lcdStatus() {
    lcd.setCursor(0, 0);

    if (muted) {
        lcd.print(F("  ** MUTED **   "));
        return;
    }

    // Build 16-char status line:
    //   "AGC+6.5dB   AUTO"  or  "MAN-20.0dB      "
    char line[17];
    memset(line, ' ', 16);
    line[16] = '\0';

    // Mode prefix (3 chars at position 0)
    const char* mode = agcEnabled ? "AGC" : "MAN";
    memcpy(line, mode, 3);

    // Gain with explicit sign (variable length: 4-5 chars)
    char gainBuf[7];
    gainBuf[0] = (currentGain >= 0) ? '+' : '-';
    float absGain = (currentGain >= 0) ? currentGain : -currentGain;
    dtostrf(absGain, 0, 1, gainBuf + 1);
    int gainLen = strlen(gainBuf);
    memcpy(line + 3, gainBuf, gainLen);

    // "dB" suffix
    int p = 3 + gainLen;
    line[p]     = 'd';
    line[p + 1] = 'B';

    // Right-aligned mode indicator (4 chars ending at position 15)
    if (agcEnabled) {
        if ((millis() - lastManualAdjust) < MANUAL_COOLDOWN)
            memcpy(line + 12, "HOLD", 4);
        else
            memcpy(line + 12, "AUTO", 4);
    }

    lcd.print(line);
}

void lcdBar(int level) {
    int barVal = map(constrain(level, 0, 1023), 0, 1023, 0, MAX_BAR);
    int full   = barVal / 5;
    int frac   = barVal % 5;

    byte desired[BAR_COLS];
    for (int c = 0; c < BAR_COLS; c++) {
        if (c < full)
            desired[c] = 4;             // Full block (char 4)
        else if (c == full && frac > 0)
            desired[c] = frac - 1;      // Partial (chars 0-3)
        else
            desired[c] = 0x20;          // Space
    }

    // Dirty-column update — only rewrite changed characters
    for (int c = 0; c < BAR_COLS; c++) {
        if (desired[c] != prevBar[c]) {
            lcd.setCursor(c, 1);
            while (c < BAR_COLS && desired[c] != prevBar[c]) {
                if (desired[c] >= 0x20)
                    lcd.print((char)desired[c]);
                else
                    lcd.write(desired[c]);
                prevBar[c] = desired[c];
                c++;
            }
        }
    }
}

// ── Setup ────────────────────────────────────────────────────

void setup() {
    // Pins
    pinMode(PGA_CS, OUTPUT);
    digitalWrite(PGA_CS, HIGH);
    pinMode(ENC_A,   INPUT_PULLUP);
    pinMode(ENC_B,   INPUT_PULLUP);
    pinMode(ENC_BTN, INPUT_PULLUP);

    // SPI
    SPI.begin();

    // I2C + LCD
    Wire.begin();
    Wire.setClock(400000);
    lcd.begin(16, 2);
    lcd.backlight();
    lcd.createChar(0, bar1);
    lcd.createChar(1, bar2);
    lcd.createChar(2, bar3);
    lcd.createChar(3, bar4);
    lcd.createChar(4, bar5);

    // Splash screen
    lcd.setCursor(2, 0);
    lcd.print(F("Tape Preamp"));
    lcd.setCursor(4, 1);
    lcd.print(F("v1.0"));

    // Restore saved state from EEPROM
    eepromLoad();
    applyGain();

    // Encoder interrupt — FALLING on A gives one count per detent
    attachInterrupt(digitalPinToInterrupt(ENC_A), encoderISR, FALLING);

    delay(1500);
    lcd.clear();
    memset(prevBar, 0xFE, sizeof(prevBar));

    lastAdjustTime = millis();
}

// ── Loop ─────────────────────────────────────────────────────

void loop() {
    unsigned long now = millis();

    // ─── Encoder rotation ────────────────────────────────────
    noInterrupts();
    int8_t delta = encDelta;
    encDelta = 0;
    interrupts();

    if (delta != 0) {
        currentGain = constrain(currentGain + delta * GAIN_STEP,
                                MIN_GAIN, MAX_GAIN);
        applyGain();
        lastManualAdjust = now;
        eepromDirty  = true;
        lastChangeTime = now;
    }

    // ─── Encoder button (short = mute, long = AGC toggle) ───
    bool pressed = !digitalRead(ENC_BTN);  // Active low

    if (pressed && !btnDown) {
        btnDown     = true;
        btnDownTime = now;
        btnHandled  = false;
    }

    if (pressed && btnDown && !btnHandled && (now - btnDownTime > 1000)) {
        // Long press: toggle AGC on/off
        agcEnabled     = !agcEnabled;
        eepromDirty    = true;
        lastChangeTime = now;
        btnHandled     = true;
    }

    if (!pressed && btnDown) {
        if (!btnHandled && (now - btnDownTime > 50)) {
            // Short press: toggle mute
            muted = !muted;
            if (muted) premuteGain = currentGain;
            applyGain();
        }
        btnDown = false;
    }

    // ─── Read peak level ─────────────────────────────────────
    currentLevel = readLevel();

    // ─── Slow AGC ────────────────────────────────────────────
    if (agcEnabled && !muted && (now - lastAdjustTime >= ADJUST_INTERVAL)) {
        lastAdjustTime = now;

        // Respect manual cooldown
        if ((now - lastManualAdjust) >= MANUAL_COOLDOWN) {
            // Hold gain during silence (don't boost into noise)
            if (currentLevel >= SILENCE_THRESH) {
                if (currentLevel > TARGET_LEVEL + DEAD_BAND) {
                    // Too loud — reduce gain one step
                    currentGain = max(currentGain - GAIN_STEP, MIN_GAIN);
                    applyGain();
                    eepromDirty    = true;
                    lastChangeTime = now;
                } else if (currentLevel < TARGET_LEVEL - DEAD_BAND) {
                    // Too quiet — increase gain one step
                    currentGain = min(currentGain + GAIN_STEP, MAX_GAIN);
                    applyGain();
                    eepromDirty    = true;
                    lastChangeTime = now;
                }
            }
        }
    }

    // ─── LCD update (~10 Hz) ─────────────────────────────────
    if (now - lastLCDUpdate >= 100) {
        lastLCDUpdate = now;
        lcdStatus();
        lcdBar(currentLevel);
    }

    // ─── EEPROM save (5 s after last change, avoids wear) ───
    if (eepromDirty && (now - lastChangeTime >= 5000)) {
        eepromSave();
    }
}
