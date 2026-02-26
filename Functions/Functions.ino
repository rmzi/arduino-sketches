#include <Wire.h>
#include <I2C_LCD.h>

I2C_LCD lcd(0x27);

// Bar fill characters: 1/5 through 5/5 pixels (left-to-right horizontal)
uint8_t bar1[8] = {0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10, 0x10};
uint8_t bar2[8] = {0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18, 0x18};
uint8_t bar3[8] = {0x1C, 0x1C, 0x1C, 0x1C, 0x1C, 0x1C, 0x1C, 0x1C};
uint8_t bar4[8] = {0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E, 0x1E};
uint8_t bar5[8] = {0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F, 0x1F};
// Peak marker: thin vertical line
uint8_t peakCh[8] = {0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04, 0x04};

// Protocol constants
#define SYNC_BYTE    0xFF
#define MAX_LEVEL    60   // 12 columns * 5 sub-pixels
#define BAR_COLS     12
#define BAUD_RATE    115200
#define TIMEOUT_MS   2000
#define PEAK_HOLD_MS 700
#define PEAK_DECAY   1
#define DECAY_INTERVAL_MS 30

// State
int levelL = 0, levelR = 0;
int peakL = 0, peakR = 0;
unsigned long peakTimeL = 0, peakTimeR = 0;
unsigned long lastDecayTime = 0;
unsigned long lastDataTime = 0;
bool waiting = true;
byte drawRow = 0;
byte bpm = 0;

// Display buffer for dirty-column tracking
byte prevDisplay[2][16];

void showWaiting() {
    lcd.clear();
    lcd.setCursor(3, 0);
    lcd.print(F("VU+BPM"));
    lcd.setCursor(2, 1);
    lcd.print(F("Waiting..."));
}

void drawBar(int row, int level, int peakPos) {
    int fullCols = level / 5;
    int remainder = level % 5;
    int peakCol = (peakPos > 0) ? (peakPos - 1) / 5 : -1;

    byte desired[16];
    desired[0] = (row == 0) ? 'L' : 'R';

    for (int col = 0; col < BAR_COLS; col++) {
        byte ch;
        if (col < fullCols) {
            ch = 4;
        } else if (col == fullCols && remainder > 0) {
            if (col == peakCol && peakPos > level) {
                ch = 5;
            } else {
                ch = remainder - 1;
            }
        } else {
            if (col == peakCol) {
                ch = 5;
            } else {
                ch = 0x20;
            }
        }
        desired[col + 1] = ch;
    }

    // Only update cols 0-12 (label + 12 bar columns)
    for (int c = 0; c < BAR_COLS + 1; c++) {
        if (desired[c] != prevDisplay[row][c]) {
            lcd.setCursor(c, row);
            while (c < BAR_COLS + 1 && desired[c] != prevDisplay[row][c]) {
                if (desired[c] >= 0x20) {
                    lcd.print((char)desired[c]);
                } else {
                    lcd.write(desired[c]);
                }
                prevDisplay[row][c] = desired[c];
                c++;
            }
        }
    }
}

void drawBPM() {
    // 3-digit right-aligned BPM at cols 13-15, row 1
    char buf[4];
    if (bpm == 0) {
        buf[0] = ' ';
        buf[1] = ' ';
        buf[2] = '-';
    } else {
        buf[0] = (bpm >= 100) ? ('0' + bpm / 100) : ' ';
        buf[1] = (bpm >= 10)  ? ('0' + (bpm / 10) % 10) : ' ';
        buf[2] = '0' + bpm % 10;
    }
    buf[3] = '\0';

    bool dirty = false;
    for (int i = 0; i < 3; i++) {
        if ((byte)buf[i] != prevDisplay[1][13 + i]) {
            dirty = true;
            break;
        }
    }
    if (dirty) {
        lcd.setCursor(13, 1);
        lcd.print(buf);
        for (int i = 0; i < 3; i++) {
            prevDisplay[1][13 + i] = (byte)buf[i];
        }
    }
}

void updatePeaks() {
    unsigned long now = millis();

    if (levelL >= peakL) {
        peakL = levelL;
        peakTimeL = now;
    } else if (now - peakTimeL > PEAK_HOLD_MS) {
        if (now - lastDecayTime >= DECAY_INTERVAL_MS) {
            peakL = max(0, peakL - PEAK_DECAY);
        }
    }

    if (levelR >= peakR) {
        peakR = levelR;
        peakTimeR = now;
    } else if (now - peakTimeR > PEAK_HOLD_MS) {
        if (now - lastDecayTime >= DECAY_INTERVAL_MS) {
            peakR = max(0, peakR - PEAK_DECAY);
        }
    }

    if (now - lastDecayTime >= DECAY_INTERVAL_MS) {
        lastDecayTime = now;
    }
}

void invalidateDisplay() {
    memset(prevDisplay, 0xFE, sizeof(prevDisplay));
}

void setup() {
    Serial.begin(BAUD_RATE);
    Wire.begin();
    Wire.setClock(400000);
    lcd.begin(16, 2);
    lcd.backlight();

    lcd.createChar(0, bar1);
    lcd.createChar(1, bar2);
    lcd.createChar(2, bar3);
    lcd.createChar(3, bar4);
    lcd.createChar(4, bar5);
    lcd.createChar(5, peakCh);

    invalidateDisplay();
    showWaiting();
    lastDataTime = millis();
    lastDecayTime = millis();
}

void loop() {
    while (Serial.available() >= 4) {
        if (Serial.read() == SYNC_BYTE) {
            int l = Serial.read();
            int r = Serial.read();
            int b = Serial.read();
            if (l >= 0 && l <= MAX_LEVEL && r >= 0 && r <= MAX_LEVEL && b >= 0 && b <= 254) {
                levelL = l;
                levelR = r;
                bpm = b;
                lastDataTime = millis();
                if (waiting) {
                    waiting = false;
                    lcd.clear();
                    invalidateDisplay();
                    // Write static "BPM" label at top-right
                    lcd.setCursor(13, 0);
                    lcd.print(F("BPM"));
                    prevDisplay[0][13] = 'B';
                    prevDisplay[0][14] = 'P';
                    prevDisplay[0][15] = 'M';
                }
            }
        }
    }

    if (!waiting && (millis() - lastDataTime > TIMEOUT_MS)) {
        waiting = true;
        levelL = 0;
        levelR = 0;
        peakL = 0;
        peakR = 0;
        bpm = 0;
        invalidateDisplay();
        showWaiting();
        return;
    }

    if (!waiting) {
        updatePeaks();
        if (drawRow == 0) {
            drawBar(0, levelL, peakL);
        } else {
            drawBar(1, levelR, peakR);
        }
        drawRow ^= 1;
        drawBPM();
    }
}
