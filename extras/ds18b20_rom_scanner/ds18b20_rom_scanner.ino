#include <Arduino.h>

static const uint8_t PIN_OW = D2; // GPIO4 on ESP8266 NodeMCU (4.7k pull-up to 3.3V)

static bool owReset(void) {
    pinMode(PIN_OW, INPUT);
    if (digitalRead(PIN_OW) == LOW) return false;

    pinMode(PIN_OW, OUTPUT);
    digitalWrite(PIN_OW, LOW);
    delayMicroseconds(480);

    noInterrupts();
    pinMode(PIN_OW, INPUT);
    delayMicroseconds(70);
    bool present = (digitalRead(PIN_OW) == LOW);
    interrupts();

    delayMicroseconds(410);
    return present;
}

static void owWriteBit(uint8_t bit) {
    noInterrupts();
    pinMode(PIN_OW, OUTPUT);
    digitalWrite(PIN_OW, LOW);
    if (bit) {
        delayMicroseconds(5);
        pinMode(PIN_OW, INPUT);
        interrupts();
        delayMicroseconds(60);
    } else {
        delayMicroseconds(55);
        pinMode(PIN_OW, INPUT);
        interrupts();
        delayMicroseconds(10);
    }
}

static uint8_t owReadBit(void) {
    noInterrupts();
    pinMode(PIN_OW, OUTPUT);
    digitalWrite(PIN_OW, LOW);
    delayMicroseconds(4);
    pinMode(PIN_OW, INPUT);
    delayMicroseconds(10);
    uint8_t bit = (digitalRead(PIN_OW) == HIGH) ? 1U : 0U;
    interrupts();
    delayMicroseconds(55);
    return bit;
}

static void owWriteByte(uint8_t v) {
    for (uint8_t i = 0; i < 8U; i++) {
        owWriteBit(v & 1U);
        v >>= 1;
    }
}

static uint8_t owCrc8(const uint8_t *d, uint8_t len) {
    uint8_t crc = 0x00U;
    for (uint8_t i = 0; i < len; i++) {
        uint8_t in = d[i];
        for (uint8_t b = 0; b < 8U; b++) {
            uint8_t mix = (crc ^ in) & 0x01U;
            crc >>= 1;
            if (mix) crc ^= 0x8CU;
            in >>= 1;
        }
    }
    return crc;
}

struct OwSearch {
    uint8_t rom[8];
    uint8_t lastDiscrepancy;
    bool    lastDevice;
};

static bool owSearchNext(OwSearch &s) {
    if (s.lastDevice || !owReset()) return false;
    owWriteByte(0xF0U); // Search ROM

    uint8_t lastZero = 0;
    for (uint8_t bitIdx = 1U; bitIdx <= 64U; bitIdx++) {
        uint8_t idBit  = owReadBit();
        uint8_t cmpBit = owReadBit();
        if (idBit && cmpBit) return false;

        uint8_t byteI = (bitIdx - 1U) >> 3;
        uint8_t mask  = (uint8_t)(1U << ((bitIdx - 1U) & 7U));
        uint8_t dir;
        if (idBit != cmpBit) {
            dir = idBit;
        } else if (bitIdx < s.lastDiscrepancy) {
            dir = (s.rom[byteI] & mask) ? 1U : 0U;
        } else {
            dir = (bitIdx == s.lastDiscrepancy) ? 1U : 0U;
        }

        if (idBit == 0U && cmpBit == 0U && dir == 0U) lastZero = bitIdx;
        if (dir) s.rom[byteI] |= mask;
        else s.rom[byteI] &= (uint8_t)~mask;
        owWriteBit(dir);
    }

    s.lastDiscrepancy = lastZero;
    if (lastZero == 0U) s.lastDevice = true;
    return owCrc8(s.rom, 7U) == s.rom[7];
}

static void scanSensors(void) {
    Serial.println(F("\n--- Scanning 1-Wire Bus (D2 / GPIO4) ---"));
    OwSearch srch = {{0}, 0, false};
    uint8_t count = 0;

    while (owSearchNext(srch)) {
        if (srch.rom[0] != 0x28U) continue;
        count++;
        Serial.printf("DS18B20 #%u  ROM: ", count);
        for (uint8_t i = 0; i < 8U; i++) Serial.printf("%02X", srch.rom[i]);
        Serial.print(F("  ->  leonardo/config.h: { "));
        for (uint8_t i = 0; i < 8U; i++) {
            Serial.printf("0x%02X%s", srch.rom[i], (i < 7U) ? ", " : " }\n");
        }
    }

    if (count == 0U) {
        Serial.println(F("No DS18B20 sensors detected. Check D2 wiring and 4.7k pull-up."));
    }
}

void setup(void) {
    Serial.begin(115200);
    delay(300);
    scanSensors();
}

void loop(void) {
    delay(5000);
    scanSensors();
}
