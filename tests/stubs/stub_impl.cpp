// Implementasi stub supaya firmware bisa di-link dan dijalankan sebentar di PC.
#include <Arduino.h>
FakeSerial Serial, Serial1, Serial2, Serial3, SerialUSB;
void pinMode(uint8_t, uint8_t) {}
void digitalWrite(uint8_t, uint8_t) {}
int digitalRead(uint8_t) { return 0; }
void analogWrite(uint8_t, int) {}
void attachInterrupt(uint32_t, void (*)(void), int) {}
void noInterrupts() {}
void interrupts() {}
static uint32_t g_t = 0;
uint32_t millis() { return g_t / 1000; }
uint32_t micros() { return g_t += 50; }
void delayMicroseconds(unsigned int) {}
void delay(unsigned long) {}
