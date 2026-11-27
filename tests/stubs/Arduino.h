// Stub Arduino.h HANYA untuk cek kompilasi firmware di PC (bukan untuk di-upload).
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include <stdlib.h>
#include <math.h>

#define HIGH 1
#define LOW 0
#define INPUT 0
#define OUTPUT 1
#define INPUT_PULLUP 2
#define CHANGE 1

typedef uint8_t byte;

void pinMode(uint8_t, uint8_t);
void digitalWrite(uint8_t, uint8_t);
int digitalRead(uint8_t);
void analogWrite(uint8_t, int);
void attachInterrupt(uint32_t, void (*)(void), int);
void noInterrupts();
void interrupts();
#define digitalPinToInterrupt(p) (p)
uint32_t millis();
uint32_t micros();
void delayMicroseconds(unsigned int);
void delay(unsigned long);

class Stream {
 public:
  virtual ~Stream() {}
  virtual int available() = 0;
  virtual int read() = 0;
  virtual size_t write(uint8_t) = 0;
  virtual size_t write(const uint8_t* b, size_t n) { for (size_t i = 0; i < n; i++) write(b[i]); return n; }
  virtual void flush() {}
};

class FakeSerial : public Stream {
 public:
  void begin(unsigned long) {}
  int available() { return 0; }
  int read() { return -1; }
  size_t write(uint8_t) { return 1; }
  using Stream::write;
  operator bool() { return true; }
};

extern FakeSerial Serial, Serial1, Serial2, Serial3, SerialUSB;
