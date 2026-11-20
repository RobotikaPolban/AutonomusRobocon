// Smoke test: jalankan setup() + loop() ribuan kali dengan stub, pastikan tidak crash.
#include <Arduino.h>
void setup(); void loop();
int main(){ setup(); for(int i=0;i<20000;i++) loop(); return 0; }
