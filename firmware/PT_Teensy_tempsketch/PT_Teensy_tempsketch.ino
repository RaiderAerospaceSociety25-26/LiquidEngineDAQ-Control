#include <SPI.h>
const int CS_PIN = 10, PDWN_PIN = 23;

uint8_t readReg(uint8_t r, uint32_t hz) {
  SPI.beginTransaction(SPISettings(hz, MSBFIRST, SPI_MODE1));
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(0x10 | r);
  SPI.transfer(0x00);
  delayMicroseconds(10);
  uint8_t v = SPI.transfer(0xFF);
  delayMicroseconds(2);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
  return v;
}

void resetADC() {
  SPI.beginTransaction(SPISettings(100000, MSBFIRST, SPI_MODE1));
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(0xFE);                    // RESET command
  delayMicroseconds(10);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
  delay(100);
}

void setup() {
  Serial.begin(9600);
  *(portControlRegister(13)) = IOMUXC_PAD_DSE(3) | IOMUXC_PAD_SPEED(1);  // SCLK
  *(portControlRegister(11)) = IOMUXC_PAD_DSE(3) | IOMUXC_PAD_SPEED(1);  // DIN
  pinMode(CS_PIN, OUTPUT);   digitalWrite(CS_PIN, HIGH);
  pinMode(PDWN_PIN, OUTPUT); digitalWrite(PDWN_PIN, HIGH);
  SPI.begin();
  delay(1000);
}

void writeReg(uint8_t r, uint8_t val, uint32_t hz) {
  SPI.beginTransaction(SPISettings(hz, MSBFIRST, SPI_MODE1));
  digitalWrite(CS_PIN, LOW);
  SPI.transfer(0x50 | r);
  SPI.transfer(0x00);
  SPI.transfer(val);
  delayMicroseconds(10);
  digitalWrite(CS_PIN, HIGH);
  SPI.endTransaction();
}

void loop() {
  const uint32_t speeds[3] = {100000, 500000, 1900000};
  for (int s = 0; s < 3; s++) {
    resetADC();
    int good = 0;
    for (int n = 0; n < 1000; n++) {
      uint8_t want = 0x0F | ((n % 8) << 4);      // the 8 channel settings
      writeReg(0x01, want, speeds[s]);           // 0x01 = MUX register
      if (readReg(0x01, speeds[s]) == want) good++;
    }
    Serial.printf("%lu Hz: %d/1000 writes correct\n", (unsigned long)speeds[s], good);
  }
  delay(2000);
}