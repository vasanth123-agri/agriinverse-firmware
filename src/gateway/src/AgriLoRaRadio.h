#pragma once
/*
  AgriInverse AgriLoRaRadio.h  (RadioHeadCompat v2)  —  POLLING SX1276/77/78 driver (no interrupts)

  WHY THIS VERSION
  ----------------
  v1 wrapped RadioHead RH_RF95, which reads the radio over SPI *inside the DIO0
  interrupt*. On the ESP32 gateway that interrupt runs on core 1 while loraTask
  talks to the same radio on core 0 and WiFi/TLS/LTE work runs on core 1. The
  SPI bus lock is a FreeRTOS mutex, which must not be taken in an interrupt,
  and the ISR's SPI code is not in IRAM -> panic -> "Rebooting...".

  This version keeps the SAME public API, but:
    * never attaches an interrupt; DIO0 is not used at all,
    * polls RegIrqFlags from the calling task (like Arduino-LoRa / LoRa.h),
    * does every SPI access inside SPI.beginTransaction(), from one task only.

  ON-AIR COMPATIBILITY
  --------------------
  RadioHead RH_RF95 puts a 4-byte header in front of the data:
        [to=0xFF][from=0xFF][id=0x00][flags=0x00][dest][src][JSON]
  Valve nodes still use RadioHead, so packets to them are sent WITH this
  header (default). Addresses registered with addRawAddress() (motor node
  0xD2, motor OTA 0xD1 — Arduino-LoRa firmware) are sent WITHOUT it.
  On receive the header is stripped automatically when present (first byte
  0xFF), so frames from both kinds of node are understood.

  Radio settings match RH_RF95/Arduino-LoRa: explicit header, CRC on,
  AGC auto, PA_BOOST, sync word register 0x39.
*/
#include <Arduino.h>
#include <SPI.h>

#ifndef PA_OUTPUT_RFO_PIN
#define PA_OUTPUT_RFO_PIN       0
#endif
#ifndef PA_OUTPUT_PA_BOOST_PIN
#define PA_OUTPUT_PA_BOOST_PIN  1
#endif

class RadioHeadCompat {
public:
  // dio0Pin is accepted for source compatibility but not used (no interrupts).
  RadioHeadCompat(int csPin, int dio0Pin) : _cs(csPin), _dio0(dio0Pin) {}

  void setPins(int cs, int rst, int dio0) { _cs = cs; _rst = rst; _dio0 = dio0; }

  // Addresses that run Arduino-LoRa (no RadioHead header). Up to 4.
  void addRawAddress(uint8_t addr) {
    for (uint8_t i = 0; i < _rawCount; i++) if (_raw[i] == addr) return;
    if (_rawCount < sizeof(_raw)) _raw[_rawCount++] = addr;
  }

  bool begin(long frequencyHz) {
    _freq = frequencyHz;
    pinMode(_cs, OUTPUT);
    digitalWrite(_cs, HIGH);
    if (_rst >= 0) {
      pinMode(_rst, OUTPUT);
      digitalWrite(_rst, LOW);  delay(10);
      digitalWrite(_rst, HIGH); delay(10);
    }
    SPI.begin();
    if (readReg(REG_VERSION) != 0x12) return false;      // not an SX127x

    writeReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_SLEEP);  // LoRa mode needs sleep first
    delay(10);
    uint64_t frf = ((uint64_t)frequencyHz << 19) / 32000000ULL;
    writeReg(REG_FRF_MSB, (uint8_t)(frf >> 16));
    writeReg(REG_FRF_MID, (uint8_t)(frf >> 8));
    writeReg(REG_FRF_LSB, (uint8_t)(frf));
    writeReg(REG_FIFO_TX_BASE, 0x00);
    writeReg(REG_FIFO_RX_BASE, 0x00);
    writeReg(REG_LNA, readReg(REG_LNA) | 0x03);           // LNA boost HF
    writeReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_STDBY);

    applyModem();
    applyPreamble();
    writeReg(REG_SYNC_WORD, _syncWord);
    applyTxPower();
    writeReg(REG_IRQ_FLAGS, 0xFF);
    receive();
    _ok = true;
    return true;
  }

  void end()     { writeReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_SLEEP); _ok = false; }
  void idle()    { writeReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_STDBY); }
  void receive() { writeReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_RX_CONTINUOUS); }

  // Returns the size of a received frame ([dest][src][JSON]) or 0.
  int parsePacket() {
    if (!_ok) return 0;
    uint8_t irq = readReg(REG_IRQ_FLAGS);
    if (!(irq & IRQ_RX_DONE)) return 0;
    writeReg(REG_IRQ_FLAGS, 0xFF);
    if (irq & IRQ_CRC_ERROR) { _crcErrors++; return 0; }

    uint8_t len = readReg(REG_RX_NB_BYTES);
    writeReg(REG_FIFO_ADDR_PTR, readReg(REG_FIFO_RX_CURRENT));
    readBurst(REG_FIFO, _rx, len);

    int8_t snrRaw = (int8_t)readReg(REG_PKT_SNR);
    _lastSnr  = snrRaw * 0.25f;
    _lastRssi = (int)readReg(REG_PKT_RSSI) - (_freq < 525000000L ? 164 : 157);
    if (_lastSnr < 0) _lastRssi += (int)_lastSnr;

    // Strip a RadioHead header: [to][from][id][flags]. A raw Arduino-LoRa frame
    // starts with our application dest byte, which is never 0xFF.
    uint8_t off = 0;
    if (len >= RH_HDR_LEN + 2 && _rx[0] == 0xFF) off = RH_HDR_LEN;
    if (len < off + 2) return 0;
    _rxPos = off; _rxLen = len;
    return (int)(len - off);
  }

  int   available() const { return (int)_rxLen - (int)_rxPos; }
  int   read()            { return (_rxPos < _rxLen) ? _rx[_rxPos++] : -1; }
  size_t readBytes(uint8_t* dst, size_t n) {
    if (n > (size_t)available()) n = (size_t)available();
    memcpy(dst, _rx + _rxPos, n); _rxPos += n; return n;
  }
  int   packetRssi() const { return _lastRssi; }
  float packetSnr()  const { return _lastSnr; }
  int   rssi()             { return (int)readReg(REG_RSSI) - (_freq < 525000000L ? 164 : 157); }
  uint32_t crcErrors() const { return _crcErrors; }

  // Channel activity detection, polled (≈2 ms at SF7, ≈8 ms at SF9, BW125). Leaves the radio in RX.
  // A packet already being received counts as "busy" and is not disturbed.
  bool isChannelActive() {
    if (!_ok) return false;
    uint8_t modem = readReg(REG_MODEM_STAT);
    if (modem & 0x06) return true;                       // preamble synced / RX ongoing
    if (readReg(REG_IRQ_FLAGS) & IRQ_RX_DONE) return true;   // unread packet waiting
    idle();
    writeReg(REG_IRQ_FLAGS, IRQ_CAD_DONE | IRQ_CAD_DETECTED);
    writeReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_CAD);
    uint32_t t0 = millis();
    uint8_t irq = 0;
    while (!((irq = readReg(REG_IRQ_FLAGS)) & IRQ_CAD_DONE)) {
      if (millis() - t0 > 50) break;
      delayMicroseconds(200);
    }
    writeReg(REG_IRQ_FLAGS, IRQ_CAD_DONE | IRQ_CAD_DETECTED);
    receive();
    return (irq & IRQ_CAD_DETECTED) != 0;
  }

  void   beginPacket() { _txLen = 0; }
  size_t write(uint8_t b) { if (_txLen >= MAX_APP_LEN) return 0; _tx[_txLen++] = b; return 1; }
  size_t write(const uint8_t* p, size_t n) {
    size_t room = MAX_APP_LEN - _txLen; if (n > room) n = room;
    memcpy(_tx + _txLen, p, n); _txLen += n; return n;
  }

  // Sends and waits for TxDone by polling (yields with delay(1) — call from a task).
  // Returns 1 on success, 0 on failure. Radio is back in RX afterwards.
  int endPacket() {
    if (!_ok || _txLen < 2) { receive(); return 0; }
    bool rh = !isRaw(_tx[0]);
    uint8_t total = (uint8_t)(_txLen + (rh ? RH_HDR_LEN : 0));

    idle();
    writeReg(REG_IRQ_FLAGS, 0xFF);
    writeReg(REG_FIFO_ADDR_PTR, 0x00);
    if (rh) { const uint8_t h[RH_HDR_LEN] = {0xFF, 0xFF, 0x00, 0x00}; writeBurst(REG_FIFO, h, RH_HDR_LEN); }
    writeBurst(REG_FIFO, _tx, _txLen);
    writeReg(REG_PAYLOAD_LENGTH, total);
    writeReg(REG_OP_MODE, MODE_LONG_RANGE | MODE_TX);

    uint32_t t0 = millis();
    bool done = false;
    while (millis() - t0 < TX_TIMEOUT_MS) {
      if (readReg(REG_IRQ_FLAGS) & IRQ_TX_DONE) { done = true; break; }
      delay(1);
    }
    writeReg(REG_IRQ_FLAGS, 0xFF);
    receive();
    return done ? 1 : 0;
  }

  void setSpreadingFactor(int sf) { _sf = constrain(sf, 6, 12); if (_ok) applyModem(); }
  void setSignalBandwidth(long bw) {
    const long tbl[] = {7800, 10400, 15600, 20800, 31250, 41700, 62500, 125000, 250000};
    _bw = 9; _bwHz = 500000;
    for (uint8_t i = 0; i < 9; i++) if (bw <= tbl[i]) { _bw = i; _bwHz = tbl[i]; break; }
    if (_ok) applyModem();
  }
  void setCodingRate4(int d)       { _cr = constrain(d, 5, 8) - 4; if (_ok) applyModem(); }
  void setSyncWord(int sw)         { _syncWord = (uint8_t)sw; if (_ok) writeReg(REG_SYNC_WORD, _syncWord); }
  void setPreambleLength(uint16_t n) { _preamble = n; if (_ok) applyPreamble(); }
  void setTxPower(int p)           { _txPower = constrain(p, 2, 20); if (_ok) applyTxPower(); }
  void setTxPower(int p, int)      { setTxPower(p); }
  void enableCrc()                 { _crc = true;  if (_ok) applyModem(); }
  void disableCrc()                { _crc = false; if (_ok) applyModem(); }

private:
  // ---- SX127x registers ----
  enum : uint8_t {
    REG_FIFO = 0x00, REG_OP_MODE = 0x01, REG_FRF_MSB = 0x06, REG_FRF_MID = 0x07,
    REG_FRF_LSB = 0x08, REG_PA_CONFIG = 0x09, REG_OCP = 0x0B, REG_LNA = 0x0C,
    REG_FIFO_ADDR_PTR = 0x0D, REG_FIFO_TX_BASE = 0x0E, REG_FIFO_RX_BASE = 0x0F,
    REG_FIFO_RX_CURRENT = 0x10, REG_IRQ_FLAGS = 0x12, REG_RX_NB_BYTES = 0x13,
    REG_MODEM_STAT = 0x18, REG_PKT_SNR = 0x19, REG_PKT_RSSI = 0x1A, REG_RSSI = 0x1B,
    REG_MODEM_CONFIG_1 = 0x1D, REG_MODEM_CONFIG_2 = 0x1E, REG_PREAMBLE_MSB = 0x20,
    REG_PREAMBLE_LSB = 0x21, REG_PAYLOAD_LENGTH = 0x22, REG_MODEM_CONFIG_3 = 0x26,
    REG_SYNC_WORD = 0x39, REG_VERSION = 0x42, REG_PA_DAC = 0x4D
  };
  enum : uint8_t {
    MODE_LONG_RANGE = 0x80, MODE_SLEEP = 0x00, MODE_STDBY = 0x01, MODE_TX = 0x03,
    MODE_RX_CONTINUOUS = 0x05, MODE_CAD = 0x07
  };
  enum : uint8_t {
    IRQ_CAD_DETECTED = 0x01, IRQ_CAD_DONE = 0x04, IRQ_TX_DONE = 0x08,
    IRQ_VALID_HEADER = 0x10, IRQ_CRC_ERROR = 0x20, IRQ_RX_DONE = 0x40
  };
  static const uint8_t  RH_HDR_LEN    = 4;
  static const uint8_t  MAX_APP_LEN   = 251;   // 255 - RadioHead header
  static const uint32_t TX_TIMEOUT_MS = 4000;  // 255 B: ≈ 0.4 s @ SF7, ≈ 1.3 s @ SF9, ≈ 2.4 s @ SF10 (BW125)

  int _cs, _dio0, _rst = -1;
  bool _ok = false;
  long _freq = 433000000L;
  uint8_t _rx[256] = {};
  uint8_t _tx[256] = {};
  uint16_t _rxLen = 0, _rxPos = 0, _txLen = 0;
  int   _lastRssi = -120;
  float _lastSnr  = 0;
  uint32_t _crcErrors = 0;
  uint8_t _raw[4] = {};
  uint8_t _rawCount = 0;
  int  _sf = 7, _bw = 7, _cr = 1;
  long _bwHz = 125000;
  uint8_t  _syncWord = 0x12;
  uint16_t _preamble = 8;
  int  _txPower = 17;
  bool _crc = true;

  bool isRaw(uint8_t dest) const {
    for (uint8_t i = 0; i < _rawCount; i++) if (_raw[i] == dest) return true;
    return false;
  }

  SPISettings spiCfg() const { return SPISettings(8000000, MSBFIRST, SPI_MODE0); }

  uint8_t readReg(uint8_t reg) {
    SPI.beginTransaction(spiCfg());
    digitalWrite(_cs, LOW);
    SPI.transfer(reg & 0x7F);
    uint8_t v = SPI.transfer(0x00);
    digitalWrite(_cs, HIGH);
    SPI.endTransaction();
    return v;
  }
  void writeReg(uint8_t reg, uint8_t v) {
    SPI.beginTransaction(spiCfg());
    digitalWrite(_cs, LOW);
    SPI.transfer(reg | 0x80);
    SPI.transfer(v);
    digitalWrite(_cs, HIGH);
    SPI.endTransaction();
  }
  void readBurst(uint8_t reg, uint8_t* dst, uint8_t n) {
    SPI.beginTransaction(spiCfg());
    digitalWrite(_cs, LOW);
    SPI.transfer(reg & 0x7F);
    for (uint8_t i = 0; i < n; i++) dst[i] = SPI.transfer(0x00);
    digitalWrite(_cs, HIGH);
    SPI.endTransaction();
  }
  void writeBurst(uint8_t reg, const uint8_t* src, uint8_t n) {
    SPI.beginTransaction(spiCfg());
    digitalWrite(_cs, LOW);
    SPI.transfer(reg | 0x80);
    for (uint8_t i = 0; i < n; i++) SPI.transfer(src[i]);
    digitalWrite(_cs, HIGH);
    SPI.endTransaction();
  }

  void applyModem() {
    uint8_t mode = readReg(REG_OP_MODE);
    idle();
    writeReg(REG_MODEM_CONFIG_1, (uint8_t)((_bw << 4) | (_cr << 1)));          // explicit header
    writeReg(REG_MODEM_CONFIG_2, (uint8_t)((_sf << 4) | (_crc ? 0x04 : 0x00)));
    // Low-data-rate optimisation when a symbol is longer than 16 ms (not at SF7/BW125).
    long symUs = (1000000L * (1L << _sf)) / _bwHz;
    writeReg(REG_MODEM_CONFIG_3, (uint8_t)(0x04 | (symUs > 16000 ? 0x08 : 0x00))); // AGC auto
    writeReg(REG_OP_MODE, mode);
  }
  void applyPreamble() {
    writeReg(REG_PREAMBLE_MSB, (uint8_t)(_preamble >> 8));
    writeReg(REG_PREAMBLE_LSB, (uint8_t)(_preamble));
  }
  void applyTxPower() {
    int p = _txPower;
    if (p > 17) {                       // +20 dBm needs the high-power DAC
      writeReg(REG_PA_DAC, 0x87);
      writeReg(REG_OCP, 0x20 | 0x11);   // OCP on, 140 mA
      p -= 3;
    } else {
      writeReg(REG_PA_DAC, 0x84);
      writeReg(REG_OCP, 0x20 | 0x0B);   // OCP on, 100 mA
    }
    if (p < 2) p = 2;
    writeReg(REG_PA_CONFIG, (uint8_t)(0x80 | (p - 2)));                        // PA_BOOST
  }
};
