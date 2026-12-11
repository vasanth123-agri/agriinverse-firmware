#pragma once
/*
  Agri Inverse RadioHead compatibility layer.
  Uses RadioHead RH_RF95 as the SX1278 PHY driver while preserving the
  existing two-byte application header: [dest][src][JSON payload].

  IMPORTANT:
  - Uses RH_RF95 directly, NOT RHDatagram/RHRouter/RHMesh. Those managers
    add their own addressing headers and would change the existing packet.
  - RH_RF95 maxMessageLength is 251 bytes. Two application header bytes
    leave 249 bytes for JSON.
  - packetSnr() is currently returned as 0.0 because RH_RF95 does not expose
    packet SNR through its public API in the same way as Arduino-LoRa.
*/
#include <Arduino.h>
#include <SPI.h>
#include <RH_RF95.h>

// Arduino-LoRa constants used by the existing sketches (RH_RF95 always uses PA_BOOST here).
#ifndef PA_OUTPUT_RFO_PIN
#define PA_OUTPUT_RFO_PIN   0
#endif
#ifndef PA_OUTPUT_PA_BOOST_PIN
#define PA_OUTPUT_PA_BOOST_PIN 1
#endif

class RadioHeadCompat {
public:
  RadioHeadCompat(int csPin, int dio0Pin)
  : _rf95(csPin, dio0Pin), _cs(csPin), _dio0(dio0Pin) {}

  void setPins(int cs, int rst, int dio0) {
    _cs = cs; _rst = rst; _dio0 = dio0;
    pinMode(_rst, OUTPUT);
    digitalWrite(_rst, HIGH);
  }

  bool begin(long frequencyHz) {
    if (_rst >= 0) {
      pinMode(_rst, OUTPUT);
      digitalWrite(_rst, LOW); delay(10);
      digitalWrite(_rst, HIGH); delay(10);
    }
    if (!_rf95.init()) return false;
    if (!_rf95.setFrequency((float)frequencyHz / 1000000.0f)) return false;
    applyModem();
    _rf95.setPreambleLength(_preamble);
    writeRegister(RH_RF95_REG_39_SYNC_WORD, _syncWord);
    _rf95.setTxPower(_txPower, false); // PA_BOOST
    _rf95.setModeRx();
    return true;
  }

  void end() { _rf95.sleep(); }
  void idle() { _rf95.setModeIdle(); }
  void receive() { _rf95.setModeRx(); }

  int parsePacket() {
    if (!_rf95.available()) return 0;
    uint8_t n = sizeof(_rx);
    if (!_rf95.recv(_rx, &n)) return 0;
    _rxLen = n; _rxPos = 0;
    _lastRssi = _rf95.lastRssi();
    return (int)_rxLen;
  }

  int available() const { return (int)(_rxLen - _rxPos); }
  int read() { return (_rxPos < _rxLen) ? _rx[_rxPos++] : -1; }

  size_t readBytes(uint8_t *dst, size_t len) {
    size_t n = len;
    if (n > (size_t)available()) n = available();
    memcpy(dst, _rx + _rxPos, n);
    _rxPos += n;
    return n;
  }

  int packetRssi() const { return _lastRssi; }
  float packetSnr() const { return 0.0f; }
  int rssi() const { return _lastRssi; }
  bool isChannelActive() { return _rf95.isChannelActive(); }

  void beginPacket() { _txLen = 0; }
  size_t write(uint8_t b) {
    if (_txLen >= sizeof(_tx)) return 0;
    _tx[_txLen++] = b; return 1;
  }
  size_t write(const uint8_t *p, size_t n) {
    size_t room = sizeof(_tx) - _txLen;
    if (n > room) n = room;
    memcpy(_tx + _txLen, p, n); _txLen += n; return n;
  }
  int endPacket() {
    if (_txLen > _rf95.maxMessageLength()) { receive(); return 0; }
    bool ok = _rf95.send(_tx, (uint8_t)_txLen);
    receive();
    return ok ? 1 : 0;
  }

  void setSpreadingFactor(int sf) {
    _sf = constrain(sf, 6, 12); applyModem();
  }
  void setSignalBandwidth(long bw) {
    if (bw <= 7.8E3) _bw = 0;
    else if (bw <= 10.4E3) _bw = 1;
    else if (bw <= 15.6E3) _bw = 2;
    else if (bw <= 20.8E3) _bw = 3;
    else if (bw <= 31.25E3) _bw = 4;
    else if (bw <= 41.7E3) _bw = 5;
    else if (bw <= 62.5E3) _bw = 6;
    else if (bw <= 125E3) _bw = 7;
    else if (bw <= 250E3) _bw = 8;
    else _bw = 9;
    applyModem();
  }
  void setCodingRate4(int denominator) {
    _cr = constrain(denominator, 5, 8) - 4; applyModem();
  }
  void setSyncWord(int sw) {
    _syncWord = (uint8_t)sw;
    _rf95.setModeIdle();
    writeRegister(RH_RF95_REG_39_SYNC_WORD, _syncWord);
    _rf95.setModeRx();
  }
  void setPreambleLength(uint16_t n) { _preamble = n; _rf95.setPreambleLength(n); }
  void setTxPower(int p) { _txPower = constrain(p, 5, 23); _rf95.setTxPower(_txPower, false); }
  void setTxPower(int p, int) { setTxPower(p); }
  void enableCrc() { _crc = true; applyModem(); }

private:
  RH_RF95 _rf95;
  int _cs, _dio0, _rst = -1;
  uint8_t _rx[RH_RF95_MAX_MESSAGE_LEN] = {};
  uint8_t _tx[RH_RF95_MAX_MESSAGE_LEN] = {};
  uint8_t _rxLen = 0, _rxPos = 0, _txLen = 0;
  int _lastRssi = -120;
  int _sf = 7, _bw = 7, _cr = 1;
  uint8_t _syncWord = 0x12;
  uint16_t _preamble = 8;
  int _txPower = 17;
  bool _crc = true;

  // RH_RF95 in the standard RadioHead release does not declare setSyncWord().
  // Write SX127x RegSyncWord (0x39) directly over the same SPI bus instead.
  // Call only while the radio is idle; CS is active-low.
  void writeRegister(uint8_t reg, uint8_t value) {
    SPI.beginTransaction(SPISettings(8000000, MSBFIRST, SPI_MODE0));
    digitalWrite(_cs, LOW);
    SPI.transfer((uint8_t)(reg | 0x80)); // bit 7 = register write
    SPI.transfer(value);
    digitalWrite(_cs, HIGH);
    SPI.endTransaction();
  }

  void applyModem() {
    RH_RF95::ModemConfig cfg;
    // LoRa explicit header; BW bits, coding rate bits, SF and CRC.
    cfg.reg_1d = (uint8_t)((_bw << 4) | (_cr << 1));
    cfg.reg_1e = (uint8_t)((_sf << 4) | (_crc ? 0x04 : 0x00));
    cfg.reg_26 = 0x04; // AGC auto; low data-rate optimization off for SF7/BW125
    _rf95.setModemRegisters(&cfg);
  }
};
