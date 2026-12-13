/*
 * Project: wMBusModeCFormatAScanner (Ding29)
 * A scanner for wireless wM-Bus signals in "mode C" and "format A" based on a CC1101 transceiver @868.95 Mhz and an ESP32.
 *
 * Some meters (Cold/Warm water meters, heat cost allocators, smoke detectors...) sends wM-Bus signals in "mode C" and "format A" and with this
 * device you can decode some header information and prints them on Serial:
 * - Packet length
 * - Control
 * - Manufacturer
 * - Serialnumber
 * - Version
 * - Type
 * - RSSI
 * - LQI
 * - CRC
 * The meter readings are usually AES encrypted and cannot be decrypted using this scanner!
 *
 * License: 2-Clause BSD License
 * Copyright (c) 2026 codingABI
 * For details see: https://github.com/codingABI/wMBusScanner/License
 *
 * created by codingABI https://github.com/codingABI/wMBusScanner
 *
 * Hardware:
 * - ESP-WROOM-32 NodeMCU (Board manager: ESP32 Dev Model)
 * - CC1101 receiver with a 868 MHz antenna
 *
 * Usefull links:
 * https://www.ti.com/lit/ds/symlink/cc1101.pdf
 * https://de.scribd.com/document/592531321/EN-13757-4-2019-05
 *
 * History:
 * 20260703, Initial version
 */

#include <SPI.h>
#include <WiFi.h>
#include "secrets.h"

// #define REDUCEDSERIALPRINT // Comment out, if you want to get a statistically summary of the meters

// Time zone and NTP Server
#define TZ "CET-1CEST,M3.5.0/02,M10.5.0/03" // Time zone
#define NTPSERVER "fritz.box" // NTP Server

// CC1101 pin definitions
#define CC1101_CS 5
#define CC1101_GDO0 16
#define CC1101_GDO2 4
#define CC1101_MOSI 23
#define CC1101_MISO 19
#define CC1101_SCK 18

// CC1101 Register
#define CC1101_IOCFG2    0x00
#define CC1101_IOCFG0    0x02
#define CC1101_FIFOTHR   0x03
#define CC1101_SYNC1     0x04
#define CC1101_SYNC0     0x05
#define CC1101_PKTLEN    0x06
#define CC1101_PKTCTRL1  0x07
#define CC1101_PKTCTRL0  0x08
#define CC1101_FSCTRL1   0x0B
#define CC1101_FSCTRL0   0x0C
#define CC1101_FREQ2     0x0D
#define CC1101_FREQ1     0x0E
#define CC1101_FREQ0     0x0F
#define CC1101_MDMCFG4   0x10
#define CC1101_MDMCFG3   0x11
#define CC1101_MDMCFG2   0x12
#define CC1101_MDMCFG1   0x13
#define CC1101_MDMCFG0   0x14
#define CC1101_DEVIATN   0x15
#define CC1101_MCSM0     0x18
#define CC1101_FOCCFG    0x19
#define CC1101_AGCCTRL2  0x1B
#define CC1101_FREND0    0x22
#define CC1101_FSCAL3    0x23
#define CC1101_FSCAL2    0x24
#define CC1101_FSCAL1    0x25
#define CC1101_FSCAL0    0x26
#define CC1101_TEST2     0x2C
#define CC1101_TEST1     0x2D
#define CC1101_TEST0     0x2E

// CC1101 Status bytes
#define CC1101_VERSION   0x31
#define CC1101_LQI       0x33
#define CC1101_RSSI      0x34
#define CC1101_RXBYTES   0x3B
#define CC1101_FIFO      0x3F

// CC1101 Strobes
#define CC1101_SRES      0x30
#define CC1101_SRX       0x34
#define CC1101_SIDLE     0x36
#define CC1101_SFRX      0x3A

// Meter data structure
typedef struct meter_t
{
  byte L = 0; // Length
  byte C = 0; // Control
  byte M1, M2; // Manufacturer
  byte A[4] = { 0, 0, 0, 0 } ; // Address
  byte V = 0; // Version
  byte T = 0; // Typ
  time_t firstSignal = 0; // Timestamp for first signal
  time_t lastSignal = 0; // Timestamp for last signal
  unsigned long lastSignalIntervalS = 0; // Seconds of last signal interval
  float RSSI = 0; // Received signal strength indicator
  byte LQI = 0; // Link quality indicator
  word ExpectedCRC = 0xffff; // CRC value in signal
  word CalculatedCRC = 0xffff; // Calculated CRC value from signal
};

// Simple static array for all received meters
#define MAXMETERS 128
meter_t g_meters[MAXMETERS];
// Receive buffer
#define RXBUFFERLENTH 300
byte g_rxBuffer[RXBUFFERLENTH];

bool g_SerialPrintRequested = false; // True, when new data received and should be displayed
volatile bool v_packetStarted = false; // true, when a sync word was detected

// ISR for detected sync words
void IRAM_ATTR ISRonSyncDetected() {
  v_packetStarted = true;
}

// Check if two meters and length are identical
bool isSameMeterLength(meter_t A, meter_t B) {
  bool bEqual = true;
  if (A.M1 != B.M1) bEqual = false;
  if (A.M2 != B.M2) bEqual = false;
  if (A.A[0] != B.A[0]) bEqual = false;
  if (A.A[1] != B.A[1]) bEqual = false;
  if (A.A[2] != B.A[2]) bEqual = false;
  if (A.A[3] != B.A[3]) bEqual = false;
  if (A.L != B.L) bEqual = false;
  return bEqual;
}

/*
 * Get three chars for manufacturer
 *
 * Examples:
 * - QDS=Qundis
 * - LSE=Qundis
 * - EIE=Engelmann
 * - DWZ=Deutsche Zählergesellschaft
 *
 * From "EN 13757-7:2018 E", page 26: "The field manufacturer is coded unsigned binary with 2 bytes. This manufacturer
 * ID is calculated from the ASCII code of EN 62056-21 manufacturer ID (three uppercase letters)
 * with the following formula:
 * Man.ID =   [ASCII(1st letter) - 64] * 32 * 32
 *          + [ASCII(2nd letter) - 64] * 32
 *          + [ASCII(3rt letter) - 64]"
 */
void getManufacturerString(meter_t meter, char* letters) {
  word ManID = meter.M1 | (meter.M2 << 8);

  letters[0] = ((ManID >> 10) & 0x1f) + 64;
  letters[1] = ((ManID >> 5) & 0x1f) + 64;
  letters[2] = (ManID & 0x1f) + 64;

  for (byte i=0;i<3;i++) {
#ifndef REDUCEDSERIALPRINT
    if (letters[i]<'A') Serial.print("Invalid manufacturer char");
    if (letters[i]>'Z') Serial.print("Invalid manufacturer char");
#endif
  }
}

// Print meter data to Serial
void SerialPrintMeter(meter_t meter, bool shortFormat) {
  #define MAXSTRDATALENGTH 90
  char strData[MAXSTRDATALENGTH+1] = "";
  char cLetters[3] = { 0, 0, 0 };

  getManufacturerString(meter, cLetters);

  if (shortFormat) {
    snprintf(strData,MAXSTRDATALENGTH+1,"%c%c%c;0x%02x;0x%02x%02x%02x%02x;%idBm;%i",
      cLetters[0],
      cLetters[1],
      cLetters[2],
      meter.T,
      meter.A[3],
      meter.A[2],
      meter.A[1],
      meter.A[0],
      (int)round(meter.RSSI),
      meter.LQI
      );
  } else {
    struct tm ptrFirstSignal;
    localtime_r(&meter.firstSignal,&ptrFirstSignal);
    struct tm ptrLastSignal;
    localtime_r(&meter.lastSignal,&ptrLastSignal);

    snprintf(strData,MAXSTRDATALENGTH+1,"%c%c%c|0x%02x|0x%02x%02x%02x%02x|0x%02x|%3i|%4i dBm|%3i|0x%04x|  %02i:%02i:%02i| %02i:%02i:%02i|%12is",
      cLetters[0],
      cLetters[1],
      cLetters[2],
      meter.C,
      meter.A[3],
      meter.A[2],
      meter.A[1],
      meter.A[0],
      meter.T,
      meter.L,
      (int)round(meter.RSSI),
      meter.LQI,
      meter.ExpectedCRC,
      ptrFirstSignal.tm_hour,
      ptrFirstSignal.tm_min,
      ptrFirstSignal.tm_sec,
      ptrLastSignal.tm_hour,
      ptrLastSignal.tm_min,
      ptrLastSignal.tm_sec,
      meter.lastSignalIntervalS
      );
  }

  Serial.println(strData);
}

// Print all received meters to Serial
void SerialPrintMeters() {
  word countLines = 0;
  bool bHeaderLineShown = false;

  for (int i=0;i<MAXMETERS;i++) {
    if ((g_meters[i].M1 != 0) && (g_meters[i].M2 != 0)) {
     if (!bHeaderLineShown) {
        // Print header
        Serial.println("Man|Ctrl|SN        |Type|Len|RSSI    |LQI|CRC   |First seen|Last seen|Last interval");
        Serial.println("---+----+----------+----+---+--------+---+------+----------+---------+-------------");
        bHeaderLineShown = true;
      }
      SerialPrintMeter(g_meters[i],false);
      countLines++;
    }
  }
  if (bHeaderLineShown) {
    Serial.print("Meter count: ");
    Serial.println(countLines);
    Serial.println("Ctrl: 0x44=SND_NR Send no Reply...");
    Serial.println("Type: 0x6=Warm Water, 0x7=Cold Water, 0x8=Heat Cost Allocator, 0x1A=Smoke detector...");
    /*
     * From System Q AMR Manual, Page, 83: "4 Media ...
     * Media              | Code
     * -------------------+-------
     * network node       | 14
     * heat / cold        | 13
     * heat (flow)        | 12
     * cold (flow)        | 11
     * cold (return)      | 10
     * heat cost allocator| 8
     * water              | 7
     * hot water          | 6
     * heat (return)      | 4
     * gas                | 3
     * electricity        | 2
     * other              | 0
     */
  } else {
    Serial.println("Waiting for valid frames");
  }
}

// Add or update meter to array of meters
void updateMeters(meter_t Meter) {
  bool bExisting = true;
  time_t now;

  time(&now);
  for (int i=0;i<MAXMETERS;i++) {
    bExisting = isSameMeterLength(Meter,g_meters[i]);
    if (bExisting) { // Existing meter
      g_meters[i].lastSignalIntervalS = now- g_meters[i].lastSignal;
      g_meters[i].lastSignal = now;
      g_meters[i].RSSI = Meter.RSSI;
      g_meters[i].LQI = Meter.LQI;
      g_meters[i].ExpectedCRC = Meter.ExpectedCRC;
      g_meters[i].CalculatedCRC = Meter.CalculatedCRC;
      g_SerialPrintRequested = true;
      break;
    }
  }
  if (!bExisting) { // New meter
    bool bInserted = false;
    for (int i=0;i<MAXMETERS;i++) {
      if ((g_meters[i].M1 == 0) && (g_meters[i].M2 == 0)) {
        g_meters[i] = Meter;
        g_meters[i].firstSignal = now;
        g_meters[i].lastSignal = now;
        g_meters[i].lastSignalIntervalS = 0;
        bInserted = true;
        g_SerialPrintRequested = true;
        break;
      }
    }
#ifndef REDUCEDSERIALPRINT
    if (!bInserted) Serial.println("Buffer overflow");
#endif
  }
}

// Get received signal strength indication
float cc1101_getRSSI() {
  float rssi = cc1101_readStatus(CC1101_RSSI); // RSSI Register
  if (rssi >= 128) rssi -= 256; // From cc1101 datasheet SWRS061I, page 44: "If RSSI_dec >= 128 then RSSI_dBm = (RSSI_dec - 256)/2 - RSSI_offset"
  return rssi / 2.0 - 74.0; // From cc1101 datasheet SWRS061I, page 45: "RSSI_dec < 128 then RSSI_dBm = (RSSI_dec)/2 - RSSI_offset ... SSI_offset [dB], 868 MHz ... 74"
}

/*
 * Get demodulator estimate for link quality
 *
 * From cc1101 datasheet SWRS061I, page 92: "The Link Quality Indicator estimates how easily a received signal can be
 * demodulated. Calculated over the 64 symbols following the sync word ... A low LQI value indicates a good link"
 */
byte cc1101_getLQI() {
  byte lqi = cc1101_readStatus(CC1101_LQI);
  return lqi & 0x7F; // From cc1101 datasheet SWRS061I, page 92: "Bit ... 6:0"
}

/*
 * Get current chip version number (Should return 4 or 20)
 *
 * From cc1101 datasheet SWRS061I, page 92: "Chip version number. Subject to change without notice"
 * From cc1101 datasheet SWRS061I, page 97: "Reset value changed from 0x04 to 0x14"
 */
byte cc1101_getVersion() {
  byte version = cc1101_readStatus(CC1101_VERSION);
  return version;
}

// SPI Select CC1101 (low active)
void cc1101_select()   { digitalWrite(CC1101_CS, LOW); }

// SPI Deselect CC1101 (low active)
void cc1101_deselect() { digitalWrite(CC1101_CS, HIGH); }

// SPI Wait for MISO
void cc1101_waitMiso() {
  while (digitalRead(CC1101_MISO));
}

// CRC-16/EN-13757 (Polygon: 0x3D65, Init: 0x0000, RefIn: false, FefOut: false, XorOut: 0xFFFF)
uint16_t crc16_en13757(const byte *data, size_t len)
{
    uint16_t crc = 0x0000;

    while (len--) {
        crc ^= (uint16_t)(*data++) << 8;

        for (byte i = 0; i < 8; i++) {
            if (crc & 0x8000)
                crc = (crc << 1) ^ 0x3D65;
            else
                crc <<= 1;
        }
    }

    return crc ^ 0xFFFF;
}

// SPI Write byte to register
void cc1101_writeReg(byte addr, byte value) {
  cc1101_select();
  cc1101_waitMiso();
  SPI.transfer(addr);
  SPI.transfer(value);
  cc1101_deselect();
}

/*
 * SPI Read single byte
 *
 * From cc1101 datasheet SWRS061I, page 70: "Read
 * Single Byte | Burst
 * ------------+-------
 * +0x80       |+0xC0"
 */
byte cc1101_readReg(byte addr) {
  cc1101_select();
  cc1101_waitMiso();
  SPI.transfer(addr | 0x80); // Single byte bit
  byte val = SPI.transfer(0);
  cc1101_deselect();
  return val;
}

/*
 * SPI Read status byte
 *
 * From cc1101 datasheet SWRS061I, page 32: "For register addresses
 * in the range 0x30-0x3D, the burst bit is used to select between
 * status registers when burst bit is one, and between command strobes when burst bit is zero"

 * From cc1101 datasheet SWRS061I, page 70: "Read
 * Single Byte | Burst
 * ------------+-------
 * +0x80       |+0xC0"
 */
byte cc1101_readStatus(byte addr) {
  cc1101_select();
  cc1101_waitMiso();
  SPI.transfer(addr | 0xC0); // Burst bit
  byte val = SPI.transfer(0);
  cc1101_deselect();
  return val;
}

// Send command strobe
void cc1101_strobe(byte cmd) {
  cc1101_select();
  cc1101_waitMiso();
  SPI.transfer(cmd);
  cc1101_deselect();
}

/*
 * SPI Read bytes with burst access
 *
 * From cc1101 datasheet SWRS061I, page 70: "Read
 * Single Byte | Burst
 * ------------+-------
 * +0x80       |+0xC0"
 */
void cc1101_readBurst(byte addr, byte *buf, byte len) {
  cc1101_select();
  cc1101_waitMiso();
  SPI.transfer(addr | 0xC0);
  for (byte i = 0; i < len; i++) buf[i] = SPI.transfer(0);
  cc1101_deselect();
}

// wM-Bus Mode C configuration (868.95 MHz, 100 kbps, 2-FSK)
void cc1101_initwMBusC() {
  cc1101_strobe(CC1101_SRES); // Reset chip
  delay(10);

  /*
   * Interrupt at GDO0, when sync word has been received and de-asserts at the end of the packet.
   *
   * From cc1101 datasheet SWRS061I, page 62: "Asserts when sync word has been sent / received, and de-asserts
   * at the end of the packet. In RX, the pin will also deassert when a packet is discarded due to address
   * or maximum length filtering or when the radio enters RXFIFO_OVERFLOW state."
   */
  cc1101_writeReg(CC1101_IOCFG0, 0x06);

  /*
   * Interrupt at GDO02, when RX FIFO exeeds threshold
   *
   * From cc1101 datasheet SWRS061I, page 62: "Associated to the RX FIFO: Asserts when RX FIFO is filled at or
   * above the RX FIFO threshold. De-asserts when RX FIFO is drained below the same threshold."
   */
  cc1101_writeReg(CC1101_IOCFG2, 0x00);

  /*
   * Set FIFO threshold for TX to 33 bytes (we do not need TX) and RX to 32 bytes -> Interrupt at GDO2 when >=32 bytes in RX-FIFO
   *
   * From cc1101 datasheet SWRS061I, page 72: "Set the threshold for the TX FIFO and RX FIFO. The threshold is
   * exceeded when the number of bytes in the FIFO is equal to or higher than
   * the threshold value.
   * Setting  | Bytes in TX FIFO | Bytes in RX FIFO
   * ---------+------------------+-----------------
   * ...
   * 7 (0111) |                33|               32"
   */
  cc1101_writeReg(CC1101_FIFOTHR, B00000111);

  /*
   * Set sync word to 0x543D for wM-Bus mode C
   *
   * From "EN 13757-4:2019 E", page 29: "All communication shall be preceded by ... 0101010000111101"
   */
  cc1101_writeReg(CC1101_SYNC1, 0x54); // High byte
  cc1101_writeReg(CC1101_SYNC0, 0x3D); // Low byte

  /*
   * Packet length to 0xFF
   *
   * From cc1101 datasheet SWRS061I, page 73: "Indicates the packet length when fixed packet length mode is enabled. If
   * variable packet length mode is used, this value indicates the maximum packet length allowed. This value must be different from 0."
   */
  cc1101_writeReg(CC1101_PKTLEN, 0xFF);

  /*
   * No address check and do no append status bytes
   *
   * From cc1101 datasheet SWRS061I, page 73: "PKTCTRL1 - Packet Automation Control
   * Bit | Field Name    | ... | Description
   * ----+---------------+-----+------------
   * 7:5 | PQT           | ...
   * 3   | CRC_AUTOFLUSH | ...
   * 2   | APPEND_STATUS | ... | When enabled, two status bytes will be appended to the payload of the packet. The status bytes contain RSSI and LQI values, as well as CRC OK
   * 0:1 | ADR_CHK       | ....| Controls address check configuration of received packages ... 0 (00) No address check"
   */
  cc1101_writeReg(CC1101_PKTCTRL1, 0x00);

  /*
   * Infinite packet length mode, CRC disabled for TX and RX, Whitening off
   *
   * From cc1101 datasheet SWRS061I, page 74: "PKTCTRL0 - Packet Automation Control
   * Bit | Field Name    | ... | Description
   * ----+---------------+-----+------------
   * 6   | WHITE_DATA    | ... | ... Whitening off 1: Whitening on
   * 5:4 | PKT_FORMAT    | ... | Format of RX and TX data
   * 2   | CRC_EN        | ...
   * 0:1 | LENGTH_CONFIG | ... | Configure the packet length ... 2 (10) Infinite packet length mode"
   */
  cc1101_writeReg(CC1101_PKTCTRL0, B00000010);

  /*
   * Set frequency to 868.95 MHz
   * 868950000 Hz * 2^16 / 26000000 Hz = 2190288 = 0x216BD0
   *
   * From cc1101 datasheet SWRS061I, page 18: "Crystal Oscillator ... Typ ... 26 MHz" and my cc1101 has 26 MHz crystal
   * From cc1101 datasheet SWRS061I, page 75: "fcarrier = fXOSC/2^16 * FREQ
   *
   * FREQ2...FREQ[21:16]
   * FREQ1...FREQ[15:8]
   * FREQ0...FREQ[7:0]"
   */
  cc1101_writeReg(CC1101_FREQ2, 0x21); // High byte
  cc1101_writeReg(CC1101_FREQ1, 0x6B); // Middle byte
  cc1101_writeReg(CC1101_FREQ0, 0xD0); // Low byte

  // Set 100 kbps and bandwidth ~290 kHz

  /*
   * Set 4-bit exponent DRATE_E for symbol rate to 11 and set channel bandwidth to ~290 kHz
   * BWchannel = 26000000/(8*(4+CHANBW_M)*2^CHANBW_E) = 325000
   *
   * From cc1101 datasheet SWRS061I, page 76: "MDMCFG4 - Modem Configuration
   * Bit | Field Name | ... | Description
   * ----+------------+-----+------------
   * 7:6 | CHANBW_E   | ....
   * 5:4 | CHANBW_M   | ... | Sets the decimation ratio for the delta-sigma ADC input stream and thus the channel bandwidth. BWchannel = fXOSC/(8*(4+CHANBW_M)*2^CHANBW_E)
   * 3:0 | DRATE_E    | ... | The exponent of the user specified symbol rate"
   */
  cc1101_writeReg(CC1101_MDMCFG4, B01011011);
  /*
   * Set mantissa DRATE_M for symbol rate to 0xF8 to get a data rate of ~ 100 kbps
   * RDATA = ((256+DRATE_M)*2^DRATE_E/2^28)*26000000 = 99976 kbps ~ 100 kbps
   *
   * From cc1101 datasheet SWRS061I, page 76: "MDMCFG3 - Modem Configuration
   * DRATE_M ... The mantissa of the user specified symbol rate. The symbol rate is configured
   * using an unsigned, floating-point number with 9-bit mantissa and 4-bit
   * exponent. The 9th bit is a hidden ‘1’. The resulting data rate is:
   * RDATA=((256+DRATE_M)*2^DRATE_E/2^28)*fXOSC"
   */
  cc1101_writeReg(CC1101_MDMCFG3, 0xF8);

  /*
   * Modulation format 2-FSK, Sync-word qualifier mode 16/16 + carrier-sense above threshold
   *
   * From cc1101 datasheet SWRS061I, page 77: "MDMCFG2 - Modem Configuration
   * Bit | Field Name     | ... | Description
   * ----+----------------+-----+------------------
   * 7   | DEM_DCFILT_OFF | ... | Disable digital DC blocking filter before demodulator. 0 = Enable (better sensitivity) 1 = Disable (current optimized). Only for data rates  <= 250 kBaud ...
   * 6:4 | MOD_FORMAT     | ... | The modulation format of the radio signal ... 0 ... 2-FSK
   * 3   | MANCHESTER_EN  | ... | Enables Manchester encoding/decoding. 0 = Disable 1 = Enable
   * 2:0 | SYNC_MODE      | ... | Combined sync-word qualifier mode ... 6 (110) 16/16 + carrier-sense above threshold"
   */
  cc1101_writeReg(CC1101_MDMCFG2, B00000110);

  /*
   * 4 preamble bytes, 2 bit exponent for channel spacing (2 bit exponent is reset/default value for the cc1101. Mode C does not use/need channel spacing)
   *
   * From cc1101 datasheet SWRS061I, page 78: "MDMCFG1 - Modem Configuration
   * Bit | Field Name   | ... | Description
   * ----+--------------+-----+------------------
   * 7   | FEC_EN       | ...
   * 6:4 | NUM_PREAMBLE | ... | Sets the minimum number of preamble bytes to be transmitted ... Setting Number of preamble bytes ... 2 (010) 4
   * ...
   * 1:0 | CHANSPC_E    | ... | 2 bit exponent of channel spacing
   */
  cc1101_writeReg(CC1101_MDMCFG1, B00100010);

  /*
   * Set deviation to ~45 kHz (FSK deviation for mode C)
   *
   * From cc1101 datasheet SWRS061I, page 79: "DEVIATN - Modem Deviation Setting
   * Bit | Field Name  | ... | Description
   * ----+-------------+-----+------------------
   * ...
   * 6:4 | DEVIATION_E | ... | Deviation exponent
   * ...
   * 2:0 | DEVIATION_M | ... | ... fdev = (fXOSC/2^17)*(8+DEVIATION_M)*2^DEVIATION_E
   */
  byte DEVIATION_M = B111;
  byte DEVIATION_E = B100;
  cc1101_writeReg(CC1101_DEVIATN, DEVIATION_M | (DEVIATION_E<<4));
  Serial.print("Deviation: ");
  Serial.print((int)((26000000/pow(2,17))*(8+DEVIATION_M)*pow(2,DEVIATION_E)));
  Serial.println(" Hz");

  /*
   * Set IF frequency for ~203kHz (Value for FREQ_IF taken from SmartRF Studio)
   * fIF = (fXOSC/2^10) * FREQ_IF = 203125
   *
   * From cc1101 datasheet SWRS061I, page 75: "FSCTRL1 - Frequency Synthesizer Control
   * Bit | Field Name  | ... | Description
   * ----+-------------+-----+------------------
   * ...
   * 4:0 | FREQ_IF     | ... | The desired IF frequency to employ in RX. Subtracted from FS base frequency in RX and controls the digital complex mixer in the demodulator. fIF = (fXOSC/2^10) * FREQ_IF"
   */
    cc1101_writeReg(CC1101_FSCTRL1,  0x08);

  /*
   * Enable automatically calibration and set CHP_RDYn on GDO2 (but CHP_RDYn on GDO2 is not used by CC1101_IOCFG2)
   *
   * From cc1101 datasheet SWRS061I, page 82: "MCSM0 - Main Radio Control State Machine Configuration
   * Bit | Field Name    | ... | Description
   * ----+---------------+-----+------------------
   * ...
   * 5:4 | FS_AUTOCAL    | ... | Automatically calibrate when going to RX or TX, or back to IDLE ... 1 (01) When going from IDLE to RX or TX (or FSTXON)
   * 3:2 | PO_TIMEOUT    | ... | Programs the number of times the six-bit ripple counter must expire after XOSC has stabilized before CHP_RDYn goes low ...  2 (10) 64 Approx. 149 - 155 μs
   * 1   | PIN_CTRL_EN   | ... | Enables the pin radio control option
   * 0   | XOSC_FORCE_ON | ... | Force the XOSC to stay on in the SLEEP state"
   */
  cc1101_writeReg(CC1101_MCSM0, B00011000);

  /*
   * Set frequency Offset Compensation
   *
   * From cc1101 datasheet SWRS061I, page 83: "FOCCFG - Frequency Offset Compensation Configuration
   * Bit | Field Name     | ... | Description
   * ----+----------------+-----+------------------
   * ...
   * 5   | FOC_BS_CS_GATE | ... | If set, the demodulator freezes the frequency offset compensation and clock recovery feedback loops until the CS signal goes high.
   * 4:3 | FOC_PRE_K      | ... | The frequency compensation loop gain to be used before a sync word is detected ... 1 (01) 2K
   * 2   | FOC_POST_K     | ... | The frequency compensation loop gain to be used after a sync word is detected. 0 Same as FOC_PRE_K 1 K/2
   * 1:0 | FOC_LIMIT      | ... | The saturation point for the frequency offset compensation algorithm:  ... 2 (10) -+BWCHAN/4"
   */
  cc1101_writeReg(CC1101_FOCCFG, B00101110);

  // Values from SmartRF Studio 6.13 (perhaps not needed)
  cc1101_writeReg(CC1101_FSCAL3, 0xEA); // Frequency Synthesizer Calibration
  cc1101_writeReg(CC1101_FSCAL2, 0x2A); // Frequency Synthesizer Calibration
  cc1101_writeReg(CC1101_FSCAL1, 0x00); // Frequency Synthesizer Calibration
  cc1101_writeReg(CC1101_FSCAL0, 0x1F); // Frequency Synthesizer Calibration
  cc1101_writeReg(CC1101_TEST2, 0x81); // Various Test Settings
  cc1101_writeReg(CC1101_TEST1, 0x35); // Various Test Settings
  cc1101_writeReg(CC1101_TEST0, 0x09); // Various Test Settings

}

/*
 * Calculate mode C format A "on-air" length
 *
 * From "EN 13757-4:2019 E", page 39: "The field specifies the number of subsequent user data bytes including the
 * control and address bytes and excluding the CRC bytes. If ((L-9) MOD 16) is not Zero, then the last block shall
 * contain ((L-9) MOD 16) data bytes + 2 CRC bytes. All the other blocks except the first block shall
 * always contain 16 data bytes + 2 CRC bytes"
 */
word calcExpectedLengthModeCFormatA(byte L) {
  if (L < 9) return 12; // Not valid
  uint16_t remaining  = L - 9;
  uint16_t fullBlocks = remaining / 16;
  uint16_t lastBlock  = remaining % 16;
  uint16_t total = 12 + fullBlocks * 18 + (lastBlock ? lastBlock + 2 : 0);
  return total;
}

void setup() {
  Serial.begin(115200);
  delay(500);

#ifndef REDUCEDSERIALPRINT
  // Get time from NTP via WiFi
  #define WIFIMAXRETRIES 10
  int wifiRetry = 0;
  Serial.print("Connect Wifi with nonpersistent credentials");
  WiFi.persistent(false);
  WiFi.begin(SSID,PASSWORD);

  while ((WiFi.status() != WL_CONNECTED) && (wifiRetry <= WIFIMAXRETRIES)) {
    wifiRetry++;
    delay(500);
    Serial.print(".");

  }
  Serial.println();
  if (WiFi.status() == WL_CONNECTED) {
    Serial.print("Successfully connected and ESP got IP ");
    Serial.println(WiFi.localIP());

    #define NTPMAXRETRIES 3
    int ntpRetry = 0;
    configTzTime(TZ, NTPSERVER);
    Serial.print("NTP time sync to ");
    Serial.print(NTPSERVER);
    struct tm timeinfo;
    while (!getLocalTime(&timeinfo) && (ntpRetry <= NTPMAXRETRIES))
    {
      ntpRetry++;
      Serial.print(".");
    }
    Serial.println();
    Serial.print(&timeinfo,"%A, %B %d %Y %H:%M:%S");
    Serial.print(" ");
    Serial.println(TZ);
  } else Serial.println("Connection failed");

  WiFi.disconnect(true);
  WiFi.mode(WIFI_OFF);
#endif

  setCpuFrequencyMhz(80); // Reduce clock to reduce power consumption by ~150mW. Would break WiFi, but we need no WiFi anymore

  // Pin modes
  pinMode(CC1101_CS, OUTPUT);
  digitalWrite(CC1101_CS, HIGH);
  pinMode(CC1101_GDO0, INPUT);
  pinMode(CC1101_GDO2, INPUT);

  // SPI setup
  SPI.begin(CC1101_SCK, CC1101_MISO, CC1101_MOSI, CC1101_CS);
  SPI.setFrequency(1000000);

  // Check for CC1101
  byte version = cc1101_getVersion();
  if ((version != 4) && (version != 20)) {
    Serial.println("CC1101 not found");
  } else {
    Serial.print("CC1101 Chip version ");
    Serial.println(version);
  }

  cc1101_initwMBusC();

  attachInterrupt(digitalPinToInterrupt(CC1101_GDO0), ISRonSyncDetected, RISING); // Interrupt when sync word has been received

  // Enable RX
  cc1101_strobe(CC1101_SFRX); // From cc1101 datasheet SWRS061I, page 67: "Flush the RX FIFO buffer"
  cc1101_strobe(CC1101_SRX); // From cc1101 datasheet SWRS061I, page 67: "Enable RX"

  Serial.println("CC1101 waiting for wM-Bus mode C format A frames...");
#ifdef REDUCEDSERIALPRINT
  Serial.println("MAN;TYPE;SERIAL_NBR;RSSI;LQI");
#endif
}

void loop() {
  word rxLength = 0; // Received bytes

  // Sync word detected -> Get bytes from RX FIFO
  if (v_packetStarted) {
    rxLength = 0;
    bool lengthKnown = false;
    word expectedLen = 0; // Full frame length "on air" including format, header, CRC, ...
    unsigned long startMillis = millis();
    #define TIMEOUT_MS 200

    // ----- FIFO read loop -----
    while (true) {
      byte inFifo = cc1101_readStatus(CC1101_RXBYTES) & 0x7F; // Get number of bytes in RX FIFO

      if (inFifo > 0) { // Pending received bytes in FIFO?
        byte toRead = 0;
        if (lengthKnown && (rxLength + inFifo) >= expectedLen) {
          toRead = expectedLen - rxLength; // Get missing, final bytes
        } else {
          if (inFifo > 1) {
            /*
             * Get FIFO bytes, but leave on byte
             *
             * From cc1101 datasheet SWRS061I, page 55: "RX FIFO pointer is not properly updated and the last read byte is duplicated"
             */
            toRead = inFifo - 1;
          } else {
            toRead = 0;
          }
        }

        for (size_t i = 0; i < toRead && rxLength < RXBUFFERLENTH; i++) { // Read bytes from RX FIFO
          g_rxBuffer[rxLength++] = cc1101_readReg(CC1101_FIFO);
        }

        // Calculate length of frame "on air", when unknown and at least 3 bytes received
        if (!lengthKnown && rxLength >= 3) {
          // From "EN 13757-4:2019 E", page 29: "All communication shall be preceded by ... 01010100 ..."
          if (g_rxBuffer[0] != B01010100) // 0x54
          {
            // Unsupported mode
            expectedLen = RXBUFFERLENTH;
            lengthKnown = true;
          } else {
            byte formatByte = g_rxBuffer[1];
            byte L = g_rxBuffer[2];

            if (formatByte == B11001101) // 0xCD
            {
              /*
               * C Frame format A
               *
               * From "EN 13757-4:2019 E", page 29: "of the last 8 chips equals to "11001101" the frame format A follows"
               */
              expectedLen = 2 + calcExpectedLengthModeCFormatA(L);
              lengthKnown = true;
            }
            else if (formatByte == B00111101) // 0x3D
            {
              /*
               * Mode C Frame format B
               *
               * From "EN 13757-4:2019 E", page 29: "of the last 8 chips equals to "00111101" the frame format B follows"
               * From "EN 13757-4:2019 E", page 39: "The field specifies the number of all subsequent bytes including all CRC bytes"
               */
              expectedLen = 2 + L + 1;
              lengthKnown = true;
            }
            else
            {
              // Unknown/Unsupported format
              expectedLen = RXBUFFERLENTH;
              lengthKnown = true;
            }
          }

          // Limit length to receive buffer size
          if (expectedLen > RXBUFFERLENTH) expectedLen = RXBUFFERLENTH;
        }

        // All bytes received?
        if (lengthKnown && rxLength >= expectedLen) break;
      }

      // End FIFO read, when ...
      if (rxLength >= RXBUFFERLENTH) break; // ... buffer overflow
      if ((millis() - startMillis) > TIMEOUT_MS) { // ... timeout
        break;
      }
      if (digitalRead(CC1101_GDO0) == LOW && inFifo == 0 && rxLength > 0) break; // ... GDO0 low, FIFO empty and at least one byte received
    }

    /*
     * Check mode C and format A
     *
     * From "EN 13757-4:2019 E", page 29: "All communication shall be preceded by ... 01010100"
     * From "EN 13757-4:2019 E", page 29: "of the last 8 chips equals to "11001101" the frame format A follows"
     */
    if ((rxLength > 1) && (g_rxBuffer[0] == 0x54) && (g_rxBuffer[1] == 0xCD)) {

      #define L_OFFSET 2 // Offset for L-field
      #define BLOCK1_LENGTH 10 // Length of header bytes in block 1

      meter_t Meter;

      // Block 1 in mode C format A
      Meter.L   = g_rxBuffer[L_OFFSET];
      Meter.C   = g_rxBuffer[L_OFFSET+1];
      Meter.M1  = g_rxBuffer[L_OFFSET+2];
      Meter.M2  = g_rxBuffer[L_OFFSET+3];
      Meter.A[0]= g_rxBuffer[L_OFFSET+4];
      Meter.A[1]= g_rxBuffer[L_OFFSET+5];
      Meter.A[2]= g_rxBuffer[L_OFFSET+6];
      Meter.A[3]= g_rxBuffer[L_OFFSET+7];
      Meter.V   = g_rxBuffer[L_OFFSET+8];
      Meter.T   = g_rxBuffer[L_OFFSET+9];
      Meter.ExpectedCRC = g_rxBuffer[L_OFFSET+BLOCK1_LENGTH+1] | (g_rxBuffer[L_OFFSET+BLOCK1_LENGTH] << 8);
      Meter.CalculatedCRC = crc16_en13757(g_rxBuffer+L_OFFSET,BLOCK1_LENGTH);
      Meter.RSSI = cc1101_getRSSI();
      Meter.LQI = cc1101_getLQI();

      if (Meter.ExpectedCRC == Meter.CalculatedCRC) {
        updateMeters(Meter);
#ifdef REDUCEDSERIALPRINT
        SerialPrintMeter(Meter,true);
#endif
      }
    }

    // Reset to RX
    cc1101_strobe(CC1101_SIDLE); // From cc1101 datasheet SWRS061I, page 67: "Exit RX / TX, turn off frequency synthesizer and exit Wake-On-Radio mode if applicable."
    cc1101_strobe(CC1101_SFRX); // From cc1101 datasheet SWRS061I, page 67: "Flush the RX FIFO buffer"
    cc1101_strobe(CC1101_SRX); // From cc1101 datasheet SWRS061I, page 67: "Enable RX"
    v_packetStarted = false;
  }

#ifndef REDUCEDSERIALPRINT
  if (g_SerialPrintRequested) {
    SerialPrintMeters();
    g_SerialPrintRequested = false;
  }
#endif
}
