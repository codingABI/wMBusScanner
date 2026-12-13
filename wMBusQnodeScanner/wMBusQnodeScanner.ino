/*
 * Project: wMBusQnodeScanner (Ding29)
 * A scanner for wireless wM-Bus signals for Qundis Q nodes 5.5 based on a CC1101 transceiver @868.3 Mhz and an ESP32.
 *
 * Q nodes 5.5 receives wM-Bus meter signals and forwards them in "mode S" and "format A" to other Q nodes
 * or a Q gateway 5 and with this device you can decode some header information and prints them on Serial:
 * - Manufacturer
 * - Serialnumber (only for meters)
 * - Type (only for meters)
 * - RSSI (only for Q nodes)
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
 * https://de.scribd.com/document/745845691/MANUALE-System-Q-AMR
 *
 * History:
 * 20261211, Initial version
 */

#include <SPI.h>

#define REDUCEDSERIALPRINT // Comment out this line, if you want to get more output on serial out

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
#define CC1101_MCSM1     0x17
#define CC1101_MCSM0     0x18
#define CC1101_FOCCFG    0x19
#define CC1101_BSCFG     0x1A
#define CC1101_AGCCTRL2  0x1B
#define CC1101_AGCCTRL1  0x1C
#define CC1101_AGCCTRL0  0x1D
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
#define CC1101_SCAL      0x33

// Meter data structure
typedef struct meter_t
{
  byte L = 0; // Length
  byte C = 0; // Control
  byte M1, M2; // Manufacturer
  byte A[4] = { 0, 0, 0, 0 } ; // Address
  byte V = 0; // Version
  byte T = 0; // Typ
  float RSSI = 0; // Received signal strength indicator
  word ExpectedCRC = 0xffff; // CRC value in signal
  word CalculatedCRC = 0xffff; // Calculated CRC value from signal
};

volatile bool v_packetStarted = false; // true, when a sync word was detected

// FIFO of CC1101 will be read in chunks
#define FIFO_CHUNK 16

// Received decoded buffer
#define MAXDECODEDLENGTH 1024 // Max length decoded manchester code data (All blocks including CRCs)
byte g_decodedData[MAXDECODEDLENGTH + 1];

// Receive buffer
#define RXBUFFERLENTH ((MAXDECODEDLENGTH + 1) * 2) // Manchester code: 2 Bytes per decoded byte
byte g_rxBuffer[RXBUFFERLENTH];

word g_rawCount = 0; // Number of valid manchester data in receive buffer
word g_expectedRawLength = 0; // Calculated length of manchester data
bool g_receiving = false; // true, while receiving a frame

// ISR for detected sync words
void IRAM_ATTR ISRonSyncDetected() {
  v_packetStarted = true;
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
    snprintf(strData,MAXSTRDATALENGTH+1,"%c%c%c;0x%02x;0x%02x%02x%02x%02x",
      cLetters[0],
      cLetters[1],
      cLetters[2],
      meter.T,
      meter.A[3],
      meter.A[2],
      meter.A[1],
      meter.A[0]
      );
  } else {
    snprintf(strData,MAXSTRDATALENGTH+1,"%c%c%c;0x%02x;0x%02x%02x%02x%02x;%idBm",
      cLetters[0],
      cLetters[1],
      cLetters[2],
      meter.T,
      meter.A[3],
      meter.A[2],
      meter.A[1],
      meter.A[0],
      (int)round(meter.RSSI)
      );
  }

  Serial.println(strData);
}

// Get received signal strength indication
float cc1101_getRSSI() {
  float rssi = cc1101_readStatus(CC1101_RSSI); // RSSI Register
  if (rssi >= 128) rssi -= 256; // From cc1101 datasheet SWRS061I, page 44: "If RSSI_dec >= 128 then RSSI_dBm = (RSSI_dec - 256)/2 - RSSI_offset"
  return rssi / 2.0 - 74.0; // From cc1101 datasheet SWRS061I, page 45: "RSSI_dec < 128 then RSSI_dBm = (RSSI_dec)/2 - RSSI_offset ... SSI_offset [dB], 868 MHz ... 74"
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

// Wireless M-Bus S-Mode
void cc1101_initwMBusS()
{
  cc1101_strobe(CC1101_SRES); // Reset chip
  delay(10);
  /*
   * Set frequency to 868.3 MHz (From "EN 13757-4:2019 E", page 17: "Frequencyband 868,0 (Min), 868,3 (Typical), 868,6 (Max)")
   * 868300000 Hz * 2^16 / 26000000 Hz = 2188650 = 0x21656A
   *
   * From cc1101 datasheet SWRS061I, page 18: "Crystal Oscillator ... Typ ... 26 MHz" and my cc1101 has 26 MHz crystal
   * From cc1101 datasheet SWRS061I, page 75: "fcarrier = fXOSC/2^16 * FREQ
   *
   * FREQ2...FREQ[21:16]
   * FREQ1...FREQ[15:8]
   * FREQ0...FREQ[7:0]"
   */
  unsigned long FREQ2 = 0x21;
  unsigned long FREQ1 = 0x65;
  unsigned long FREQ0 = 0x6A;
  cc1101_writeReg(CC1101_FREQ2, FREQ2);
  cc1101_writeReg(CC1101_FREQ1, FREQ1);
  cc1101_writeReg(CC1101_FREQ0, FREQ0);

  Serial.print("Frequency: ");
  Serial.print((unsigned long) ((FREQ2<<16|FREQ1<<8|FREQ0)*26000000.0f/pow(2,16)));
  Serial.println(" Hz");

  // Set 32 kBaud and bandwidth ~100 kHz (From "EN 13757-4:2019 E", page 17: "Chip rate fchip transmit 32768 kcps")
  byte CHANBW_E = B10;
  byte CHANBW_M = B00;
  byte DRATE_E = B1010;
  byte DRATE_M = 0x4B;
  /*
   * Set 4-bit exponent DRATE_E for symbol rate to 10 and set channel bandwidth to ~100 kHz
   * BWchannel = 26000000/(8*(4+CHANBW_M)*2^CHANBW_E) = 101562 Hz
   *
   * From cc1101 datasheet SWRS061I, page 76: "MDMCFG4 - Modem Configuration
   * Bit | Field Name | ... | Description
   * ----+------------+-----+------------
   * 7:6 | CHANBW_E   | ....
   * 5:4 | CHANBW_M   | ... | Sets the decimation ratio for the delta-sigma ADC input stream and thus the channel bandwidth. BWchannel = fXOSC/(8*(4+CHANBW_M)*2^CHANBW_E)
   * 3:0 | DRATE_E    | ... | The exponent of the user specified symbol rate"
   */
  cc1101_writeReg(CC1101_MDMCFG4, CHANBW_E << 6 | CHANBW_M << 4 | DRATE_E);

  /*
   * Set mantissa DRATE_M for symbol rate to 0x83 to get a data rate of ~ 32 kBaud
   * RDATA = ((256+DRATE_M)*2^DRATE_E/2^28)*26000000 = 38383 Baud
   *
   * From cc1101 datasheet SWRS061I, page 76: "MDMCFG3 - Modem Configuration
   * DRATE_M ... The mantissa of the user specified symbol rate. The symbol rate is configured
   * using an unsigned, floating-point number with 9-bit mantissa and 4-bit
   * exponent. The 9th bit is a hidden ‘1’. The resulting data rate is:
   * RDATA=((256+DRATE_M)*2^DRATE_E/2^28)*fXOSC"
   */
  cc1101_writeReg(CC1101_MDMCFG3, DRATE_M);

  Serial.print("Data rate: ");
  Serial.print((int)(((256+DRATE_M)*pow(2,DRATE_E)/pow(2,28))*26000000));
  Serial.println(" Baud");

  Serial.print("Channel bandwidth: ");
  Serial.print((int)(26000000/(8*(4+CHANBW_M)*pow(2,CHANBW_E))));
  Serial.println(" Hz");

  /*
   * Set deviation to ~50 kHz (FSK deviation for mode S)
   *
   * From cc1101 datasheet SWRS061I, page 79: "DEVIATN - Modem Deviation Setting
   * Bit | Field Name  | ... | Description
   * ----+-------------+-----+------------------
   * ...
   * 6:4 | DEVIATION_E | ... | Deviation exponent
   * ...
   * 2:0 | DEVIATION_M | ... | ... fdev = (fXOSC/2^17)*(8+DEVIATION_M)*2^DEVIATION_E"
   */
  byte DEVIATION_M = B000;
  byte DEVIATION_E = B101;
  cc1101_writeReg(CC1101_DEVIATN, DEVIATION_M | (DEVIATION_E<<4));
  Serial.print("Deviation: ");
  Serial.print((int)((26000000/pow(2,17))*(8+DEVIATION_M)*pow(2,DEVIATION_E)));
  Serial.println(" Hz");

  /*
   * Set sync word to 0x7696 for wM-Bus mode S (We will ignore the first two 0 because it would be 18 bits long)
   *
   * From "EN 13757-4:2019 E", page 10: "Chip sequence for this mode shall be n*(01)000111011010010110"
   * 000111011010010110 = 0x7696
   */
  cc1101_writeReg(CC1101_SYNC1, 0x76); // High byte
  cc1101_writeReg(CC1101_SYNC0, 0x96); // Low byte

  /*
   * Packet length to 0xFF
   *
   * From cc1101 datasheet SWRS061I, page 73: "Indicates the packet length when fixed packet length mode is enabled. If
   * variable packet length mode is used, this value indicates the maximum packet length allowed. This value must be different from 0."
   */
  cc1101_writeReg(CC1101_PKTLEN, 0xFF);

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
   * Modulation format 2-FSK, Sync-word qualifier mode 16/16 + carrier-sense above threshold (Manchester decoding will be made by software)
   *
   * From cc1101 datasheet SWRS061I, page 77: "MDMCFG2 - Modem Configuration
   * Bit | Field Name     | ... | Description
   * ----+----------------+-----+------------------
   * 7   | DEM_DCFILT_OFF | ... | Disable digital DC blocking filter before demodulator. 0 = Enable (better sensitivity) 1 = Disable (current optimized). Only for data rates  <= 250 kBaud ...
   * 6:4 | MOD_FORMAT     | ... | The modulation format of the radio signal ... 0 ... 2-FSK
   * 3   | MANCHESTER_EN  | ... | Enables Manchester encoding/decoding. 0 = Disable 1 = Enable
   * 2:0 | SYNC_MODE      | ... | Combined sync-word qualifier mode ... 6 (110) 16/16 + carrier-sense above threshold"
   */
  cc1101_writeReg(CC1101_MDMCFG2, B00000010);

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
   * 4:3 | FOC_PRE_K      | ... | The frequency compensation loop gain to be used before a sync word is detected ... 2 (10) 3K
   * 2   | FOC_POST_K     | ... | The frequency compensation loop gain to be used after a sync word is detected. 0 Same as FOC_PRE_K 1 K/2
   * 1:0 | FOC_LIMIT      | ... | The saturation point for the frequency offset compensation algorithm:  ... 2 (10) -+BWCHAN/4"
   */
  cc1101_writeReg(CC1101_FOCCFG, B00010110);

  /*
   * Set Automatic Gain Control (AGC)
   *
   * From cc1101 datasheet SWRS061I, page 85: "AGCCTRL2 – AGC Control
   * Bit | Field Name     | ... | Description
   * ----+----------------+-----+------------------
   * 7:6 | MAX_DVGA_GAIN  | ... | R/W Reduces the maximum allowable DVGA gain. Setting Allowable DVGA settings ... 1 (01) The highest gain setting can not be used
   * 5:3 | MAX_LNA_GAIN   | ... | R/W Sets the maximum allowable LNA + LNA 2 gain relative to the maximum possible gain ... 0 (000) Maximum possible LNA + LNA 2 gain
   * 2:0 | MAGN_TARGET    | ... | R/W These bits set the target value for the averaged amplitude from the digital channel filter (1 LSB = 0 dB)...3 (011) 33 dB"
   */
  cc1101_writeReg(CC1101_AGCCTRL2, B01000011);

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
   * Set IF frequency for ~203kHz (Value for FREQ_IF taken from SmartRF Studio)
   * fIF = (fXOSC/2^10) * FREQ_IF = 203125
   *
   * From cc1101 datasheet SWRS061I, page 75: "FSCTRL1 - Frequency Synthesizer Control
   * Bit | Field Name  | ... | Description
   * ----+-------------+-----+------------------
   * ...
   * 4:0 | FREQ_IF     | ... | The desired IF frequency to employ in RX. Subtracted from FS base frequency in RX and controls the digital complex mixer in the demodulator. fIF = (fXOSC/2^10) * FREQ_IF"
   */
  cc1101_writeReg(CC1101_FSCTRL1, 0x08);

  // Values from SmartRF Studio 6.13 (perhaps not needed)
  cc1101_writeReg(CC1101_FSCAL3, 0xEA); // Frequency Synthesizer Calibration
  cc1101_writeReg(CC1101_FSCAL2, 0x2A); // Frequency Synthesizer Calibration
  cc1101_writeReg(CC1101_FSCAL1, 0x00); // Frequency Synthesizer Calibration
  cc1101_writeReg(CC1101_FSCAL0, 0x1F); // Frequency Synthesizer Calibration
  cc1101_writeReg(CC1101_TEST2, 0x81); // Various Test Settings
  cc1101_writeReg(CC1101_TEST1, 0x35); // Various Test Settings
  cc1101_writeReg(CC1101_TEST0, 0x09); // Various Test Settings

  delay(10);

  cc1101_startRX();
}

// Read bytes from FIFO
void cc1101_ReadFIFO(byte *buffer, byte length) {

  cc1101_select();

  SPI.transfer(CC1101_FIFO | 0xC0);

  for (byte i = 0; i < length; i++) {
    buffer[i] = SPI.transfer(0);
  }

  cc1101_deselect();
}

// Decode manchester IEEE 802.3 (01 = 1, 10 = 0);
bool decodeManchesterByte(const byte *input, byte *output) {

  uint16_t encoded = ((uint16_t)input[0] << 8) | input[1];

  uint8_t decoded = 0;

  for (uint8_t i = 0; i < 8; i++) {

    uint8_t pair = (encoded >> (14 - i * 2)) & 0x03;

    decoded <<= 1;

    if (pair == 0x01) {
      // Data bit 1
      decoded |= 1;
    }
    else if (pair == 0x02) {
      // Data bit 0
    }
    else {
      // Invalid
      return false;
    }
  }

  *output = decoded;
  return true;
}

// Print hex values
void printHex(const uint8_t *data, uint16_t length) {

  for (uint16_t i = 0; i < length; i++) {

    if (data[i] < 0x10) {
      Serial.print("0");
    }

    Serial.print(data[i], HEX);
    Serial.print(" ");
  }

  Serial.println();
}

// Reset receiver
void cc1101_startRX() {

  cc1101_strobe(CC1101_SIDLE); // Exit RX / TX, turn off frequency synthesizer and exit Wake-On-Radio mode if applicable
  // Enable RX
  cc1101_strobe(CC1101_SFRX); // From cc1101 datasheet SWRS061I, page 67: "Flush the RX FIFO buffer"
  cc1101_strobe(CC1101_SRX); // From cc1101 datasheet SWRS061I, page 67: "Enable RX"

  // Reset counter/states
  g_rawCount = 0;
  g_expectedRawLength = 0;
  g_receiving = false;
  v_packetStarted = false;
}

// Decode raw data
void processFrame() {
  meter_t meter;

  word decodedLength = g_rawCount / 2;

  bool valid = true;

  for (word i = 0; i < decodedLength; i++) {

    if (!decodeManchesterByte(&g_rxBuffer[i * 2], &g_decodedData[i])) {
      valid = false;
      break;
    }
  }

  if (valid) { // Valid manchester code?
#ifndef REDUCEDSERIALPRINT
    Serial.print("Decoded: ");
    printHex(g_decodedData, decodedLength);
#endif

    #define BLOCK1_LENGTH 10
    if (decodedLength >= BLOCK1_LENGTH+2) {
      /* Frame in format A
       * Qundis Q nodes/AMR uses a special format where C, V, T and A looks strange:
       * - C for example has bit 7 set to 1 (Without this bit C would be 0x44)
       * - V for example can be 0xE0
       * - T for example can be 0xf4 or is an every ~10 minutes increasing number (When increasing a meter data is in the payload, 0x84 is sent every 2 minutes)
       * - A for example: 0x**X***** X is increasing by 1 every ~10 minutes (0-F)
       *                  0x*****Y** Y is different for every Q node, for example 0 or 1
       * L, CRC and M1/M2 looks good. M1/M2 seems to be "LSE", which is shown in the Qundis "Qundis System Q AMR Manual"
       */
      meter_t meter;
      meter.ExpectedCRC = g_decodedData[BLOCK1_LENGTH]<<8 | g_decodedData[BLOCK1_LENGTH+1];
      meter.CalculatedCRC = crc16_en13757(g_decodedData,BLOCK1_LENGTH);
      if (meter.ExpectedCRC == meter.CalculatedCRC) { // Check CRC
        meter.L   = g_decodedData[0];
        meter.C   = g_decodedData[1];
        meter.M1  = g_decodedData[2];
        meter.M2  = g_decodedData[3];
        meter.A[0]= g_decodedData[4];
        meter.A[1]= g_decodedData[5];
        meter.A[2]= g_decodedData[6];
        meter.A[3]= g_decodedData[7];
        meter.V   = g_decodedData[8];
        meter.T   = g_decodedData[9];
        meter.RSSI = cc1101_getRSSI();
#ifndef REDUCEDSERIALPRINT
        Serial.printf("%4.1f;%3d;",meter.RSSI,meter.L);
        printHex(g_decodedData, decodedLength);
#endif
        SerialPrintMeter(meter,false);

        // Check CRC for all blocks
        #define BLOCK2_LENGTH 18 // Max length of second or subsequent blocks
        #define MAXPAYLOAD 255
        byte payload[MAXPAYLOAD];
        int payloadContentLength = 0;
        int decodedDataPosition = BLOCK1_LENGTH + 2;
        int blockstart = decodedDataPosition;
        byte CI = g_decodedData[decodedDataPosition];
        bool failedCRC = false;

        while ((decodedDataPosition < decodedLength) && (!failedCRC)) {
          if ((decodedDataPosition == decodedLength -2) || ((decodedDataPosition-BLOCK1_LENGTH)%BLOCK2_LENGTH==0 )) { // End of last block or end of full block
            word ExpectedCRC = g_decodedData[decodedDataPosition]<<8 | g_decodedData[decodedDataPosition+1];
            word CalculatedCRC = crc16_en13757(g_decodedData+blockstart,decodedDataPosition - blockstart);
            if (ExpectedCRC == CalculatedCRC) {
              for (int i=blockstart;i<decodedDataPosition;i++) {
                if (payloadContentLength < MAXPAYLOAD) {
                  payload[payloadContentLength] = g_decodedData[i];
                  payloadContentLength++;
                } else {
                  Serial.println("Payload too long");
                }
              }
            } else {
              failedCRC = true;
              Serial.print("CRC error at ");
              Serial.println(decodedDataPosition);
            }
            decodedDataPosition += 2; // Jump to next block
            blockstart = decodedDataPosition;
          } else {
            decodedDataPosition++;
          }
        }

        // Try to get data from payload
        if ((payloadContentLength > 0) && !failedCRC) {
#ifndef REDUCEDSERIALPRINT
          Serial.print("Payload: ");
          printHex(payload, payloadContentLength);
#endif
          switch(CI) {
            case 0xA0: {
              if (payloadContentLength >= 18) {
                /* I guess that in the payload data a meter in format A is stored.
                 * At byte 8 of the payload the frames seems to start the format A 
                 * (not sure if this position is always true) 
                 */
                #define OFFSET 8
                meter_t meter;
                meter.L = payload[OFFSET];
                meter.C = payload[OFFSET+1];
                meter.M1 = payload[OFFSET+2];
                meter.M2 = payload[OFFSET+3];
                meter.A[0] = payload[OFFSET+4];
                meter.A[1] = payload[OFFSET+5];
                meter.A[2] = payload[OFFSET+6];
                meter.A[3] = payload[OFFSET+7];
                meter.V = payload[OFFSET+8];
                meter.T = payload[OFFSET+9];
                Serial.print("Payload: Meter ");
                SerialPrintMeter(meter,true);
              }
            }; break;
            case 0xA2:
            {
              if (payloadContentLength >= 7) {
                #define OFFSET 3
                Serial.print("Payload: Q node ");
                // Looks like the node serial number in BCD
                Serial.printf("0x%02x%02x%02x%02x\n",payload[OFFSET+3],payload[OFFSET+2],payload[OFFSET+1],payload[OFFSET]);
              }            
            }; break;
            default: {
              Serial.print("Unkown payload: ");
              printHex(payload, payloadContentLength);
            }
          }
        }
      }
    } else {
      Serial.println("Frame too short");
    }
  } else {
    // Manchester Error
  }

  cc1101_startRX();
}

// Calculate manchester data "on-air" length
word calculatedRawLength(word L) {
  word crcBlocks = 1;
  if (L > 9) {
    crcBlocks += (L-9+15)/16;
  }
  uint16_t decodedLength = 1 + L + crcBlocks * 2;
  return decodedLength * 2;
}

void setup() {
  Serial.begin(115200);
  delay(500);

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

  attachInterrupt(digitalPinToInterrupt(CC1101_GDO0), ISRonSyncDetected, RISING); // Interrupt when sync word has been received
  cc1101_initwMBusS();

  Serial.println("CC1101 waiting for wM-Bus mode S format A frames...");
  Serial.println("MAN;TYPE;SERIAL_NBR;RSSI");
}

void loop() {
  static unsigned long rxStartTime = 0;
  #define TIMEOUT_MS 200

  if (v_packetStarted) { // IRQ was new packet was received

    byte status = cc1101_readStatus(CC1101_RXBYTES);

    if (status & 0x80) {
      Serial.println("RX FIFO Overflow");
      cc1101_startRX();
      return;
    }

    byte available = status & 0x7F;

    // Empty/No data to read
    if (available == 0) {
      if (g_receiving && millis() - rxStartTime > TIMEOUT_MS) {
        Serial.println("RX Timeout");
        cc1101_startRX();
      }

      return;
    }

    // Read FIFO in chunks
    while (available > 0) {

      if (!g_receiving) {
        g_receiving = true;
        rxStartTime = millis();
      }

      word remaining = RXBUFFERLENTH - g_rawCount;

      if (g_expectedRawLength > 0) remaining = g_expectedRawLength - g_rawCount;

      if (remaining == 0) {
        processFrame();
        return;
      }

      word toRead = available;
      if (toRead > FIFO_CHUNK) toRead = FIFO_CHUNK;
      if (toRead > remaining) toRead = remaining;

      if (g_expectedRawLength == 0 && available < FIFO_CHUNK) break; // First block must be read complete

      cc1101_ReadFIFO(&g_rxBuffer[g_rawCount], toRead);
      g_rawCount += toRead;

      // Get L-Field
      if (g_expectedRawLength == 0 && g_rawCount >= 2) {

        byte lengthField;

        if (!decodeManchesterByte( g_rxBuffer, &lengthField)) {
          cc1101_startRX();
          return;
        }

        if (lengthField == 0) {
          Serial.println("Invalid L-Field");
          cc1101_startRX();
          return;
        }

        g_expectedRawLength = calculatedRawLength(lengthField);

        if (g_expectedRawLength > sizeof(g_rxBuffer)) {
            Serial.printf(
              "Frame too big: %u Bytes (Buffer=%u)\n",
              g_expectedRawLength,
              sizeof(g_rxBuffer)
            );

            cc1101_startRX();
            return;
        }
      }

      if (g_expectedRawLength > 0 && g_rawCount >= g_expectedRawLength) {
        processFrame();
        return;
      }

      status = cc1101_readStatus(CC1101_RXBYTES);

      if (status & 0x80) {
        Serial.println("RX FIFO Overflow");
        cc1101_startRX();
        return;
      }

      available = status & 0x7F;
    }

    if (g_receiving && millis() - rxStartTime > TIMEOUT_MS) {
      Serial.println("RX Timeout");
      cc1101_startRX();
    }
  }
}
