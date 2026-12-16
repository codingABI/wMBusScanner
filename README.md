# wMBusScanner
A simple ESP32 based device to receive wireless wM-Bus signals in mode C and S with an CC1101 receiver.

**Background**: In 2025 our house gets new wireless meters for warm water, cold water and heat cost allocator from Qundis and I tried to receive there signals with an ESP32 and an CC1101 receiver. The meter readings are AES encrypted and cannot be decrypted using my code. You can only receive public meter data like serial numbers, device types, RSSI and see the signal intervals.

Our setting is:
- Kalo "kaloBLUE K1.5X" branded Qundis Q caloric 5.5 meters on radiators
- Q water 5.5 as warm or cold water meters
- Q node 5.5 in first floor and basement
- Kalo branded Q gateway 5 in first floor

![wmBusScanner overview](assets/images/Overview.png)

The wMBusScanner is a ESP32 with a CC1101 receiver and my tools:
- [wMBusModeCFormatAScanner](#wmbusmodecformatascanner)
- [wMBusQnodeScanner](#wmbusqnodescanner)

My understanding after using my tools:
- The meters Q caloric 5.5/Q water 5.5 sends wM-Bus frames in mode C format A
  - One Frame every ~112 seconds from 07:00-20:00
  - One Frame every 450 seconds all the time
  - One Frame every 8 hours all the time
  - In Sum: ~600 frames and ~41 kB per meter per day
  - The 8 digit long serial number of the meter is clearly visible in the frame and matches the number printed on the meter ![meter serial number](assets/images/serialnumber.png)
- The Q nodes
  - receives the meter frames
  - sends in mode S format A in a proprietary (or at least unknown for me) format and protocol
    - every 2 minutes a frame without payload
    - every 10 minutes a frame with the payload of a meter or Q node device data
    - In Sum: ~860 frames per day per node (~140 frames per day with a payload)
  - I don't understand most of the data structure, but in some frames a meter or the node serial number could be found.
- The Q gateway receives the mode S format A from the Q nodes and can forward the meter data via GSM to the Q SMP internet platform.

## License and copyright
This project is licensed under the terms of the 2-Clause BSD License [Copyright (c) 2026 codingABI](LICENSE).

## Appendix
### Hardware
- ESP-WROOM-32 NodeMCU (Board manager: ESP32 Dev Model)
- CC1101 with an 868 MHz Antenna

### Used Arduino development environment

- Arduino IDE 1.8.19 (2.x should also work)
- arduino-esp32 3.3.11

### Schematic
![Schematic](assets/images/Schematic.png)

### wMBusModeCFormatAScanner
This tool prints some received information from meters on a serial console (Baudrate 115200). The corresponding [sketch](/wMBusModeCFormatAScanner) can be used to collect serial numbers, device types and timestamps for meters within your reception range. The output can changed with the REDUCEDSERIALPRINT define in the [wMBusModeCFormatAScanner.ino](/wMBusModeCFormatAScanner/wMBusModeCFormatAScanner.ino):
- "#define REDUCEDSERIALPRINT" not commented out = Print every received meter frame
- "#define REDUCEDSERIALPRINT" commented out = Print a table, with one line for every meter

#### Sample output (with "#define REDUCEDSERIALPRINT")

![wMBusQnodeScanner Sample output](assets/images/wMBusModeCFormatAScanner_SampleOutput1.png)

The sketch prints received frames as format A (EN 13757-4) and displays some of them as "MAN;TYPE;SERIAL_NBR;RSSI;LQI"
  - MAN = M-Field converted as [manufacturer string](#manufacturer-strings)
  - TYPE = [Device type](#device-types) from last byte of the A-Field
  - SERIAL_NBR = Serial number/manufacturer ID from the first 4 bytes of the A-Field
  - RSSI = Received Signal Strength Indicator from the CC1101 receiver, not from the frame content
  - LQI = Link Quality Indicator from the CC1101 receiver, not from the frame content

#### Sample output (with "#define REDUCEDSERIALPRINT" commented out)

![wMBusQnodeScanner Sample output](assets/images/wMBusModeCFormatAScanner_SampleOutput2.png)

The sketch prints received frames as format A (EN 13757-4) and displays some of them in a table with one line per meter
- Man = M-Field converted as [manufacturer string](#manufacturer-strings)
- Ctrl = C-Field
- SN = Serial number from the first 4 bytes of the A-Field
- Type = [Device type](#device-types) from last byte of the A-Field
- Len = L-Field
- RSSI = Received Signal Strength Indicator from the CC1101 receiver, not from the frame content
- LQI = Link Quality Indicator from the CC1101 receiver, not from the frame content
- CRC = crc16 en13757 of first block
- First seen = Timestamp of first frame
- Last seen = Timestamp of last frame
- Last interval = Seconds between last two frames

To get the actual time the sketch needs you WiFi credentials in [secrets.h](/wMBusModeCFormatAScanner/secrets.h)

### wMBusQnodeScanner

This tool prints some received information from Q nodes on a serial console (Baudrate 115200). The corresponding [sketch](/wMBusQnodeScanner) sketch can be used to collect all meters and Q nodes serial numbers in the Q AMR network (Also meters and Q nodes that are out of range for the [wMBusModeCFormatAScanner](#wmbusmodecformatascanner))

The sketch prints received frames as format A (EN 13757-4) and displays some of them as "MAN;TYPE;SERIAL_NBR;RSSI"
  - MAN = M-Field converted as [manufacturer string](#manufacturer-strings)
  - TYPE = Device type from last byte of the A-Field
  - SERIAL_NBR = Serial number/manufacturer ID from the first 4 bytes of the A-Field
  - RSSI =  Received Signal Strength Indicator from the CC1101 receiver, not from the frame content

When Payload was detected the word "Payload: " is printed first followed by:
  - "Meter" and "MAN;TYPE;SERIAL_NBR"
    - MAN = M-Field converted as [manufacturer string](#manufacturer-strings)
    - TYPE = [Device type](#device-types) from last byte of the A-Field
    - SERIAL_NBR = Serial number/manufacturer ID from the first 4 bytes of the A-Field
  - or "Q node" and the serial number of a Q node

#### Sample output (colored manually in a paint program to show some details)

![wMBusQnodeScanner Sample output](assets/images/wMBusQnodeScanner_SampleOutput.png)
- The M-Field and the manufacturer string "LSE" in the first column looks possible
- [Device type](#device-types) in second column and the serial number in third column is changing over time => This could be a proprietary (or at least unknown for me) format
- Green nibble is increasing every ~10 (sometimes 12) minutes from 0 to f
- Red nibble is different between different Q node-Senders (for example one Q node sends 0 and the other 1)
- Orange nibble is 03 every ~10 minutes, when payload is in the frame but sometimes also 0
- Yellow byte is increasing every ~10 (sometimes 12) minutes, when payload is in the frame but the range is changing, for example 0x32-0x3C followed by 0x7C-0x87 followed by 0x3D-0x47 followed by 0x88-0x92 ...
- In the frames without payload, sent every 2 minutes the teal byte is different on different Q nodes, but static for each individual Q node (0x84, 0x71...)
- Meters in payload seems to be in ascending order

### Device Types

During using the wMBusScanner I was able to identify the following types from the last byte of the A-Field:
- 0x06 = Warm water meter
- 0x07 = Cold water meter
- 0x08 = Heat Cost Allocator
- 0x1A = Smoke detector

### Manufacturer Strings

During using the wMBusScanner I was able to identify the following manufacturer strings from the M-Field:
- QDS = Qundis
- LSE = Landis & Staefa electronic
- EIE = Engelmann
- DWZ = Deutsche Zählergesellschaft
