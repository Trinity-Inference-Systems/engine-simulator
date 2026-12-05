# Datalink reference: SAE J1939, J1708 and J1587

What the simulator's datalinks must implement, taken from public documents only. The SAE standards (J1939-11, -21, -71, -73, -81 and the J1939 Digital Annex; J1708; J1587) are paywalled and none was used. Everything below comes from engine manufacturers' manuals, vendor application notes, a trade-association course, kernel documentation and open-source code, each cited. Page numbers are the 1-based file page index that `srcdb find` reports, not the printed folio.

Engine variants: `ddc-s60-12.7-ddec4` (Series 60, DDEC IV), `navistar-dt466-epa04` (DT 466 EPA04), `deere-4045-hf285-t3` (PowerTech E 4045HF285, Level 16 ECU). Everything stated about one controller applies only to that controller.

## 1. Which links each engine has

| Variant | J1939 (CAN) | J1708/J1587 | Other | Fault-code format on the service link | Source |
|---|---|---|---|---|---|
| `ddc-s60-12.7-ddec4` | Yes, 250 kbit/s, circuits 925 CAN_H, 926 CAN_L, 927 shield; enabled on all ECMs from software Release 24.0, earlier releases only if configured | Yes, circuits 900/901, MID 128 | J1922 at 9.6 kbit/s (powertrain control, MIDs 69-84) | J1587 PID 194 with PID or SID and 4-bit FMI; flash codes | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.69] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.273] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.527] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.549] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.557] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.565] |
| `navistar-dt466-epa04` | CAN 1 "Drivetrain Datalink", public J1939 between ECM, electronic system controller and instrument cluster; ECM pins X3-12/X3-13 | "ATA datalink" to the service tool, ECM pins X4-20/X4-21 | CAN 2: private J1939-type link between ECM, injector drive module and EGR drive module | Three-digit Navistar DTCs, each mapped to a J1587 PID or SID and FMI | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.65] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.314] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.352] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.590] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647] [src:navistar-s08315-electrical-circuit-diagrams-2005-2007 p.22] |
| `deere-4045-hf285-t3` | Yes, SAE J1939; up to 30 ECUs per segment; round 9-pin Deutsch service connector | None documented | None documented | J1939 SPN.FMI, shown as 6-digit SPN and 2-digit FMI (000110.03) | [src:deere-ctm502-level16-hpcr-2015 p.161] [src:deere-ctm502-level16-hpcr-2015 p.302] |

The two older engines use J1587 for diagnostics. The DDEC IV manual lists its J1939 messages in sections 6.4.2 to 6.4.4 and includes no DM1 among them; its only J1939-73 message is Stop Start Broadcast [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.600]. A DDEC IV model that reports faults only on J1587 PID 194 and the flash codes matches the manual. A DM1 on J1939 for this variant has no source. The DT 466 manual names its three links but publishes no PGN or PID list for them.

## 2. SAE J1939 mechanics

### 2.1 Physical layer

- Bit rate 250 kbit/s [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.69] [src:kvaser-j1939-introduction].
- Maximum length of the DDEC IV J1939 link 40 m (130 ft); wires 925, 926 and 927 twisted nine turns per foot [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.61] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.70].
- One 120 Ω terminating resistor at each end; CAN_H to CAN_L reads 60 Ω on a powered-down bus. Navistar's test limits: above 70 Ω means a missing terminator or an open wire, below 50 Ω an extra terminator, below 5 Ω a short [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.354]. The same 60 Ω check appears in [src:deere-ctm502-level16-hpcr-2015 p.313] and [src:cattron-9m02-9252-dynagen-j1939-reference p.21].
- Connectors: 9-pin Deutsch HD10-9-1939P for J1939 plus J1587 on DDEC IV [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.108]; round 9-pin Deutsch on the Deere engine [src:deere-ctm502-level16-hpcr-2015 p.161].
- Up to 30 ECUs on one segment (Deere) [src:deere-ctm502-level16-hpcr-2015 p.161].

### 2.2 Identifier and PGN

The 29-bit identifier carries priority (3 bits), reserved or extended data page (1), data page (1), PDU format PF (8), PDU specific PS (8) and source address SA (8) [src:kvaser-j1939-introduction] [src:kernel-docs-networking-j1939]. Priority 0 is the highest [src:kvaser-j1939-introduction]. PF 0 to 239 is PDU1: PS is a destination address and is not part of the PGN. PF 240 to 255 is PDU2: PS is a group extension and is part of the PGN [src:kernel-docs-networking-j1939] [src:kvaser-j1939-introduction]. The PGN is the 18-bit value of R, DP, PF and PS, at most 0x3FFFF [src:kernel-docs-networking-j1939]. Address 255 is the global destination and 254 the null address for devices that hold no address [src:kvaser-j1939-introduction].

Worked example: identifier 0x0CF00401 is priority 3, PGN 0xF004 (EEC1), SA 1 [src:kvaser-j1939-introduction]. DDEC IV prints PF, PS, data page and default priority for every message it sends (tables in section 4) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.566].

### 2.3 Data encoding

- Parameters longer than one byte go least significant byte first; ASCII goes most significant byte first [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.565].
- A byte the sender cannot supply is sent as 0xFF, "not available" [src:kvaser-j1939-introduction] [src:cattron-9m02-9252-dynagen-j1939-reference p.22].
- A value replaced by the "error indicator" 0xFE (for one byte) signals a sensor fault; FMIs 2 to 6, 8, 11 and 12 say the broadcast value is substituted with the error indicator, FMIs 0, 1, 10 and 15 to 18 say broadcast continues as normal [src:deere-ctm502-level16-hpcr-2015 p.302] [src:deere-ctm502-level16-hpcr-2015 p.303] [src:deere-ctm502-level16-hpcr-2015 p.304].
- Valid raw values end below the indicator ranges. Published data ranges match a raw maximum of 250 for one byte, 64 255 for two bytes and 4 211 081 215 for four: coolant temperature -40 to 210 °C, engine speed 0 to 8031.875 rpm, engine hours 0 to 210 554 060.75 h [src:cattron-9m02-9252-dynagen-j1939-reference p.23], fuel rate 0 to 3212.75 L/h [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.578]. The "Range (derived)" columns in section 4 apply this rule to the printed resolution and offset.
- Two-bit states: DDEC IV prints 00 off or passive, 01 on or active, 11 not configured for its J1939 switch states [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.567] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.575]; the DM1 lamp fields use 10 for error and 11 for not available [src:nmfta-2022-heavy-vehicle-networking-j1939 p.69].

### 2.4 Request and acknowledgement

- Request, PGN 59904 (0xEA00), PF 234, PS = destination (255 for global), 3 data bytes holding the requested PGN least significant byte first, default priority 6 [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596] [src:nmfta-2022-heavy-vehicle-networking-j1939 p.65].
- Requests should not exceed 2 or 3 per second [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596] [src:nmfta-2022-heavy-vehicle-networking-j1939 p.65].
- DDEC IV answers an unsupported destination-specific request with a NACK and does not NACK a global request [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596].
- Acknowledgement, PGN 59392 (0xE800), PF 232: byte 1 control (0 ACK, 1 NACK, 2 access denied), bytes 6 to 8 the PGN being answered [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.595].
- Many parameters are sent only on request: engine hours, VIN, component identification [src:nmfta-2022-heavy-vehicle-networking-j1939 p.65]. The response to a request for more than 8 bytes comes by BAM or RTS/CTS [src:nmfta-2022-heavy-vehicle-networking-j1939 p.65].

### 2.5 Transport protocol (messages over 8 bytes)

- TP.CM, PGN 60416 (0xEC00, PF 236); TP.DT, PGN 60160 (0xEB00, PF 235); default priority 7 [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597] [src:nmfta-2022-heavy-vehicle-networking-j1939 p.61].
- Control byte: 32 BAM, 16 RTS, 17 CTS, 19 end-of-message acknowledge, 255 abort [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.598] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.599] [src:nmfta-2022-heavy-vehicle-networking-j1939 p.61].
- BAM and RTS carry total size (bytes 2-3), packet count (byte 4), and the transported PGN (bytes 6-8); CTS carries packets allowed (byte 2) and next packet number (byte 3) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.596] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.599]. Captured BAM of a VIN: `1CECFF00 20 12 00 03 FF EC FE 00` then three TP.DT frames with sequence numbers 1 to 3 [src:nmfta-2022-heavy-vehicle-networking-j1939 p.62].
- TP.DT byte 1 is the sequence number, bytes 2 to 8 data; the last packet is padded with 0xFF [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597]. Maximum message 255 × 7 = 1785 bytes [src:nmfta-2022-heavy-vehicle-networking-j1939 p.64] [src:kernel-docs-networking-j1939].
- Packet spacing: DDEC IV sends BAM data packets 50 to 200 ms apart and connection-mode packets no more than 200 ms apart [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.599].
- DDEC IV does not accept incoming multi-packet messages and ignores TP.CM_RTS [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.597]. It sends an abort on any timeout or invalid packet request [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.598].
- Timeouts are not stated by any public document found. The MIT-licensed python-can-j1939 stack uses Tr 200 ms, Th 500 ms, T1 750 ms, T2 1250 ms, T3 1250 ms, T4 1050 ms, and abort reasons 1 (busy), 2 (resources), 3 (timeout) [src:python-can-j1939-software]; these are an implementation's values, not the standard's text.
- The Linux kernel stack adds ISO 11783 extended transport (ETP) for 1786 bytes up to 111 MiB, unicast only [src:kernel-docs-networking-j1939].

### 2.6 Address claim and NAME

- Address Claimed, PGN 60928 (0xEE00), normally to the global address; the source address is the address being claimed and the 8 data bytes are the NAME [src:nmfta-2022-heavy-vehicle-networking-j1939 p.74]. Claims are sent at power-up, on request, and in response to a competing claim for the same address [src:nmfta-2022-heavy-vehicle-networking-j1939 p.74].
- A device that sends a Request for Address Claimed gets every node's claim back [src:kvaser-j1939-introduction]. Among competing claims for one address, the NAME decides which device keeps it [src:kvaser-j1939-introduction].
- If no other node contests the claim within 250 ms of transmission, the Linux stack treats the NAME-to-address assignment as valid [src:kernel-docs-networking-j1939].
- NAME (64 bits, sent least significant byte first): identity number 21 bits, manufacturer code 11, ECU instance 3, function instance 5, function 8, reserved 1, vehicle system 7, vehicle system instance 4, industry group 3, arbitrary-address-capable 1; byte-by-byte layout in [src:kvaser-j1939-introduction]. Captured engine claims at SA 0: Cat C15 ADEM4 `D0 6B 01 01 00 00 00 80`, Detroit Diesel CPC3Evo `00 00 C0 01 00 00 00 00` [src:nmfta-2022-heavy-vehicle-networking-j1939 p.76]. The CPC3Evo is a later DDC controller than DDEC IV, so its NAME does not carry over to `ddc-s60-12.7-ddec4`.
- Preferred addresses: SA 0 engine #1, SA 15 engine retarder, SA 3 transmission #1 [src:nmfta-2022-heavy-vehicle-networking-j1939 p.74]. The DDEC IV manual does not state the source address its ECM claims.

### 2.7 Diagnostics (J1939-73)

DM1, active DTCs, PGN 65226 (0xFECA), broadcast once per second [src:nmfta-2022-heavy-vehicle-networking-j1939 p.68] [src:agisostack-plus-plus-software]:

- Byte 1 lamp status, two bits each: bits 8-7 malfunction indicator lamp, 6-5 red stop lamp, 4-3 amber warning lamp, 2-1 protect lamp. Byte 2 the matching flash bits [src:nmfta-2022-heavy-vehicle-networking-j1939 p.69].
- Lamp codes 00 off, 01 on, 10 error, 11 not available; flash codes 00 slow flash (1 per second), 01 fast flash (2 per second), 10 reserved, 11 unavailable or do not flash [src:nmfta-2022-heavy-vehicle-networking-j1939 p.69].
- Each DTC is 4 bytes: SPN 19 bits, FMI 5 bits, conversion method CM 1 bit, occurrence count OC 7 bits [src:nmfta-2022-heavy-vehicle-networking-j1939 p.68]. Byte 3 is SPN bits 1-8, byte 4 SPN bits 9-16, byte 5 bits 8-6 SPN bits 17-19 and bits 5-1 FMI, byte 6 bit 8 CM and bits 7-1 OC [src:nmfta-2022-heavy-vehicle-networking-j1939 p.71] [src:open-sae-j1939-software]. Decoded example `9D 00 03 01`: SPN 157, FMI 3, OC 1 [src:nmfta-2022-heavy-vehicle-networking-j1939 p.71].
- With no active fault the DM1 carries SPN 0 and FMI 0 after the lamp bytes, e.g. `03 FF 00 00 00 00 FF FF` from a transmission [src:nmfta-2022-heavy-vehicle-networking-j1939 p.68]. More than one DTC makes the DM1 longer than 8 bytes, so it goes by BAM; a captured 202-byte engine DM1 used 29 TP.DT frames [src:nmfta-2022-heavy-vehicle-networking-j1939 p.70].
- CM = 0 means SPN conversion version 4, the layout above. CM = 1 means one of three older layouts that a receiver cannot tell apart; their byte orders are given in [src:cattron-9m02-9252-dynagen-j1939-reference p.9] [src:cattron-9m02-9252-dynagen-j1939-reference p.10]. python-can-j1939 rejects the older layouts [src:python-can-j1939-software].

Other DMs: DM2 previously active DTCs, PGN 65227, same layout as DM1, sent on request; DM3 clears previously active DTCs, PGN 65228; DM11 clears active DTCs, PGN 65235; DM13 Stop Start Broadcast, PGN 57088 [src:microcontrol-j1939-stack-diag-api] [src:open-sae-j1939-software] [src:cattron-9m02-9252-dynagen-j1939-reference p.8]. DM3 and DM11 are triggered by a Request for their PGN; the MicroControl stack answers with an acknowledgement [src:microcontrol-j1939-stack-diag-api], while Open SAE J1939 answers a DM3 request by sending its (now empty) DM2 [src:open-sae-j1939-software]. The answer is an implementation choice in the public sources; the standard's requirement is not public.

DDEC IV's DM13 (Stop Start Broadcast): PF 223, PS destination, priority 3, byte 1 holds 2-bit commands for the current link, J1587, J1922 and J1939 network 1 (00 stop, 01 start, 11 don't care); stopping J1587 or J1939 stops broadcasts only, and the ECM still answers requests [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.600] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.601].

FMI meanings 0 to 19 and 31, with which FMIs substitute the error indicator, are printed in the Deere manual [src:deere-ctm502-level16-hpcr-2015 p.302] [src:deere-ctm502-level16-hpcr-2015 p.303] [src:deere-ctm502-level16-hpcr-2015 p.304]. FMI 20 and 21 (data drifted high, low) appear in later lists [src:open-sae-j1939-software].

## 3. SAE J1708 and J1587 mechanics

### 3.1 J1708 physical and link layer

- RS-485 electrical levels with modified biasing, 9600 bit/s, two-wire 18-gauge twisted pair, at least one twist per inch, 40 m maximum, 20 nodes, no termination resistors [src:ti-snla038b-an915-j1708-physical-layer p.3] [src:ti-snla038b-an915-j1708-physical-layer p.4] [src:kvaser-j1708-introduction]. DDEC IV specifies 12 turns per foot and 40 m for circuits 900/901 [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.61]; Navistar one complete twist per inch and a polarised pair [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.314].
- Node load circuit: 4.7 kΩ bias resistors, 47 Ω series resistors and 2.2 nF capacitors forming low-pass filters [src:ti-snla038b-an915-j1708-physical-layer p.3].
- Characters are 10 bits: start bit low, 8 data bits least significant first, stop bit high [src:ti-snla038b-an915-j1708-physical-layer p.3] [src:kvaser-j1708-introduction]. One bit time is 104.16 µs [src:microchip-an1230-j1708-j1587-eusart p.3].
- A message is MID, data, checksum, at most 21 characters [src:ti-snla038b-an915-j1708-physical-layer p.3] [src:microchip-an1230-j1708-j1587-eusart p.1]. Characters within a message are at most two bit times apart [src:kvaser-j1708-introduction]. The bus is idle, and the message ended, after 10 bit times with no start bit [src:microchip-an1230-j1708-j1587-eusart p.3].
- Bus access: after idle, wait the priority delay 2 × P bit times (P = 1 to 8), check the bus is still idle, send the MID and read it back; if the read-back differs the node lost arbitration, and after a second collision it waits a pseudo-random 0 to 7 bit times before retrying [src:microchip-an1230-j1708-j1587-eusart p.3] [src:kvaser-j1708-introduction]. Priorities: 1-2 immediate access, 3-4 preventing mechanical damage, 5-6 economy or efficiency, 7-8 all other messages [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.528] [src:microchip-an1230-j1708-j1587-eusart p.4].
- Checksum: two's complement of the 8-bit sum of MID and data, so that the 8-bit sum of all bytes including the checksum is 0 [src:kvaser-j1587-introduction] [src:microchip-an1230-j1708-j1587-eusart p.4] [src:kvaser-j1708-introduction]. Example `80 FF B7 00 00 CA` sums to 0x300 [src:nmfta-2022-heavy-vehicle-networking-j1939 p.13].

### 3.2 J1587 message content

- MIDs 128 to 255 belong to J1587; the DDEC IV engine is MID 128 (12- and 16-cylinder engines also use MID 175); hand-held diagnostic readers use MID 172; MID 140 is the instrument cluster [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.527] [src:kvaser-j1587-introduction] [src:nmfta-2022-heavy-vehicle-networking-j1939 p.13].
- After the MID come one or more PID/data groups. PIDs 0-127 have one data byte, 128-191 two, 192-253 a byte count followed by the data. PID 254 is proprietary; PID 255 shifts the next PID to page 2 (PID 256 to 511) [src:kvaser-j1587-introduction] [src:microchip-an1230-j1708-j1587-eusart p.5].
- Multi-byte values go least significant byte first, text most significant first, signed values in two's complement, temperatures in °F [src:kvaser-j1587-introduction].
- Data request: PID 0 followed by the requested PID; component-specific request: PID 128 followed by the PID and the MID of the device asked [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.530].
- Messages over 21 bytes are split with PID 192 (multi-section parameter): byte count, the sectioned PID, a byte with last and current section numbers, then up to 14 data bytes in the first section (with total byte count) and up to 15 in the others. DDEC IV sections any message over 21 bytes while the engine runs and may send up to 40 bytes when it is stopped [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.548].
- Connection-oriented transfer for up to 3825 bytes uses PID 197 (connection management) and PID 198 (data) [src:kvaser-j1587-introduction].

Decoded J1587 frame from a truck: `80 54 1B BE C0 11 28 CF 5B 7F 5C 58 FD` is MID 128; PID 84 road speed 27 × 0.5 = 13.5 mph; PID 190 engine speed `C0 11`, least significant byte first 0x11C0 × 0.25 = 1136 rpm (the source prints 3089 × 0.25 = 772.25 rpm, which matches neither byte order); PID 40; PID 91 accelerator 127 × 0.4 = 50.8 %; PID 92 engine load 88 × 0.5 = 44 %; checksum 0xFD [src:nmfta-2022-heavy-vehicle-networking-j1939 p.14].

### 3.3 Fault codes: PID 194, 195, 196

PID 194, transmitter system diagnostic code and occurrence count table [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.549]:

- Format `194 n a b c a b c ...`; n counts the bytes after itself.
- a: PID or SID of the diagnostic code.
- b: bits 1-4 FMI; bit 5 = 1 if a is a SID, 0 if a PID; bit 6 = 1 standard code, 0 expansion code (page-2 PID or SID); bit 7 = 1 inactive, 0 active; bit 8 = 1 if an occurrence count c follows.
- c: occurrence count, at most 255.
- Active codes are sent periodically; a code that becomes inactive is sent once more; inactive codes are sent on request; more than 6 active codes are sectioned with PID 192.

PID 195 requests, for a given MID and code, an ASCII description, clearing of that code's count, clearing of all counts, or additional data (bits 7-8 of byte b) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.531]. The answer is PID 196, whose additional data on DDEC IV include engine hours and date of first and last occurrence, seconds active, and the extreme value reached [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.550] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.551].

J1587 FMIs are 4 bits (0 to 15) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.549]. SIDs identify field-replaceable subsystems and are defined per MID [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.527] [src:kvaser-j1587-introduction].

## 4. Parameter definitions published for the three engines

### 4.1 Series 60 DDEC IV: J1939 messages sent

Message rate, length and priority as printed in the DDEC IV manual; parameter position, resolution and offset as printed. DDEC IV prints no SPN numbers: the SPN column comes from matching the printed parameter name to the SPN list in Open SAE J1939's `Enum_DM1_DM2.h` [src:open-sae-j1939-software]. Range is derived from resolution, offset and the raw maximum of section 2.3. Bit-field parameters (torque mode, switch states, idle shutdown states) are omitted from the table; their bit positions are on the cited pages.

| PGN | Label | Rate | Length (bytes) | Priority | Parameter | Bytes | SPN | Resolution / bit | Offset | Range (derived) | Source |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 61444 (0xF004) | EEC1 | engine speed dependent | 8 | 3 | Driver's demand engine percent torque | 2 | 512 | 1 % | -125 % | -125 to 125 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.566] |
|  |  |  |  |  | Actual engine percent torque | 3 | 513 | 1 % | -125 % | -125 to 125 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.566] |
|  |  |  |  |  | Engine speed | 4-5 | 190 | 0.125 rpm | 0 | 0 to 8,031.875 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.566] |
| 61443 (0xF003) | EEC2 | 50 ms | 8 | 3 | Accelerator pedal position | 2 | 91 | 0.4 % | 0 | 0 to 100 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.567] |
|  |  |  |  |  | Percent load at current speed | 3 | 92 | 1 % | 0 | 0 to 250 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.567] |
| 65244 (0xFEDC) | Idle Operation | on request | 8 | 8 (printed) | Total idle fuel used | 1-4 | 236 | 0.5 L | 0 | 0 to 2,105,540,607.5 L | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.567] |
|  |  |  |  |  | Total idle hours | 5-8 | 235 | 0.05 h | 0 | 0 to 210,554,060.75 h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.567] |
| 65245 (0xFEDD) | Turbocharger | 1 s | 8 | 6 | Turbo speed | 2-3 | 103 | 4 rpm | 0 | 0 to 257,020 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.568] |
| 65247 (0xFEDF) | EEC3 | 250 ms | 8 | 6 | Nominal friction percent torque | 1 | 514 | 1 % | -125 % | -125 to 125 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.568] |
|  |  |  |  |  | Engine's desired operating speed | 2-3 | 515 | 0.125 rpm | 0 | 0 to 8,031.875 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.568] |
| 65248 (0xFEE0) | Vehicle Distance | on request | 8 | 6 | Trip distance | 1-4 | 244 | 0.125 km | 0 | 0 to 526,385,151.875 km | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.569] |
|  |  |  |  |  | Total vehicle distance | 5-8 | 245 | 0.125 km | 0 | 0 to 526,385,151.875 km | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.569] |
| 65253 (0xFEE5) | Engine Hours, Revolutions | on request | 8 | 6 | Total engine hours | 1-4 | 247 | 0.05 h | 0 | 0 to 210,554,060.75 h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.570] |
|  |  |  |  |  | Total engine revolutions | 5-8 | 249 | 1,000 rev | 0 | 0 to 4,211,081,215,000 rev | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.570] |
| 65255 (0xFEE7) | Vehicle Hours | on request | 8 | 6 | Total power takeoff hours | 5-8 | 248 | 0.05 h | 0 | 0 to 210,554,060.75 h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.571] |
| 65257 (0xFEE9) | Fuel Consumption | on request | 8 | 6 | Trip fuel | 1-4 | 182 | 0.5 L | 0 | 0 to 2,105,540,607.5 L | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.572] |
|  |  |  |  |  | Total fuel used | 5-8 | 250 | 0.5 L | 0 | 0 to 2,105,540,607.5 L | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.572] |
| 65261 (0xFEED) | Cruise Control / Vehicle Speed Setup | on request | 8 | 6 | Maximum vehicle speed limit | 1 | 74 | 1 km/h | 0 | 0 to 250 km/h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.572] |
|  |  |  |  |  | Cruise control high set limit speed | 2 | 87 | 1 km/h | 0 | 0 to 250 km/h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.572] |
|  |  |  |  |  | Cruise control low set limit speed | 3 | 88 | 1 km/h | 0 | 0 to 250 km/h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.572] |
| 65262 (0xFEEE) | Engine Temperature | 1 s | 8 | 6 | Engine coolant temperature | 1 | 110 | 1 °C | -40 °C | -40 to 210 °C | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.573] |
|  |  |  |  |  | Fuel temperature | 2 | 174 | 1 °C | -40 °C | -40 to 210 °C | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.573] |
|  |  |  |  |  | Engine oil temperature | 3-4 | 175 | 0.03125 °C | -273 °C | -273 to 1,734.96875 °C | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.573] |
|  |  |  |  |  | Engine intercooler temperature | 7 | 52 | 1 °C | -40 °C | -40 to 210 °C | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.573] |
| 65263 (0xFEEF) | Engine Fluid Level/Pressure | 0.5 s | 8 | 6 | Fuel delivery pressure | 1 | 94 | 4 kPa | 0 | 0 to 1,000 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.574] |
|  |  |  |  |  | Engine oil level | 3 | 98 | 0.4 % | 0 | 0 to 100 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.574] |
|  |  |  |  |  | Engine oil pressure | 4 | 100 | 4 kPa | 0 | 0 to 1,000 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.574] |
|  |  |  |  |  | Crankcase pressure | 5-6 | 101 | 1/128 kPa | -250 kPa | -250 to 251.9921875 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.574] |
|  |  |  |  |  | Coolant pressure | 7 | 109 | 2 kPa | 0 | 0 to 500 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.574] |
|  |  |  |  |  | Coolant level | 8 | 111 | 0.4 % | 0 | 0 to 100 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.574] |
| 65264 (0xFEF0) | Power Takeoff Information | 100 ms | 8 | 6 | Power takeoff set speed | 4-5 | 187 | 0.125 rpm | 0 | 0 to 8,031.875 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.575] |
| 65265 (0xFEF1) | Cruise Control / Vehicle Speed | 100 ms | 8 | 6 | Wheel-based vehicle speed | 2-3 | 84 | 1/256 km/h | 0 | 0 to 250.99609375 km/h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.576] |
|  |  |  |  |  | Cruise control set speed | 6 | 86 | 1 km/h | 0 | 0 to 250 km/h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.576] |
| 65266 (0xFEF2) | Fuel Economy | 100 ms | 8 | 6 | Fuel rate | 1-2 | 183 | 0.05 L/h | 0 | 0 to 3,212.75 L/h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.578] |
|  |  |  |  |  | Instantaneous fuel economy | 3-4 | 184 | 1/512 km/L | 0 | 0 to 125.498046875 km/L | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.578] |
|  |  |  |  |  | Average fuel economy | 5-6 | 185 | 1/512 km/L | 0 | 0 to 125.498046875 km/L | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.578] |
| 65269 (0xFEF5) | Ambient Conditions | 1 s | 8 | 6 | Barometric pressure | 1 | 108 | 0.5 kPa | 0 | 0 to 125 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.578] |
|  |  |  |  |  | Ambient air temperature | 4-5 | 171 | 0.03125 °C | -273 °C | -273 to 1,734.96875 °C | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.578] |
|  |  |  |  |  | Air inlet temperature | 6 | 172 | 1 °C | -40 °C | -40 to 210 °C | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.578] |
| 65270 (0xFEF6) | Inlet / Exhaust Conditions | 0.5 s | 8 | 6 | Boost pressure | 2 | 102 | 2 kPa | 0 | 0 to 500 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.579] |
|  |  |  |  |  | Intake manifold temperature | 3 | 105 | 1 °C | -40 °C | -40 to 210 °C | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.579] |
|  |  |  |  |  | Air inlet pressure | 4 | 106 | 2 kPa | 0 | 0 to 500 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.579] |
|  |  |  |  |  | Air filter differential pressure | 5 | 107 | 0.05 kPa | 0 | 0 to 12.5 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.579] |
|  |  |  |  |  | Exhaust gas temperature | 6-7 | 173 | 0.03125 °C | -273 °C | -273 to 1,734.96875 °C | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.579] |
| 65271 (0xFEF7) | Vehicle Electrical Power | 1 s | 8 | 6 | Electrical potential (voltage) | 5-6 | 168 | 0.05 V | 0 | 0 to 3,212.75 V | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.583] |
| 65277 (0xFEFD) | Alternate Fuel #1 | 500 ms | 8 | 6 | Blower bypass valve position | 1 | 72 | 0.4 % | 0 | 0 to 100 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.584] |
| 65278 (0xFEFE) | Auxiliary Water Pump Pressure | 1 s | 8 | 6 | Auxiliary pump pressure | 1 | 73 | 16 kPa | 0 | 0 to 4,000 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.584] |
| 65243 (0xFEDB) | Engine Fluid Level/Pressure #2 | 0.5 s | 8 | 6 | Injector metering rail pressure | 3-4 | 157 | 1/256 MPa | 0 | 0 to 250.99609375 MPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.584] |
| 65214 (0xFEBE) | EEC4 | on request | 8 | 7 | Rated engine power | 1-2 | 166 | 0.5 kW | 0 | 0 to 32,127.5 kW | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.585] |
|  |  |  |  |  | Rated engine speed | 3-4 | 189 | 0.125 rpm | 0 | 0 to 8,031.875 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.585] |
| 61440 (0xF000) | ERC1 | 100 ms | 8 | 6 | Actual retarder percent torque | 2 | 520 | 1 % | -125 % | -125 to 125 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.587] |
| 65251 (0xFEE3) | Engine Configuration | on change of more than 10 % or every 5 s | 28 | 6 | Engine speed at idle, point 1 | 1-2 | 188 | 0.125 rpm | 0 | 0 to 8,031.875 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.591] |
|  |  |  |  |  | Reference engine torque | 20-21 | 544 | 1 N·m | 0 | 0 to 64,255 N·m | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.591] |

Further DDEC IV transmissions, without numeric SPN content in the table: Idle Shutdown 65252 (1 s, bit fields) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.569]; Time/Date 65254 (on request; seconds 0.25 s/bit, day 0.25 day/bit, year offset 1985) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.571]; Exhaust Port Temperature #1 to #4 (1 s, priority 7, 0.03125 °C/bit, -273 °C offset) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.580]; High Resolution Vehicle Distance 65217 (1 s, 5 m/bit) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.585]; Fan Drive 65213 (1 s, estimated percent fan speed 0.4 %/bit and fan drive state) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.586]; Software Identification 65242 (31 bytes, ASCII) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.588]; Component Identification 65259 (37 bytes, ASCII) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.589]; Retarder Configuration 65249 (19 bytes) [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.590].

### 4.2 Series 60 DDEC IV: J1939 messages received

| PGN | Label | Rate | Content used by DDEC IV | Source |
|---|---|---|---|---|
| 0 (PDU1, PS = destination) | TSC1 | 10 ms, priority 3 | Override control mode bits 2-1 (00 disabled, 01 speed, 10 torque, 11 speed/torque limit), priority bits 6-5, requested speed bytes 2-3 at 0.125 rpm/bit, requested torque byte 4 at 1 %/bit, -125 % offset | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.593] |
| 61442 (0xF002) | ETC1 | 10 ms, priority 3 | Shift in progress, driveline engaged, output shaft speed 0.125 rpm/bit, progressive shift and momentary overspeed commands | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.594] |
| 0xFE6F | Adaptive Cruise Control | 100 ms | ACC state; received only, never sent by the ECM | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.592] |

### 4.3 Series 60 DDEC IV: J1587 PIDs

DDEC IV transmits the PIDs below on MID 128, at the printed update rates, in packed messages; data are sent only for sources configured on the engine [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.527] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.528]. "Uns/SI" is unsigned 1 byte, "S/I" signed 2 bytes, "Uns/LI" unsigned 4 bytes, read against the J1587 PID blocks of section 3.2. Range is derived from the data length, signedness and resolution; J1587 uses the full raw range: PID 245 at 0.1 mi/bit spans 0 to 429 496 729.5 mi [src:pretty-j1587-software]. Status PIDs with bit fields (62, 65, 70, 71, 83, 85, 89, 121, 154, 155), the ASCII PIDs (162, 163, 233, 234, 237, 243), clock and date (251, 252) and anti-theft (222) are listed in [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.529] with formats on pages 534 to 556.

| PID | Parameter | Data bytes | Type (as printed) | Rate (as printed) | Resolution / bit | Range (derived) | Source |
|---|---|---|---|---|---|---|---|
| 18 | Extended range fuel pressure | 1 | Uns/SI | 1 time/s | 4 kPa | 0 to 1,020 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.532] |
| 19 | Extended range engine oil pressure | 1 | Uns/SI | 1 time/s | 4 kPa | 0 to 1,020 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.532] |
| 20 | Extended range coolant pressure | 1 | Uns/SI | 1 time/s | 2 kPa | 0 to 510 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.532] |
| 44 | Attention/warning indicator lamps status | 1 | — | 10 time/s, or 1 time/s when changing (as printed) | bit field | — | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.533] |
| 48 | Extended range barometric pressure | 1 | Uns/SI | 1 time/s | 0.6 kPa | 0 to 153 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.533] |
| 51 | Throttle position | 1 | Uns/SI | 5 time/s | 0.4 % | 0 to 102 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.533] |
| 52 | Engine intercooler temperature | 1 | Uns/SI | 1 time/s | 1 °F | 0 to 255 °F | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.533] |
| 68 | Torque limiting factor | 1 | Uns/SI | 1 time/s | 0.5 % | 0 to 127.5 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.534] |
| 72 | Blower bypass valve position | 1 | Uns/SI | 2 times/s | 0.4 % | 0 to 102 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.535] |
| 73 | Auxiliary water pump pressure | 1 | Uns/SI | 1 time/s | 2 psi | 0 to 510 psi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.535] |
| 74 | Vehicle speed set limit | 1 | Uns/SI | on request | 0.5 mph | 0 to 127.5 mph | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.535] |
| 81 | Exhaust back pressure | 1 | (not printed) | 0.1 times/s | 0.169 kPa | 0 to 43.095 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.535] |
| 84 | Vehicle speed | 1 | Uns/SI | 10 times/s | 0.5 mph | 0 to 127.5 mph | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.536] |
| 86 | Cruise control set speed | 1 | Uns/SI | 0.1 times/s; 5 times/s while changing | 0.5 mph | 0 to 127.5 mph | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.537] |
| 87 | Cruise control high set limit | 1 | Uns/SI | on request | 0.5 mph | 0 to 127.5 mph | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.537] |
| 88 | Cruise control low set limit | 1 | Uns/SI | on request | 0.5 mph | 0 to 127.5 mph | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.538] |
| 91 | Percent throttle | 1 | Uns/SI | 10 times/s | 0.4 % | 0 to 102 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.538] |
| 92 | Percent engine load | 1 | Uns/SI | 10 times/s | 0.5 % | 0 to 127.5 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.539] |
| 93 | Output torque | 1 | S/SI | 1 time/s | 20 lbf·ft | -2,560 to 2,540 lbf·ft | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.539] |
| 94 | Fuel delivery pressure | 1 | Uns/SI | 1 time/s | 0.5 psi | 0 to 127.5 psi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.539] |
| 95 | Fuel filter differential pressure | 1 | Uns/SI | 0.1 time/s | 0.25 psi | 0 to 63.75 psi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.539] |
| 98 | Engine oil level | 1 | Uns/SI | 0.1 time/s | 0.5 % | 0 to 127.5 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.539] |
| 99 | Oil filter differential pressure | 1 | Uns/SI | 0.1 time/s | 0.0625 psi | 0 to 15.9375 psi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.539] |
| 100 | Engine oil pressure | 1 | Uns/SI | 1 time/s | 0.5 psi | 0 to 127.5 psi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.539] |
| 101 | Crankcase pressure | 1 | Uns/SI | 1 time/s | 0.125 psi | 0 to 31.875 psi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.540] |
| 102 | Turbo boost pressure (gage) | 1 | Uns/SI | 2 times/s | 0.125 psig | 0 to 31.875 psig | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.540] |
| 103 | Turbo speed | 1 | Uns/SI | 1 time/s | 500 rpm | 0 to 127,500 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.540] |
| 105 | Intake manifold temperature | 1 | Uns/SI | 1 time/s | 1 °F | 0 to 255 °F | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.540] |
| 106 | Air inlet pressure | 1 | Uns/SI | 1 time/s | 0.25 psi | 0 to 63.75 psi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.540] |
| 107 | Air filter differential pressure | 1 | Uns/SI | 0.1 time/s | 0.2 inH2O | 0 to 51 inH2O | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.540] |
| 108 | Barometric pressure | 1 | Uns/SI | 1 time/s | 0.0625 psi | 0 to 15.9375 psi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.540] |
| 109 | Coolant pressure | 1 | Uns/SI | 1 time/s | 0.125 psi | 0 to 31.875 psi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.541] |
| 110 | Coolant temperature | 1 | Uns/SI | 1 time/s | 1 °F | 0 to 255 °F | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.541] |
| 111 | Coolant level | 1 | Uns/SI | 10 times/s | 0.5 % | 0 to 127.5 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.541] |
| 113 | Engine governor droop | 1 | Uns/SI | on request | 2 rpm | 0 to 510 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.541] |
| 122 | Engine retarder percent | 1 | Uns/SI | 1 time/s | 0.5 % | 0 to 127.5 % | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.542] |
| 153 | Crankcase pressure (high resolution) | 2 | S/I | 1 time/s | 0.0078125 kPa | -256 to 255.9921875 kPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.542] |
| 164 | Injection control pressure | 2 | Uns/I | 1 time/s | 1/256 MPa | 0 to 255.99609375 MPa | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.545] |
| 166 | Engine horsepower rating | 2 | Uns/I | on request | 1 bhp | 0 to 65,535 bhp | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.545] |
| 168 | Battery voltage | 2 | Uns/I | 1 time/s | 0.05 V | 0 to 3,276.75 V | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.545] |
| 171 | Ambient air temperature | 2 | S/I | 1 time/s | 0.25 °F | -8,192 to 8,191.75 °F | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.546] |
| 172 | Air inlet temperature | 2 | S/I | 1 time/s | 0.25 °F | -8,192 to 8,191.75 °F | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.546] |
| 173 | Exhaust temperature | 2 | S/I | 1 time/s | 0.25 °F | -8,192 to 8,191.75 °F | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.546] |
| 174 | Fuel temperature | 2 | S/I | 1 time/s | 0.25 °F | -8,192 to 8,191.75 °F | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.546] |
| 175 | Engine oil temperature | 2 | S/I | 1 time/s | 0.25 °F | -8,192 to 8,191.75 °F | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.546] |
| 182 | Trip fuel | 2 | Uns/I | 0.1 times/s | 0.125 gal | 0 to 8,191.875 gal | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.546] |
| 183 | Fuel rate | 2 | Uns/I | 5 times/s | 1/64 gal/h | 0 to 1,023.984375 gal/h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.546] |
| 184 | Instantaneous fuel economy | 2 | Uns/I | 5 times/s | 1/256 mpg | 0 to 255.99609375 mpg | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.547] |
| 185 | Average fuel economy | 2 | Uns/I | 0.1 times/s | 1/256 mpg | 0 to 255.99609375 mpg | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.547] |
| 187 | VSG set speed | 2 | Uns/I | 0.1 times/s; 5 times/s while changing | 0.25 rpm | 0 to 16,383.75 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.547] |
| 188 | Idle set speed | 2 | Uns/I | on request | 0.25 rpm | 0 to 16,383.75 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.547] |
| 189 | Rated engine speed | 2 | Uns/I | on request | 0.25 rpm | 0 to 16,383.75 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.547] |
| 190 | Engine speed | 2 | Uns/I | 10 times/s | 0.25 rpm | 0 to 16,383.75 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.547] |
| 191 | Transmission output shaft speed | 2 | Uns/I | 10 times/s | 0.25 rpm | 0 to 16,383.75 rpm | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.548] |
| 228 | Speed sensor calibration | n + 4 | Uns/LI | on request | 1 pulse/mi | 0 to 4,294,967,295 pulse/mi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.551] |
| 235 | Total idle hours | n + 4 | Uns/LI | on request | 0.05 h | 0 to 214,748,364.75 h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.552] |
| 236 | Total idle fuel used | n + 4 | Uns/LI | on request | 0.125 gal (printed "1/8 hours/Bit") | 0 to 536,870,911.875 gal | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.553] |
| 240 | Last customer calibration change hours | n + 4 | Uns/LI | on request | 0.05 h | 0 to 214,748,364.75 h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.553] |
| 244 | Trip miles | n + 4 | Uns/LI | 0.1 times/s | 0.1 mi | 0 to 429,496,729.5 mi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.554] |
| 245 | Total miles | n + 4 | Uns/LI | 0.1 times/s | 0.1 mi | 0 to 429,496,729.5 mi | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.554] |
| 247 | Total engine hours | n + 4 | Uns/LI | on request | 0.05 h | 0 to 214,748,364.75 h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.555] |
| 248 | Total VSG hours | n + 4 | Uns/LI | on request | 0.05 h | 0 to 214,748,364.75 h | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.555] |
| 249 | Total engine revolutions | n + 4 | Uns/SI (printed) | on request | 1,000 rev | 0 to 4,294,967,295,000 rev | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.555] |
| 250 | Total fuel used | n + 4 | Uns/LI | on request | 0.125 gal | 0 to 536,870,911.875 gal | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.556] |
| 404 (page 2: PID 255 then 148) | Turbo compressor temperature out | 2 | S/I | 1 times/s | 0.25 °F | -8,192 to 8,191.75 °F | [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.548] |

### 4.4 DT 466 EPA04

The diagnostic manual describes the links and their faults but lists no PGNs, SPNs or broadcast PIDs:

- CAN 1 carries, to the instrument panel: oil pressure gauge, engine oil temperature gauge, tachometer, speedometer, odometer/hourmeter, coolant temperature gauge, coolant level lamp, red and amber ENGINE lamps, fuel filter lamp, change oil message, cruise/PTO control, WAIT TO START lamp [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.352]. The ECM and the electronic system controller exchange cruise, driveline-disengagement, brake, A/C demand, remote pedal and PTO switch status on it [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.353]. There are no engine DTCs for CAN 1 [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.353].
- The ATA (J1708/J1587) link carries engine parameter data, DTC reading and clearing, and programming of the ECM and the injector drive module; the IDM uses it for programming only and sends no DTCs on it [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.65] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.314]. DTC 231 (SID 250, FMI 2) is set when the ECM cannot access the ATA link [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.314] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648].
- CAN 2 carries fuel volume, engine oil temperature and injection control pressure from ECM to IDM, and the EGR valve position command and feedback between ECM and EGR drive module [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.49] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.50]. The engine will not run without CAN 2 [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.377].

The DTC index maps each Navistar code to a J1587 PID or SID and FMI. Identifiers used:

| J1587 identifier | Circuits (as printed) | FMIs | Navistar DTCs | Source |
|---|---|---|---|---|
| PID 27 | AMS, EGR | 2, 4, 10 | 163, 346, 365 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648-650] |
| PID 71 | IST | 14 | 324 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.649] |
| PID 84 | VSS | 3, 4, 8 | 141, 142, 215 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647-648] |
| PID 91 | APS/IVS | 2, 3, 4, 7 | 131, 132, 133, 134 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647] |
| PID 94 | EFP | 0, 1, 3, 4 | 136, 137, 371, 372 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647-650] |
| PID 97 | WIF | 4 | 153 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| PID 100 | EOP, EWPS | 0, 1, 3, 4, 7 | 211, 212, 225, 313, 314 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648-649] |
| PID 102 | MAP | 2, 3, 4 | 121, 122, 123 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647] |
| PID 103 | AMS | 0 | 355 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650] |
| PID 105 | MAT | 3, 4 | 161, 162 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| PID 108 | BAP | 3, 4 | 151, 152 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| PID 110 | ECT, EWPS | 0, 1, 3, 4, 7, 14 | 114, 115, 316, 321, 322, 325 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647-649] |
| PID 111 | ECL, EWPS | 1, 2 | 236, 323 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648-649] |
| PID 118 (SID column printed 4 and 3, FMI printed N/A) | BCP | N/A | 126, 127 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647] |
| PID 121 | BCP, BSV | 0, 1, 11 | 247, 546, 547 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648-650] |
| PID 164 | ICP | 0, 1, 3, 4, 7, 10, 13 | 124, 125, 331, 332, 333, 334, 335 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647-649] |
| PID 168 | ECM PWR | 3, 4 | 112, 113 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647] |
| PID 171 | IAT | 3, 4 | 154, 155 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| PID 175 | EOT | 3, 4 | 311, 312 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| PID 190 | EWPS | 0 | 315 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.649] |
| SID 1 to 6 (injector, cylinder number) | INJ | 4, 5, 6 | 421-426, 431-436, 451-456 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650] |
| SID 21 | CMP | 2, 12 | 143, 145 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647] |
| SID 22 | ECM/IDM | 2, 8, 11, 12 | 551, 552, 553, 554 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650] |
| SID 27 | AMS, VGT | 2, 5, 6, 10, 11 | 261, 345, 353, 354, 361 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648-650] |
| SID 34 | AMS, EBP | 0, 3, 4, 7, 13 | 341, 342, 343, 344, 351 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.649] |
| SID 38 | IAH | 11 | 251 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| SID 39 | ECI | 11 | 267 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| SID 42 | IPR | 11 | 241 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| SID 55 | RSE | 11 | 256 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| SID 56 | EFAN | 11 | 246 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| SID 64 | CKP | 2, 12 | 146, 147 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647-648] |
| SID 146 | AMS | 7 | 368 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650] |
| SID 155 | ECM/IDM | 7 | 543 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650] |
| SID 221 | IDM | 3, 4 | 533, 534 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650] |
| SID 230 | APS/IVS | 11 | 135 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647] |
| SID 233 | IDM | 4 | 523 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650] |
| SID 240 | ECM | 2, 11, 13, 14 | 624, 631, 655, 661 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650-651] |
| SID 250 | ATA | 2 | 231 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.648] |
| SID 252 | ECM | 1, 13, 14 | 613, 614, 665 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650-651] |
| SID 253 | ECM | 0, 1, 13, 14 | 621, 622, 623, 664 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650-651] |
| SID 254 | ECM, IDM | 6, 8, 12 | 525, 626, 632 | [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.650-651] |

The MAP sensor (absolute pressure) reports its faults under PID 102, which J1587 data on DDEC IV define as turbo boost pressure, gauge [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.540] [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647]. Whether the DT 466 also broadcasts its manifold pressure on PID 102 and with which pressure reference is not stated.

### 4.5 PowerTech E 4045HF285, Level 16 ECU

CTM502 gives the DTC list as J1939 SPN.FMI but no PGN list, rates or source address. The operator's manual says the DG14 diagnostic gauge can "Add J1939 gage" and "Set engine source address", without values [src:deere-omrg37407-powertech-e-operators-manual-2018 p.49]. SPNs in the DTC list [src:deere-ctm502-level16-hpcr-2015 p.305]:

| SPN | Component (as printed, abridged) | FMIs listed | Source |
|---|---|---|---|
| 28, 29, 91 | Digital, secondary analog and primary analog throttle | 3, 4, 14 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 94 | Low pressure fuel | 3, 4, 17 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 97 | Water in fuel | 3, 4, 16 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 100 | Engine oil pressure | 1, 4, 18, 31 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 105 | Manifold air temperature | 0, 3, 4, 15, 16 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 107 | Air filter restriction switch | 0 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 108 | Barometric air pressure | 2 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 110 | Coolant temperature | 0, 3, 4, 15, 16 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 157 | Fuel rail pressure | 3, 4, 10, 17 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 158 | ECU power down | 17 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 174 | Fuel temperature | 0, 3, 4, 16 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 189 | Engine speed derate | 0 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 190 | Engine speed | 0, 16 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 611 | Injector shorted (system diagnostic code) | 3, 4 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 627 | Injector power supply / all injector circuits | 1, 18 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 629 | ECU EEPROM, boot block | 12, 13 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 636 | Camshaft position | 2, 5, 6, 8, 10 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 637 | Crankshaft position | 2, 5, 6, 7, 8, 10 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 651 to 656 | Injectors #1 to #6 | 2, 5, 6, 7, 13 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 676 | Cold start aid | 3, 5 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 898 | Engine speed CAN message | 9 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 970 | External shutdown switch | 31 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 1075 | Low pressure fuel pump | 5, 6 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 1109, 1110 | Approaching / active engine protection shutdown | 31 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 1136 | ECU temperature | 0, 16 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 1321 | Starter solenoid lockout relay | 5, 6, 30 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 1347 | Suction control valve; rail pressure actual vs desired | 3, 5, 7 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 1569 | Engine in power derate | 31 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 2000 | Incorrect ECU for application | 13 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 2023, 2071 | No CAN message from source address 23 / 71 | 9 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 3509, 3510, 3511 | Sensor supply #1 to #3 voltage | 3, 4 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |
| 569, 524037, 524223, 524225, 524235 | Machine functions (differential lock, MFWD, start protection bypass) | 2, 3, 4, 31 | [src:deere-ctm502-level16-hpcr-2015 p.305-307] |

CTM502 covers 4.5 L and 6.8 L engines; on the four-cylinder 4045 only injector SPNs 651 to 654 apply. SPN 1321 lists FMI 30, which the same manual defines as reserved for SAE assignment [src:deere-ctm502-level16-hpcr-2015 p.304] [src:deere-ctm502-level16-hpcr-2015 p.307].

## 5. Open-source definition files and their licences

| File | Licence | What it defines | Limits | Source |
|---|---|---|---|---|
| Open SAE J1939 `Enum_DM1_DM2.h`, `Enum_PGN.h` | MIT | SPN numbers with names (257 entries, up to SPN 582), FMI 0-21 and 31, PGN numbers | No length, resolution, offset or range. `PGN_ENGINE_HOURS_65253` is set to 0x00FE3F, which is wrong (65253 is 0xFEE5) | [src:open-sae-j1939-software] |
| pretty_j1939 bundled `J1939db.json` | Apache-2.0 package; each entry names its origin and licence: GPL-2.0-or-later (Wireshark), GPL-2.0 WITH Linux-syscall-note (kernel header), MIT (other decoders), or "Public Domain (Factual Standard Data)" for values taken from vendor manuals | 13 PGNs, 11 SPNs (84, 100, 110, 168, 174, 175, 190, 245, 513, 1214, 2848) with length, resolution, offset and units; the nine engine SPNs agree with DDEC IV's printed scaling | Full decoding needs a database built from the paid J1939 Digital Annex | [src:pretty-j1939-software] |
| TruckDevil `pgn_list.json`, `spn_list.json` | GPL-3.0 (repository) | PGN and SPN definitions | Origin of the data not stated in the repository | [src:truckdevil-software] |
| Wireshark `packet-j1939.c` | GPL-2.0-or-later | Source-address names, identifier fields, a few PGN names | No SPN decoding | [src:wireshark-packet-j1939-dissector] |
| python-can-j1939 | MIT | TP control bytes, timeouts, abort reasons, DM1/DM11/DM22 encoding | No SPN definitions | [src:python-can-j1939-software] |
| pretty_j1587 | MIT | Nothing bundled: it parses the user's own copies of the SAE J1587 and J1708 PDFs | Needs the paywalled standards | [src:pretty-j1587-software] |

No open DBC or JSON with a stated licence covers the full parameter set of section 4. The Cattron genset-controller manual prints SPN, PGN, byte position, gain, offset and range for SPNs 92, 100, 110, 168, 190, 247 and 513 [src:cattron-9m02-9252-dynagen-j1939-reference p.23]; it is copyrighted vendor documentation, usable as a cited reference, not as a redistributable file.

## 6. Client tools for datalink conformance tests

The simulator's encoder must be checked by a decoder that shares no code with it (docs/pitfalls.md). Candidates:

| Tool | Links | Licence | Status | Use in tests | Source |
|---|---|---|---|---|---|
| Linux kernel J1939 sockets (`CAN_J1939`) | J1939 | GPL-2.0 (kernel); documentation GPL-2.0 OR MIT | In mainline | Independent TP/ETP reassembly and address claiming over a virtual CAN interface; error codes for aborted sessions | [src:kernel-docs-networking-j1939] |
| can-utils: candump, canplayer, cangen, canbusload, j1939acd, j1939cat, j1939spy, j1939sr, testj1939 | J1939 | GPL-2.0-only (J1939 tools) | Last commit 2026-12 | Record and replay traffic; competing address claims with j1939acd; bus-load measurement | [src:linux-can-can-utils-software] |
| python-can-j1939 (`can-j1939`) | J1939 | MIT | Last commit 2026-02 | Scripted client: requests, address claim, TP (BAM and RTS/CTS), DM1 receive, DM11 and DM22 send | [src:python-can-j1939-software] |
| pretty_j1939 | J1939 | Apache-2.0 | Last commit 2026-04 | Decodes candump logs including TP reassembly and DM1; SPN decoding limited without the Digital Annex | [src:pretty-j1939-software] |
| AgIsoStack++ | J1939, ISO 11783 | MIT | Last commit 2026-12 | C++ client for DM1/DM2/DM3/DM11/DM13 and ETP | [src:agisostack-plus-plus-software] |
| Open SAE J1939 | J1939 | MIT | Last commit 2026-12 | Small C reference for DM1/DM2/DM3 and address claim; mind the defects in its record | [src:open-sae-j1939-software] |
| TruckDevil | J1939 | GPL-3.0 | Last commit 2026-09 | ECU discovery, reading and fuzzing over python-can, including a virtual CAN interface | [src:truckdevil-software] |
| Wireshark J1939 dissector | J1939 | GPL-2.0-or-later | Maintained in Wireshark | Visual check of identifiers and addresses in SocketCAN captures | [src:wireshark-packet-j1939-dissector] |
| pretty_j1587 | J1708/J1587 | MIT | Last change 2022 | Checksum, MID/PID/SID decoding; needs the user's SAE J1587 and J1708 PDFs | [src:pretty-j1587-software] |
| py-hv-networks | J1708, J1587, J1939 | GPL-3.0 | Last change 2020 | J1708/J1587 drivers for TruckDuck hardware; reference for framing | [src:py-hv-networks-software] |

No maintained open-source J1708/J1587 decoder ships PID definitions; a J1587 conformance test can check framing, checksum, timing and the PID 194 layout from public sources, and scaling only for the PIDs DDEC IV prints. Recorded J1939 traffic from real trucks in candump format is available for replay tests [src:csu-heavy-vehicle-can-data].

## 7. Not stated in any public source found

- J1939-71 definitions (length, resolution, offset, range, transmission rate) for SPNs not printed by DDEC IV, and SPN numbers above 582 except those in the Deere DTC list and the Cattron table. The J1939 Digital Annex is the source and is paid.
- J1939-21 transport timeouts (T1 to T4, Tr, Th) in the standard's own words; only library constants are public.
- DM1 transmission on change of state (in addition to the 1 s rate) and its minimum interval.
- Pressure reference (gauge or absolute) of J1939 SPNs 102 and 106 as broadcast by these engines.
- Source address, NAME and full PGN list of the DDEC IV ECM; whether a DDEC IV at the M915A3 software release sends any DM message.
- Any J1939 PGN or J1587 PID list for the DT 466 EPA04, its broadcast rates and source address, and the CAN 2 message set.
- The J1939 message set, rates and source address of the Deere Level 16 ECU.
- J1587 standard priorities and update periods per PID, apart from DDEC IV's own rates.

Searched: the stored DDC, Navistar and Deere manuals for J1939, J1587, J1708, PGN, SPN, DM1, source address and baud; Navistar electrical circuit diagrams; Deere operator's manual; web searches for OEM J1939 interface documents, open DBC files, and J1708/J1587 decoders.

A copy of SAE J1939-73 (SEP2006) is posted as a WP.29 informal document (WP.29-140-6) with an SAE notice limiting its use to WP.29 members; it was not used or stored.

## 8. Errors found in the sources

- DDEC IV prints PGN "57,008" for Stop Start Broadcast next to 0x00DF00; 0xDF00 is 57088 [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.600].
- DDEC IV Exhaust Port Temperature #1 is printed "65,185 (0x00FEA3)" with PDU specific 163; 0xFEA3 is 65187. Exhaust Port Temperature #3 is printed "65,186 (0x00FEA1)" with PDU specific 162; 0xFEA1 is 65185 [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.580] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.582].
- DDEC IV Idle Operation (65244) prints default priority 8; J1939 priorities run 0 to 7 [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.567] [src:kvaser-j1939-introduction].
- DDEC IV PID 236 prints "1/8 hours/Bit" for idle fuel used, PID 249 prints a 1-byte type for a 4-byte value, PID 155's format block is headed "154", and PID 245 calls its data "trip miles" [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.553] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.555] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.544] [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.554].
- DDEC IV PID 110 sensor range is printed 0 to 300 °F, beyond the 0 to 255 °F a 1-byte, 1 °F/bit PID can carry [src:ddc-7sa742-ddec-iv-application-installation-manual-2002 p.541].
- The DT 466 DTC index prints the engine brake control pressure codes 126 and 127 with values in the SID column and "N/A" as FMI [src:navistar-eges-270-1-dt466-dt570-ht570-diagnostic-manual p.647].
- Microchip AN1230's checksum example says "Adding 1 yields 99, so XXX should be 98"; the correct checksum is 98 [src:microchip-an1230-j1708-j1587-eusart p.4].
- The NMFTA course describes the TP.CM size field as "Big Endian or reverse byte order" while its own example `12 00` (18 bytes) is least significant byte first [src:nmfta-2022-heavy-vehicle-networking-j1939 p.63]; it also labels PID 92 as "PID 9C" [src:nmfta-2022-heavy-vehicle-networking-j1939 p.14].
- The Cattron table gives SPN 92 and SPN 513 a range of 0 to 125 %; with the printed scaling the data ranges are 0 to 250 % and -125 to 125 % [src:cattron-9m02-9252-dynagen-j1939-reference p.23].
