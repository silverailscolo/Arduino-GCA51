/**************************************************************************
   LocoGCA51 - Configurable Arduino LocoNet + RFID Module
   Copyright (C) 2016 Gerard Remmerswaal
   Copyright (C) 2025-2026 Egbert Broerse

   This program is free software: you can redistribute it and/or modify
   it under the terms of the GNU General Public License as published by
   the Free Software Foundation, either version 3 of the License, or
   (at your option) any later version.

   This program is distributed in the hope that it will be useful,
   but WITHOUT ANY WARRANTY; without even the implied warranty of
   MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
   GNU General Public License for more details.

   You should have received a copy of the GNU General Public License
   along with this program.  If not, see <http://www.gnu.org/licenses/>.
  ------------------------------------------------------------------------
  DESCRIPTION:
   The "heart" of the GCA51 is an Arduino Nano plugged into the PCB.
   This software uses two RFID readers to read RFID tags.
   The data from the tags are sent to Rocrail with LocoNet communication.
   On the GCA51 board, 8 extra inputs are available as inputs or outputs.
   Configuration is done through SV LocoNet protocol and can be configured
   from Rocrail (Programming->GCA->GCA50), from JMRI (LocoIO Tool) or
   - since version 152 - from the Serial Console over USB.
   With the SERIALCMD option set, configurable from the Serial Monitor.
  ------------------------------------------------------------------------
  NANO PIN ASSIGNMENT:
  0,1 -> Serial, used to debug and LocoNet Monitor (uncomment DEBUG)
  2,3 -> Addresses of max. 2 RFID readers, configurable I/O from 0 to 1
  7 -> LocoNet TX
  8 -> LocoNet RX
  4,5,6,9,10,11 -> N/A, Reserved for RFID communication
  12,13,A0,A1,A2,A3,A4,A5-> Configurable I/O from 8 to 15
  ------------------------------------------------------------------------
  CREDITS:
  * Based on MRRwA LocoNet libraries for Arduino - http://mrrwa.org/ and
  the LocoNet Monitor example.
  * The included rfid2ln lib was adapted from https://github.com/lmmeng/rfid2ln
  to compile in Arduino IDE.
  * Inspired on the GCA50 board from Peter Giling - http://www.phgiling.net/
  * Also inspired by the LocoShield from SPCoast - http://www.scuba.net/
  * Thanks also to Rocrail group - http://www.rocrail.org
  * Thanks to the LocoNet part of the code from Dani Guisado/ClubNCaldes
  ------------------------------------------------------------------------
  ISSUES:
  None
*************************************************************************/

#include "LocoNet.h"
#include <SPI.h>
#include <EEPROM.h>
// LocoIO functions from GCA51a included as extern, see below
#include "rfid2ln.h"
#include <MFRC522.h>
#include <Arduino.h>
#include <SerialCommand.h>

#define VERSION       152                      // 106 for GCA50a LocoIO (v148) functions, must be type int
#define DEBUG                                  // Uncomment this line to debug through the serial monitor
#define SERIAL_CMD                             // enable configuration over Serial Monitor
//#define JMRI4                                  // Uncomment this line to send Lissy IR messages instead of Lissy RFID-7
#define LN_TX_PIN       7                      // Arduino Pin used as LocoNet Tx; Rx Pin is always the ICP Pin
#define RST_PIN         6                      // Arduino Pin used as ResetPowerDownPin
#define SDA_1_PIN      10                      // The SDA_1 pin provides the Arduino with tag data from Reader 1
#define SDA_2_PIN       9                      // The SDA_2 pin provides the Arduino with tag data from Reader 2
#define LocoLED         4                      // LocoLED lights up when there is LocoNet communication
#define LocoLED_wait  200                      // LocoLED is always on for 200 msec
#define PulseTime     300                      // PulseTime for all the Pulse Outputs in msec. - TODO board config SV0 bit y
#define WaitTime      500                      // Wait Time for all block Inputs in msec.
#define FlashTime     250                      // Frequency of flasher - TODO board config SV0 bit x
#define INFORMATPOWERON

//#define ELEMENTCOUNT(x) (sizeof(x) / sizeof(int)) // (sizeof(x[0]) / sizeof(int)  // function for cnfg lookup

boolean bSerialOk = false;
uint8_t ucBoardAddrHi = 1;                     // board address high; always 1 because GCA51 has no room for high byte in RFID-7 message
uint8_t ucBoardAddrLo = 88;                    // board address low; default 88

LocoNetSystemVariableClass sv;
lnMsg *LnPacket;                               // pointer to lnMsg

//uint8_t NR_OF_RFID_PORTS = 2;                // GCA51, same as default set in rfid2ln lib, override here for future new hardware?
MFRC522 mfrc522[NR_OF_RFID_PORTS];
unsigned long resetUid[NR_OF_RFID_PORTS];      // stores the timestamp when the old UID from Reader[i] was stored

lnMsg SendPacketSensor[LN_BUFF_LEN];           // SendPacketSensor is a uint8_t data[16] array. Must set bounds in Arduino 1.8.19

uint8_t uiLnSendCheckSumIdx = 13;
#ifdef JMRI4
uint8_t uiLnSendLength = 8;  // 8 bytes legacy LISSY IR format
#else
uint8_t uiLnSendLength = 14; // 14 bytes RFID-7 as in v150
#endif
uint8_t uiLnSendMsbIdx = 12;
uint8_t uiStartChkSen;

uint8_t oldUid[NR_OF_RFID_PORTS][UID_LEN];     // 7 bytes of information from the previous tag seen by each RFID Reader

byte mfrc522Cs[] = {SDA_1_PIN, SDA_2_PIN};

uint8_t uiBufWrIdx = 0;
uint8_t uiBufRdIdx = 0;
uint8_t uiBufCnt = 0;

boolean bUpdateOutputs = false; // TODO update from SV0 bit?

uint8_t uiRfidPort;

uint8_t uiNrEmptyReads[NR_OF_RFID_PORTS];
boolean bSensorActive[NR_OF_RFID_PORTS];

uint8_t uiActReaders = 0;
uint8_t uiFirstReaderIdx = 0;

// Arduino Nano pin assignment to each of the 8 free ports
// Actually the Arduino has only 14 digital IO (0 till 13). You can however use the analog inputs 0 - 5 also as digital IO.
// To change Analog input 0 to a digital IO you should use pin number 14 ==>  pinMode (14, OUTPUT);
// The second Analog input will give you pinMode 15 etc. The GCA185 board uses all the available IO pins in this way.
// To connect two RFID-RC522 sensors to the GCA185/GCA51, you need the Arduino pin numbers 2, 10, 11, 12 and 13, so you cannot use these pins for another purpose.
// The LocoNet pins, needed for the communication, are the Arduino Nano pin numbers 7 and 8

byte pinMap[8] = {14, 15, 16, 17, 18, 19, 2, 3}; // The analog inputs are used as digital I/O and that is why the names of these ports are changed.
// So, A0 == D14,  A1 == D15,  A2 == D16, ....A7 == D21. 2 and 3 are D2 and D3. These two I/O use INT0 and INT1
uint16_t softwareAddress[16]; // composite software address of all the hardware ports (3-8 not used on GCA51, set to 255)
volatile byte IO_status[8] = {0, 0, 0, 0, 0, 0, 0, 0}; // holds the last I/O status. '1' means port is Active. '0' means port is Inactive
byte output_state[8] = {0, 0, 0, 0, 0, 0, 0, 0}; // holds current state of outputs, used in blinking function

// 3 bytes defining a pin behavior and software address of the hardware ports ( http://wiki.rocrail.net/doku.php?id=loconet-io-en )
struct PIN_CFG
{
  uint8_t cnfg;
  uint8_t value1;
  uint8_t value2;
};

// Memory map exchanged with SV read and write commands ( http://wiki.rocrail.net/doku.php?id=lnsv-en )
struct SV_TABLE
{
  uint8_t board_cnfg;
  uint8_t addr_low;
  uint8_t addr_high;
  PIN_CFG pincfg[16];                   // pincfg[16] has all the hardware/software settings of the 8 I/O ports: cnfg, value1, value2
};

union SV_DATA                           // Union to access the data with the struct or by index
{
  SV_TABLE svt;
  uint8_t data[100];
};
SV_DATA svtable;                        // Union declaration svtable

const uint8_t rfidOptions[2] = {27, 31};

const uint8_t configCodes[16] = {15,23,27,31,91,39,47,55,128,129,136,140,144,145,192,208}; // backup for configOptions lookup, requires more mem

// next info would be nice but memory hog

//typedef struct CNFG_OPTIONS
//{
//  uint8_t code;
//  char *description;                    // max length of description = 3 in getConfig(i)
//};

//const PROGMEM CNFG_OPTIONS configOptions[16] = {
// inputs:
//  {0, "un"},            // [0] unused
//  {15, "tg"},           // [1] toggle
//  {23, "t"},            // [2] single contact "normal" turnout feedback
//  {27, "bld"},          // [7] block delayed
//  {31, "bl"},           // [3] block
//  {39, "bti"},          // [4] button indirect
//  {47, "bt"},           // [5] button
//  {55, "t2c"},          // [6] 2 contacts turnout feedback, for 2: .value2 bits 4-7 = 3
// outputs (bit 7 == 1)
//  {128, "off"},         // [8] for 1: .value2 bits 4-7 (JMRI HDL LocoIO Value2A) = 1
//  {129, "on"},          // [9] for 2: .value2 bits 4-7 = 3
//  {136, "pls"},         // [10] pulse soft reset
//  {140, "plh"},         // [11] pulse hard reset
//  {144, "ofx"},         // [12] off, flashing
//  {145, "onx"},         // [13] on, flashing
//  {192, "bl"},          // [14] block
//  {208, "bl x"},        // [15] block flashing
//};

// Timers for each input that is configured as "delayed"
// inputs defined as "delayed" will keep the signal high at least 2 seconds (why 2s? LocoIO docs says: 1-2*blinkDuration)
unsigned long inpTimer[16];            // block delay per cnfg port
uint8_t blinkRate = 0;                 // default board setting for blinking rate of output ports
uint16_t blinkDuration = 1000;
unsigned long startBlinkMillis = 0;      // use the same time for all LED flashes to keep them synchronized
byte blinkState[8];

// other board config options
boolean alternateMode = false;
boolean portRefresh = false;          // TODO send update of all input states when SV0 is written

// functions common with GCA51a LocoIO are in GCA51Func.cpp
// extern boolean processPeerPacket();
// extern void sendPeerPacket(uint8_t p0, uint8_t p1, uint8_t p2); // added LocoLED blink, so must override GCA50a method
// extern void notifySwitchRequest(uint16_t Address, uint8_t Output, uint8_t Direction); // idem

MFRC522::MIFARE_Key key;

#ifdef SERIAL_CMD
  SerialCommand SCmd;  // The SerialCommand object
#endif
// ********************************** Utility methods ***************************************

/*********************************************************************************
    Purpose: signal LocoNet activity on Nano
    Turn LocoLED on  when LocoNet communication starts
    Turn LocoLED off when the waiting time has elapsed
 *********************************************************************************/
void LocoNet_communication(byte on_off)
{
  static unsigned long LED_on_off;

  if (on_off == 1)                        // LocoLED is off
  {
    digitalWrite (LocoLED, HIGH);         // to signal LocoNet communication has started, turn on LocoLED
    LED_on_off = millis();                // remember start time
  }

  if ((LED_on_off + LocoLED_wait) < millis())  // if the wait time has expired
  {
    LED_on_off = 0;
    digitalWrite (LocoLED, LOW);               // turn off LocoLED
  }
}

/*********************************************************************************
    Purpose: calculate the software addresses and store them in global variable softwareAddress[16]

    Compare to GCA50a myAddress[],renamed to softwareAddress[] since v1.07 2025
 *********************************************************************************/
void CalculateAddress()
{
  uint8_t n; // used for lookup
  byte odd_even;

  // RFID ports
  for (n = 0; n < 2; n++)
  {
    if ((svtable.svt.pincfg[n].cnfg == rfidOptions[0]) || (svtable.svt.pincfg[n].cnfg == rfidOptions[1]))
      // declared as input, active low: see configOptions[] for descriptions
    {
      if (bitRead (svtable.svt.pincfg[n].value2, 5)) odd_even = 2; // bitread for bit 5 in SV5, SV8, SV11, SV14 etc.
      else odd_even = 1;
      softwareAddress[n] = (((svtable.svt.pincfg[n].value2 & 0x0F) << 8 ) + (svtable.svt.pincfg[n].value1 << 1 ) + odd_even);
      // Calculate software address of port. Eg. for Port 1 .value1 == SV4 and .value2 == SV5
      // (SV5 & 0x0F) << 8 == high byte + SV4 << 1 == low byte + odd_even == software-address of the hardware-port
      Serial.print(F("- RFID Reader [RC522-")); Serial.print (n + 1); Serial.print(F("] input, address: ")); Serial.print(softwareAddress[n], DEC);
      Serial.print(F(" (cfg: ")); Serial.print(svtable.svt.pincfg[n].cnfg);
      // Serial.print(F(" "));
      // Serial.print(getConfig(svtable.svt.pincfg[n].cnfg)); // adds pin config description - TODO fix, doesn't return correct char[]
      Serial.println(F(")"));
    } else {
      Serial.print(F("- RFID Reader port")); Serial.print (n); Serial.print(F(" should be configured as Input - Block Detector - Active Low (- Delayed optional). Skipping. Err: config=")); Serial.println(svtable.svt.pincfg[n].cnfg);
    }
  }

  // GCA51 ports 2-7 not available
  for (n = 2; n < 8; n++)
  {
    softwareAddress[n] = 255;
    Serial.print(F("- Port ")); Serial.print(n); Serial.println(F(" N/A"));
  }

  // I/O ports 8-15
  for (n = 8; n < 16; n++)
  {
    // validate
    if (isValidConfig(svtable.svt.pincfg[n].cnfg))
    //if (findConfig(svtable.svt.pincfg[n].cnfg) != -1) // read error? unexpected value for uint8_t, replace by 255?
    {
      if (!bitRead(svtable.svt.pincfg[n].cnfg, 7)) // configured as inputs, active low
      {
        if (bitRead (svtable.svt.pincfg[n].value2, 5)) odd_even = 2; // bitRead for bit 5 in SV5, SV8, SV11, SV14 etc.
        else odd_even = 1;

        softwareAddress[n] = (((svtable.svt.pincfg[n].value2 & 0x0F) << 8 ) + (svtable.svt.pincfg[n].value1 << 1 ) + odd_even); // Calculate software address of port. For Port 1 .value1 == SV4 and .value2 == SV5
        // (SV5 & 0x0F) << 8 == high byte + SV4 << 1 == low byte + odd_even == software-address of the hardware-port
        Serial.print(F("- Port ")); Serial.print(n); Serial.print(F(" [H")); Serial.print (n - 7); Serial.print(F("] input, address: ")); Serial.print(softwareAddress[n], DEC);
        Serial.print(F(" (cfg: "));
        Serial.print(svtable.svt.pincfg[n].cnfg);
        // Serial.print(F(" "));
        // Serial.print(getConfig(svtable.svt.pincfg[n].cnfg)); // adds pin config description - TODO fix
        Serial.println(F(")"));
      }
      else if (bitRead(svtable.svt.pincfg[n].cnfg, 7)) // configured as outputs
      {
        softwareAddress[n] = (((svtable.svt.pincfg[n].value2 & 0x0F) << 8 ) + (svtable.svt.pincfg[n].value1) + 1);
        // Calculate software address of the port. E.g. for Port 1 .value1 == SV4 and .value2 == SV5
        Serial.print ("- Port "); Serial.print (n); Serial.print (" [H"); Serial.print(n - 7); Serial.print(F("] output, address: ")); Serial.print(softwareAddress[n], DEC);
        Serial.print(F(" (cfg: "));
        Serial.print(svtable.svt.pincfg[n].cnfg);
        // Serial.print(F(" "));
        // Serial.print(getConfig(svtable.svt.pincfg[n].cnfg)); // adds pin config description - TODO fix
        // add no. 1/2 output pair = .value2 bits 4-7
        int logic = svtable.svt.pincfg[n].value2 & 0xF0;
        if (logic == 3)
        {
          Serial.print(F(" 2 "));
        }
        else if (logic == 1)
        {
          Serial.print(F(" 1 "));
        }
        Serial.println(F(")"));
      }
    }
    else
    {
      Serial.print ("Port"); Serial.print (n); Serial.print(F(" has an unknown setting. Err: cnfg=")); Serial.println(svtable.svt.pincfg[n].cnfg);
    }
  }
}

/***************************************************************************************************************************
  Purpose: assign interrupts to input pins
  This function is the last function called in the setup() routine, after all IO's have their function: input or output.
  Only the inputs will get assigned an interrupt
****************************************************************************************************************************/
void InitialiseInterrupt()
{
  int n;
  cli();                    // turn off interrupts while messing with their settings
  PCICR = 0x02;             // PCIE1 interrupt is enabled for pin group A0 .. A7

  for (n = 8; n < 14; n++)  // only inputs should give an interrupt. Select A0..A5
  {
    if (!bitRead(svtable.svt.pincfg[n].cnfg, 7))        // I/O port is an input
      bitWrite (PCMSK1, n - 8, 1);                      // interrupts on pins A0 .. A5
  }

  if (bitRead(svtable.svt.pincfg[14].cnfg, 7) == 0) bitWrite (EIMSK, 0, 1);  // if D2 is an input ==> enable INT0
  if (bitRead(svtable.svt.pincfg[15].cnfg, 7) == 0) bitWrite (EIMSK, 1, 1);  // if D3 is an input ==> enable INT1

  EICRA  = 0b00001010;      // D2 INT0 on falling Edge.    D3 INT1 on falling Edge.
  sei();                    // turn interrupts back on
}

ISR(INT0_vect)              // ISR(INT0_vect) only reacts on a descending edge at the input
{
  IO_status[6] = 1;
}       //Serial.println(F("D2"));}

ISR(INT1_vect)              // ISR(INT1_vect) only reacts on a descending edge at the input
{
  IO_status[7] = 1;
}       //Serial.println(F("D3"));}

ISR(PCINT1_vect)            // Interrupt service routine. Every single PCINT8..14 (=ADC0..5) change will generate an interrupt: but this will always be the same interrupt routine
{
  if (digitalRead(A0) == 0)  IO_status[0] = 1;  //Serial.println(F("A0"));
  if (digitalRead(A1) == 0)  IO_status[1] = 1;  //Serial.println(F("A1"));
  if (digitalRead(A2) == 0)  IO_status[2] = 1;  //Serial.println(F("A2");
  if (digitalRead(A3) == 0)  IO_status[3] = 1;  //Serial.println(F("A3"));
  if (digitalRead(A4) == 0)  IO_status[4] = 1;  //Serial.println(F("A4"));
  if (digitalRead(A5) == 0)  IO_status[5] = 1;  //Serial.println(F("A5"));
}

/***************************************************************************************************************************
  Purpose: to search a list of operators for a match on the target operator
  Parameter list :
  char target     the pin config key to find
  Return value :
  int             the index for a match, -1 no match
****************************************************************************************************************************/
//int findConfig(int target)
//{
//  uint8_t i;
//  for (i = 0; i < ELEMENTCOUNT(configOptions); i++)
//  {
//    if (configOptions[i].code == target)
//    {
//      return i;
//    }
//  }
//  return -1;
//}

/***************************************************************************************************************************
  Purpose: Display the config description for a pin (on Serial Monitor)
***********************/
//char *getConfig(int pin)
//{
//  const char *desc = (char*) malloc (3);  // 3 char max descr
//  if (findConfig(svtable.svt.pincfg[pin].cnfg) != -1) {
//    strcpy(desc, configOptions[uint8_t(svtable.svt.pincfg[pin].cnfg)].description);
//    return desc;
//  } else {
//    return ("not found");
//  }
//  free(desc);
//}

boolean isValidConfig(int code) {
  for (int i = 0; i < sizeof(configCodes); i++) {
      if (configCodes[i] == code) {
          return true;
      }
    }
  return false;
}
 
/***************************************************************************************************************************
  Callbacks for SerialCommand prompts
****************************************************************************************************************************/
#ifdef SERIAL_CMD

void turnOn()
{
  uint8_t s_port;
  char *arg;
  arg = SCmd.next();    // Get the next argument from the SerialCommand object buffer
  if (arg != NULL)      // As long as it exists, take it
  {
    s_port = atoi(arg);  // convert char string to int
    if (s_port > 7 && s_port < 16)
    {
        if (bitRead(svtable.svt.pincfg[s_port].cnfg, 7))  // only set outputs
        {
            digitalWrite(pinMap[s_port - 8], HIGH);
            output_state[s_port - 8] = 1;
            Serial.print(F("Turned on port "));
            Serial.println(s_port);
        }
        else {
            Serial.print(F("Can't set port "));
            Serial.print(s_port);
            Serial.print(F(" because it is an input."));
        }
    } else {
        Serial.println(F("Enter a port number from 8 to 15"));
    }
  }
  else {
      Serial.println(F("LED on"));
      digitalWrite(LocoLED, HIGH);
  }
}

void turnOff()
{
  uint8_t s_port;
  char *arg;
  arg = SCmd.next();    // Get the next argument from the SerialCommand object buffer
  if (arg != NULL)      // As long as it exists, take it
  {
    s_port = atoi(arg);  // convert char string to int
    if (s_port > 7 && s_port < 16)/**************************************************************************
                                     LocoGCA51 - Configurable Arduino LocoNet + RFID Module
                                     Copyright (C) 2016 Gerard Remmerswaal
                                     Copyright (C) 2025-2026 Egbert Broerse

                                     This program is free software: you can redistribute it and/or modify
                                     it under the terms of the GNU General Public License as published by
                                     the Free Software Foundation, either version 3 of the License, or
                                     (at your option) any later version.

                                     This program is distributed in the hope that it will be useful,
                                     but WITHOUT ANY WARRANTY; without even the implied warranty of
                                     MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
                                     GNU General Public License for more details.

                                     You should have received a copy of the GNU General Public License
                                     along with this program.  If not, see <http://www.gnu.org/licenses/>.
                                    ------------------------------------------------------------------------
                                    DESCRIPTION:
                                     The "heart" of the GCA51 is an Arduino Nano plugged into the PCB.
                                     This software uses two RFID readers to read RFID tags.
                                     The data from the tags are sent to Rocrail with LocoNet communication.
                                     On the GCA51 board, 8 extra inputs are available as inputs or outputs.
                                     Configuration is done through SV LocoNet protocol and can be configured
                                     from Rocrail (Programming->GCA->GCA50), from JMRI (LocoIO Tool) or
                                     - since version 152 - from the Serial Console over USB.
                                     With the SERIALCMD option set, configurable from the Serial Monitor.
                                    ------------------------------------------------------------------------
                                    NANO PIN ASSIGNMENT:
                                    0,1 -> Serial, used to debug and LocoNet Monitor (uncomment DEBUG)
                                    2,3 -> Addresses of max. 2 RFID readers, configurable I/O from 0 to 1
                                    7 -> LocoNet TX
                                    8 -> LocoNet RX
                                    4,5,6,9,10,11 -> N/A, Reserved for RFID communication
                                    12,13,A0,A1,A2,A3,A4,A5-> Configurable I/O from 8 to 15
                                    ------------------------------------------------------------------------
                                    CREDITS:
                                    * Based on MRRwA LocoNet libraries for Arduino - http://mrrwa.org/ and
                                    the LocoNet Monitor example.
                                    * The included rfid2ln lib was adapted from https://github.com/lmmeng/rfid2ln
                                    to compile in Arduino IDE.
                                    * Inspired on the GCA50 board from Peter Giling - http://www.phgiling.net/
                                    * Also inspired by the LocoShield from SPCoast - http://www.scuba.net/
                                    * Thanks also to Rocrail group - http://www.rocrail.org
                                    * Thanks to the LocoNet part of the code from Dani Guisado/ClubNCaldes
                                    ------------------------------------------------------------------------
                                    ISSUES:
                                    None
                                  *************************************************************************/

                                  #include "LocoNet.h"
                                  #include <SPI.h>
                                  #include <EEPROM.h>
                                  // LocoIO functions from GCA51a included as extern, see below
                                  #include "rfid2ln.h"
                                  #include <MFRC522.h>
                                  #include <Arduino.h>
                                  #include <SerialCommand.h>

                                  #define VERSION       152                      // 106 for GCA50a LocoIO (v148) functions, must be type int
                                  #define DEBUG                                  // Uncomment this line to debug through the serial monitor
                                  #define SERIAL_CMD                             // enable configuration over Serial Monitor
                                  //#define JMRI4                                  // Uncomment this line to send Lissy IR messages instead of Lissy RFID-7
                                  #define LN_TX_PIN       7                      // Arduino Pin used as LocoNet Tx; Rx Pin is always the ICP Pin
                                  #define RST_PIN         6                      // Arduino Pin used as ResetPowerDownPin
                                  #define SDA_1_PIN      10                      // The SDA_1 pin provides the Arduino with tag data from Reader 1
                                  #define SDA_2_PIN       9                      // The SDA_2 pin provides the Arduino with tag data from Reader 2
                                  #define LocoLED         4                      // LocoLED lights up when there is LocoNet communication
                                  #define LocoLED_wait  200                      // LocoLED is always on for 200 msec
                                  #define PulseTime     300                      // PulseTime for all the Pulse Outputs in msec. - TODO board config SV0 bit y
                                  #define WaitTime      500                      // Wait Time for all block Inputs in msec.
                                  #define FlashTime     250                      // Frequency of flasher - TODO board config SV0 bit x
                                  #define INFORMATPOWERON

                                  //#define ELEMENTCOUNT(x) (sizeof(x) / sizeof(int)) // (sizeof(x[0]) / sizeof(int)  // function for cnfg lookup

                                  boolean bSerialOk = false;
                                  uint8_t ucBoardAddrHi = 1;                     // board address high; always 1 because GCA51 has no room for high byte in RFID-7 message
                                  uint8_t ucBoardAddrLo = 88;                    // board address low; default 88

                                  LocoNetSystemVariableClass sv;
                                  lnMsg *LnPacket;                               // pointer to lnMsg

                                  //uint8_t NR_OF_RFID_PORTS = 2;                // GCA51, same as default set in rfid2ln lib, override here for future new hardware?
                                  MFRC522 mfrc522[NR_OF_RFID_PORTS];
                                  unsigned long resetUid[NR_OF_RFID_PORTS];      // stores the timestamp when the old UID from Reader[i] was stored

                                  lnMsg SendPacketSensor[LN_BUFF_LEN];           // SendPacketSensor is a uint8_t data[16] array. Must set bounds in Arduino 1.8.19

                                  uint8_t uiLnSendCheckSumIdx = 13;
                                  #ifdef JMRI4
                                  uint8_t uiLnSendLength = 8;  // 8 bytes legacy LISSY IR format
                                  #else
                                  uint8_t uiLnSendLength = 14; // 14 bytes RFID-7 as in v150
                                  #endif
                                  uint8_t uiLnSendMsbIdx = 12;
                                  uint8_t uiStartChkSen;

                                  uint8_t oldUid[NR_OF_RFID_PORTS][UID_LEN];     // 7 bytes of information from the previous tag seen by each RFID Reader

                                  byte mfrc522Cs[] = {SDA_1_PIN, SDA_2_PIN};

                                  uint8_t uiBufWrIdx = 0;
                                  uint8_t uiBufRdIdx = 0;
                                  uint8_t uiBufCnt = 0;

                                  boolean bUpdateOutputs = false; // TODO update from SV0 bit?

                                  uint8_t uiRfidPort;

                                  uint8_t uiNrEmptyReads[NR_OF_RFID_PORTS];
                                  boolean bSensorActive[NR_OF_RFID_PORTS];

                                  uint8_t uiActReaders = 0;
                                  uint8_t uiFirstReaderIdx = 0;

                                  // Arduino Nano pin assignment to each of the 8 free ports
                                  // Actually the Arduino has only 14 digital IO (0 till 13). You can however use the analog inputs 0 - 5 also as digital IO.
                                  // To change Analog input 0 to a digital IO you should use pin number 14 ==>  pinMode (14, OUTPUT);
                                  // The second Analog input will give you pinMode 15 etc. The GCA185 board uses all the available IO pins in this way.
                                  // To connect two RFID-RC522 sensors to the GCA185/GCA51, you need the Arduino pin numbers 2, 10, 11, 12 and 13, so you cannot use these pins for another purpose.
                                  // The LocoNet pins, needed for the communication, are the Arduino Nano pin numbers 7 and 8

                                  byte pinMap[8] = {14, 15, 16, 17, 18, 19, 2, 3}; // The analog inputs are used as digital I/O and that is why the names of these ports are changed.
                                  // So, A0 == D14,  A1 == D15,  A2 == D16, ....A7 == D21. 2 and 3 are D2 and D3. These two I/O use INT0 and INT1
                                  uint16_t softwareAddress[16]; // composite software address of all the hardware ports (3-8 not used on GCA51, set to 255)
                                  volatile byte IO_status[8] = {0, 0, 0, 0, 0, 0, 0, 0}; // holds the last I/O status. '1' means port is Active. '0' means port is Inactive
                                  byte output_state[8] = {0, 0, 0, 0, 0, 0, 0, 0}; // holds current state of outputs, used in blinking function

                                  // 3 bytes defining a pin behavior and software address of the hardware ports ( http://wiki.rocrail.net/doku.php?id=loconet-io-en )
                                  struct PIN_CFG
                                  {
                                    uint8_t cnfg;
                                    uint8_t value1;
                                    uint8_t value2;
                                  };

                                  // Memory map exchanged with SV read and write commands ( http://wiki.rocrail.net/doku.php?id=lnsv-en )
                                  struct SV_TABLE
                                  {
                                    uint8_t board_cnfg;
                                    uint8_t addr_low;
                                    uint8_t addr_high;
                                    PIN_CFG pincfg[16];                   // pincfg[16] has all the hardware/software settings of the 8 I/O ports: cnfg, value1, value2
                                  };

                                  union SV_DATA                           // Union to access the data with the struct or by index
                                  {
                                    SV_TABLE svt;
                                    uint8_t data[100];
                                  };
                                  SV_DATA svtable;                        // Union declaration svtable

                                  const uint8_t rfidOptions[2] = {27, 31};

                                  const uint8_t configCodes[16] = {15,23,27,31,91,39,47,55,128,129,136,140,144,145,192,208}; // backup for configOptions lookup, requires more mem

                                  // next info would be nice but memory hog

                                  //typedef struct CNFG_OPTIONS
                                  //{
                                  //  uint8_t code;
                                  //  char *description;                    // max length of description = 3 in getConfig(i)
                                  //};

                                  //const PROGMEM CNFG_OPTIONS configOptions[16] = {
                                  // inputs:
                                  //  {0, "un"},            // [0] unused
                                  //  {15, "tg"},           // [1] toggle
                                  //  {23, "t"},            // [2] single contact "normal" turnout feedback
                                  //  {27, "bld"},          // [7] block delayed
                                  //  {31, "bl"},           // [3] block
                                  //  {39, "bti"},          // [4] button indirect
                                  //  {47, "bt"},           // [5] button
                                  //  {55, "t2c"},          // [6] 2 contacts turnout feedback, for 2: .value2 bits 4-7 = 3
                                  // outputs (bit 7 == 1)
                                  //  {128, "off"},         // [8] for 1: .value2 bits 4-7 (JMRI HDL LocoIO Value2A) = 1
                                  //  {129, "on"},          // [9] for 2: .value2 bits 4-7 = 3
                                  //  {136, "pls"},         // [10] pulse soft reset
                                  //  {140, "plh"},         // [11] pulse hard reset
                                  //  {144, "ofx"},         // [12] off, flashing
                                  //  {145, "onx"},         // [13] on, flashing
                                  //  {192, "bl"},          // [14] block
                                  //  {208, "bl x"},        // [15] block flashing
                                  //};

                                  // Timers for each input that is configured as "delayed"
                                  // inputs defined as "delayed" will keep the signal high at least 2 seconds (why 2s? LocoIO docs says: 1-2*blinkDuration)
                                  unsigned long inpTimer[16];            // block delay per cnfg port
                                  uint8_t blinkRate = 0;                 // default board setting for blinking rate of output ports
                                  uint16_t blinkDuration = 1000;
                                  unsigned long startBlinkMillis = 0;      // use the same time for all LED flashes to keep them synchronized
                                  byte blinkState[8];

                                  // other board config options
                                  boolean alternateMode = false;
                                  boolean portRefresh = false;          // TODO send update of all input states when SV0 is written

                                  // functions common with GCA51a LocoIO are in GCA51Func.cpp
                                  // extern boolean processPeerPacket();
                                  // extern void sendPeerPacket(uint8_t p0, uint8_t p1, uint8_t p2); // added LocoLED blink, so must override GCA50a method
                                  // extern void notifySwitchRequest(uint16_t Address, uint8_t Output, uint8_t Direction); // idem

                                  MFRC522::MIFARE_Key key;

                                  #ifdef SERIAL_CMD
                                    SerialCommand SCmd;  // The SerialCommand object
                                  #endif
                                  // ********************************** Utility methods ***************************************

                                  /*********************************************************************************
                                      Purpose: signal LocoNet activity on Nano
                                      Turn LocoLED on  when LocoNet communication starts
                                      Turn LocoLED off when the waiting time has elapsed
                                   *********************************************************************************/
                                  void LocoNet_communication(byte on_off)
                                  {
                                    static unsigned long LED_on_off;

                                    if (on_off == 1)                        // LocoLED is off
                                    {
                                      digitalWrite (LocoLED, HIGH);         // to signal LocoNet communication has started, turn on LocoLED
                                      LED_on_off = millis();                // remember start time
                                    }

                                    if ((LED_on_off + LocoLED_wait) < millis())  // if the wait time has expired
                                    {
                                      LED_on_off = 0;
                                      digitalWrite (LocoLED, LOW);               // turn off LocoLED
                                    }
                                  }

                                  /*********************************************************************************
                                      Purpose: calculate the software addresses and store them in global variable softwareAddress[16]

                                      Compare to GCA50a myAddress[],renamed to softwareAddress[] since v1.07 2025
                                   *********************************************************************************/
                                  void CalculateAddress()
                                  {
                                    uint8_t n; // used for lookup
                                    byte odd_even;

                                    // RFID ports
                                    for (n = 0; n < 2; n++)
                                    {
                                      if ((svtable.svt.pincfg[n].cnfg == rfidOptions[0]) || (svtable.svt.pincfg[n].cnfg == rfidOptions[1]))
                                        // declared as input, active low: see configOptions[] for descriptions
                                      {
                                        if (bitRead (svtable.svt.pincfg[n].value2, 5)) odd_even = 2; // bitread for bit 5 in SV5, SV8, SV11, SV14 etc.
                                        else odd_even = 1;
                                        softwareAddress[n] = (((svtable.svt.pincfg[n].value2 & 0x0F) << 8 ) + (svtable.svt.pincfg[n].value1 << 1 ) + odd_even);
                                        // Calculate software address of port. Eg. for Port 1 .value1 == SV4 and .value2 == SV5
                                        // (SV5 & 0x0F) << 8 == high byte + SV4 << 1 == low byte + odd_even == software-address of the hardware-port
                                        Serial.print(F("- RFID Reader [RC522-")); Serial.print (n + 1); Serial.print(F("] input, address: ")); Serial.print(softwareAddress[n], DEC);
                                        Serial.print(F(" (cfg: ")); Serial.print(svtable.svt.pincfg[n].cnfg);
                                        // Serial.print(F(" "));
                                        // Serial.print(getConfig(svtable.svt.pincfg[n].cnfg)); // adds pin config description - TODO fix, doesn't return correct char[]
                                        Serial.println(F(")"));
                                      } else {
                                        Serial.print(F("- RFID Reader port")); Serial.print (n); Serial.print(F(" should be configured as Input - Block Detector - Active Low (- Delayed optional). Skipping. Err: config=")); Serial.println(svtable.svt.pincfg[n].cnfg);
                                      }
                                    }

                                    // GCA51 ports 2-7 not available
                                    for (n = 2; n < 8; n++)
                                    {
                                      softwareAddress[n] = 255;
                                      Serial.print(F("- Port ")); Serial.print(n); Serial.println(F(" N/A"));
                                    }

                                    // I/O ports 8-15
                                    for (n = 8; n < 16; n++)
                                    {
                                      // validate
                                      if (isValidConfig(svtable.svt.pincfg[n].cnfg))
                                      //if (findConfig(svtable.svt.pincfg[n].cnfg) != -1) // read error? unexpected value for uint8_t, replace by 255?
                                      {
                                        if (!bitRead(svtable.svt.pincfg[n].cnfg, 7)) // configured as inputs, active low
                                        {
                                          if (bitRead (svtable.svt.pincfg[n].value2, 5)) odd_even = 2; // bitRead for bit 5 in SV5, SV8, SV11, SV14 etc.
                                          else odd_even = 1;

                                          softwareAddress[n] = (((svtable.svt.pincfg[n].value2 & 0x0F) << 8 ) + (svtable.svt.pincfg[n].value1 << 1 ) + odd_even); // Calculate software address of port. For Port 1 .value1 == SV4 and .value2 == SV5
                                          // (SV5 & 0x0F) << 8 == high byte + SV4 << 1 == low byte + odd_even == software-address of the hardware-port
                                          Serial.print(F("- Port ")); Serial.print(n); Serial.print(F(" [H")); Serial.print (n - 7); Serial.print(F("] input, address: ")); Serial.print(softwareAddress[n], DEC);
                                          Serial.print(F(" (cfg: "));
                                          Serial.print(svtable.svt.pincfg[n].cnfg);
                                          // Serial.print(F(" "));
                                          // Serial.print(getConfig(svtable.svt.pincfg[n].cnfg)); // adds pin config description - TODO fix
                                          Serial.println(F(")"));
                                        }
                                        else if (bitRead(svtable.svt.pincfg[n].cnfg, 7)) // configured as outputs
                                        {
                                          softwareAddress[n] = (((svtable.svt.pincfg[n].value2 & 0x0F) << 8 ) + (svtable.svt.pincfg[n].value1) + 1);
                                          // Calculate software address of the port. E.g. for Port 1 .value1 == SV4 and .value2 == SV5
                                          Serial.print ("- Port "); Serial.print (n); Serial.print (" [H"); Serial.print(n - 7); Serial.print(F("] output, address: ")); Serial.print(softwareAddress[n], DEC);
                                          Serial.print(F(" (cfg: "));
                                          Serial.print(svtable.svt.pincfg[n].cnfg);
                                          // Serial.print(F(" "));
                                          // Serial.print(getConfig(svtable.svt.pincfg[n].cnfg)); // adds pin config description - TODO fix
                                          // add no. 1/2 output pair = .value2 bits 4-7
                                          int logic = svtable.svt.pincfg[n].value2 & 0xF0;
                                          if (logic == 3)
                                          {
                                            Serial.print(F(" 2 "));
                                          }
                                          else if (logic == 1)
                                          {
                                            Serial.print(F(" 1 "));
                                          }
                                          Serial.println(F(")"));
                                        }
                                      }
                                      else
                                      {
                                        Serial.print ("Port"); Serial.print (n); Serial.print(F(" has an unknown setting. Err: cnfg=")); Serial.println(svtable.svt.pincfg[n].cnfg);
                                      }
                                    }
                                  }

                                  /***************************************************************************************************************************
                                    Purpose: assign interrupts to input pins
                                    This function is the last function called in the setup() routine, after all IO's have their function: input or output.
                                    Only the inputs will get assigned an interrupt
                                  ****************************************************************************************************************************/
                                  void InitialiseInterrupt()
                                  {
                                    int n;
                                    cli();                    // turn off interrupts while messing with their settings
                                    PCICR = 0x02;             // PCIE1 interrupt is enabled for pin group A0 .. A7

                                    for (n = 8; n < 14; n++)  // only inputs should give an interrupt. Select A0..A5
                                    {
                                      if (!bitRead(svtable.svt.pincfg[n].cnfg, 7))        // I/O port is an input
                                        bitWrite (PCMSK1, n - 8, 1);                      // interrupts on pins A0 .. A5
                                    }

                                    if (bitRead(svtable.svt.pincfg[14].cnfg, 7) == 0) bitWrite (EIMSK, 0, 1);  // if D2 is an input ==> enable INT0
                                    if (bitRead(svtable.svt.pincfg[15].cnfg, 7) == 0) bitWrite (EIMSK, 1, 1);  // if D3 is an input ==> enable INT1

                                    EICRA  = 0b00001010;      // D2 INT0 on falling Edge.    D3 INT1 on falling Edge.
                                    sei();                    // turn interrupts back on
                                  }

                                  ISR(INT0_vect)              // ISR(INT0_vect) only reacts on a descending edge at the input
                                  {
                                    IO_status[6] = 1;
                                  }       //Serial.println(F("D2"));}

                                  ISR(INT1_vect)              // ISR(INT1_vect) only reacts on a descending edge at the input
                                  {
                                    IO_status[7] = 1;
                                  }       //Serial.println(F("D3"));}

                                  ISR(PCINT1_vect)            // Interrupt service routine. Every single PCINT8..14 (=ADC0..5) change will generate an interrupt: but this will always be the same interrupt routine
                                  {
                                    if (digitalRead(A0) == 0)  IO_status[0] = 1;  //Serial.println(F("A0"));
                                    if (digitalRead(A1) == 0)  IO_status[1] = 1;  //Serial.println(F("A1"));
                                    if (digitalRead(A2) == 0)  IO_status[2] = 1;  //Serial.println(F("A2");
                                    if (digitalRead(A3) == 0)  IO_status[3] = 1;  //Serial.println(F("A3"));
                                    if (digitalRead(A4) == 0)  IO_status[4] = 1;  //Serial.println(F("A4"));
                                    if (digitalRead(A5) == 0)  IO_status[5] = 1;  //Serial.println(F("A5"));
                                  }

                                  /***************************************************************************************************************************
                                    Purpose: to search a list of operators for a match on the target operator
                                    Parameter list :
                                    char target     the pin config key to find
                                    Return value :
                                    int             the index for a match, -1 no match
                                  ****************************************************************************************************************************/
                                  //int findConfig(int target)
                                  //{
                                  //  uint8_t i;
                                  //  for (i = 0; i < ELEMENTCOUNT(configOptions); i++)
                                  //  {
                                  //    if (configOptions[i].code == target)
                                  //    {
                                  //      return i;
                                  //    }
                                  //  }
                                  //  return -1;
                                  //}

                                  /***************************************************************************************************************************
                                    Purpose: Display the config description for a pin (on Serial Monitor)
                                  ***********************/
                                  //char *getConfig(int pin)
                                  //{
                                  //  const char *desc = (char*) malloc (3);  // 3 char max descr
                                  //  if (findConfig(svtable.svt.pincfg[pin].cnfg) != -1) {
                                  //    strcpy(desc, configOptions[uint8_t(svtable.svt.pincfg[pin].cnfg)].description);
                                  //    return desc;
                                  //  } else {
                                  //    return ("not found");
                                  //  }
                                  //  free(desc);
                                  //}

                                  boolean isValidConfig(int code) {
                                    for (int i = 0; i < sizeof(configCodes); i++) {
                                        if (configCodes[i] == code) {
                                            return true;
                                        }
                                      }
                                    return false;
                                  }

                                  /***************************************************************************************************************************
                                    Callbacks for SerialCommand prompts
                                  ****************************************************************************************************************************/
                                  #ifdef SERIAL_CMD

                                  void turnOn()
                                  {
                                    uint8_t s_port;
                                    char *arg;
                                    arg = SCmd.next();    // Get the next argument from the SerialCommand object buffer
                                    if (arg != NULL)      // As long as it exists, take it
                                    {
                                      s_port = atoi(arg);  // convert char string to int
                                      if (s_port > 7 && s_port < 16)
                                      {
                                          if (bitRead(svtable.svt.pincfg[s_port].cnfg, 7))  // only set outputs
                                          {
                                              digitalWrite(pinMap[s_port - 8], HIGH);
                                              output_state[s_port - 8] = 1;
                                              Serial.print(F("Turned on port "));
                                              Serial.println(s_port);
                                          }
                                          else {
                                              Serial.print(F("Can't set port "));
                                              Serial.print(s_port);
                                              Serial.print(F(" because it is an input."));
                                          }
                                      } else {
                                          Serial.println(F("Enter a port number from 8 to 15"));
                                      }
                                    }
                                    else {
                                        Serial.println(F("LED on"));
                                        digitalWrite(LocoLED, HIGH);
                                    }
                                  }

                                  void turnOff()
                                  {
                                    uint8_t s_port;
                                    char *arg;
                                    arg = SCmd.next();    // Get the next argument from the SerialCommand object buffer
                                    if (arg != NULL)      // As long as it exists, take it
                                    {
                                      s_port = atoi(arg);  // convert char string to int
                                      if (s_port > 7 && s_port < 16)
                                      {
                                          if (bitRead(svtable.svt.pincfg[s_port].cnfg, 7))  // only set outputs
                                          {
                                              digitalWrite(pinMap[s_port - 8], LOW);
                                              output_state[s_port - 8] = 0;
                                              Serial.print(F("Turned off port "));
                                              Serial.println(s_port);
                                          }
                                          else {
                                              Serial.print(F("Can't set port "));
                                              Serial.print(s_port);
                                              Serial.print(F(" because it is an input."));
                                          }
                                      } else {
                                          Serial.println(F("Enter a port number from 8 to 15"));
                                      }
                                    }
                                    else {
                                        Serial.println(F("LED off"));
                                        digitalWrite (LocoLED, LOW);
                                    }
                                  }

                                  void portAddress()
                                  {
                                    uint8_t s_port;
                                    uint16_t s_port_addr;
                                    char *arg;

                                    // Serial.println(F("Run portAddress()");
                                    arg = SCmd.next();
                                    if (arg != NULL)
                                    {
                                      s_port = atoi(arg);  // convert char string to int
                                      if (s_port > 1 && s_port < 8)
                                      {
                                        Serial.print(F("Port "));
                                        Serial.print(s_port);
                                        Serial.println(F(" address: N/A"));
                                        return;
                                      }
                                    }
                                    else {
                                      Serial.println(F("Enter a port number (0-1, 8-15)"));
                                      return;
                                    }

                                    arg = SCmd.next();
                                    if (arg != NULL)
                                    {
                                      s_port_addr = atol(arg);  // convert char string to int
                                      if (0 < s_port_addr <= 2048)
                                      {
                                        setPortAddress(s_port, s_port_addr, ((svtable.svt.pincfg[s_port].cnfg & 0x80) == 0));
                                        Serial.print(F("New address set for "));
                                      }
                                      else {
                                        Serial.print(F("Skipping invalid port address: "));
                                      }
                                    }
                                    else {
                                      Serial.println(arg);
                                    }
                                    // print values
                                    Serial.print(F("Port "));
                                    Serial.print(s_port);
                                    Serial.print(F(" address: "));
                                    Serial.println(softwareAddress[s_port]);
                                  }

                                  void portFunction()
                                  {
                                    uint8_t s_port;
                                    uint16_t s_port_func;
                                    char *arg;

                                    // Serial.println(F("Run portFunction()"));
                                    arg = SCmd.next();
                                    if (arg != NULL)
                                    {
                                      s_port = atoi(arg);  // convert char string to int
                                      if (s_port < 2)
                                      {
                                        Serial.print(F("Port "));
                                        Serial.print(s_port);
                                        Serial.println(F(" function is fixed (RFID) and can't be set"));
                                        return;
                                      }
                                      if (s_port < 8)
                                      {
                                        Serial.print(F("Port "));
                                        Serial.print(s_port);
                                        Serial.println(F(" function: N/A"));
                                        return;
                                      }
                                    }
                                    else {
                                      Serial.println(F("Enter a port number (8-15)"));
                                      return;
                                    }

                                    arg = SCmd.next();
                                    if (arg != NULL)
                                    {
                                      s_port_func = atol(arg);  // convert char string to int
                                      // validate
                                      if (isValidConfig(s_port_func)) {
                                        // update global vars
                                        svtable.svt.pincfg[s_port].cnfg = s_port_func;
                                        svtable.data[3 * (s_port + 1)] = s_port_func;
                                        // set in EEPROM for persistence
                                        EEPROM.write(3 * (s_port + 1), s_port_func);
                                        Serial.print(F("New function set for "));
                                      }
                                      else {
                                        Serial.print(F("Invalid function code: "));
                                        Serial.println(s_port_func);
                                        return;
                                      }
                                    }
                                    // print values
                                    Serial.print(F("Port "));
                                    Serial.print(s_port);
                                    Serial.print(F(" function (code): "));
                                    Serial.println(svtable.svt.pincfg[s_port].cnfg);
                                  }

                                  void portReset()
                                  {
                                    uint8_t s_port;  // port index, starts at 0
                                    char *arg;

                                    // Serial.println(F("Run portReset()"));
                                    arg = SCmd.next();
                                    if (arg != NULL)
                                    {
                                      s_port = atoi(arg);  // convert char string to int
                                      if (s_port < 8)
                                      {
                                        Serial.print(F("Cannot reset Port "));
                                        Serial.println(s_port);
                                        return;
                                      }
                                    }
                                    else {
                                      Serial.println(F("Enter a port number (8-15)"));
                                      return;
                                    }

                                    // defaults
                                    uint16_t s_port_addr = s_port;
                                    uint16_t s_port_func = 128;  // default: output, default off

                                    setPortAddress(s_port, s_port_addr, false); // check cnfg bit 7 (input?)

                                    // set function in global vars
                                    svtable.svt.pincfg[s_port].cnfg = s_port_func;
                                    svtable.data[3 * (s_port + 1)] = s_port_func;
                                    // set in EEPROM for persistence
                                    EEPROM.write(3 * (s_port + 1), s_port_func);

                                    Serial.print(F("Port ")); Serial.print(s_port); Serial.print(F(" was reset to "));
                                    // print values
                                    Serial.print(F("Port "));
                                    Serial.print(s_port);
                                    Serial.print(F(" was reset to address: "));
                                    Serial.print(softwareAddress[s_port]);
                                    Serial.print(F(", function: "));
                                    Serial.println(svtable.svt.pincfg[s_port].cnfg);
                                  }

                                  void moduleAddress()
                                  {
                                    uint8_t s_board_lo;
                                    uint8_t s_board_hi = 1;  // hi board address always 1 on GCA51
                                    char *arg;

                                    // Serial.println(F("Run moduleAddress()"));
                                    arg = SCmd.next();
                                    if (arg != NULL)
                                    {
                                      s_board_lo = atoi(arg);  // convert char string to int
                                      if (s_board_lo > 255 || s_board_lo < 1 || s_board_hi == 80)  // 80/1 is reserved LocoBuffer address
                                      {
                                        Serial.print(F("Invalid board low address: "));
                                        Serial.println(s_board_lo);
                                        Serial.println(F("Enter a value between 1 and 255, excluding 80."));
                                        return;
                                      }

                                      //    arg = SCmd.next();  // for LocoIO GCA50a
                                      //    if (arg != NULL)
                                      //    {
                                      //      s_board_hi = atoi(arg);  // convert char string to int
                                      //      if (s_board_hi > 255 || s_board_hi < 1)
                                      //      {
                                      //        Serial.print(F("Invalid board high address: "));
                                      //        Serial.println(s_board_hi);
                                      //        Serial.println(F("Enter a value between 1 and 255 (default: 1)."));
                                      //        return;
                                      //      }
                                      // indent next block and add } for GCA50a variable board high address

                                      // Set address in global vars
                                      svtable.svt.addr_low = s_board_lo;
                                      svtable.svt.addr_high = s_board_hi;
                                      // set in EEPROM for persistence
                                      EEPROM.write(1, s_board_lo);
                                      EEPROM.write(2, 1);

                                      Serial.println(F("New board address set."));
                                  //    }
                                    }

                                    // print values
                                    Serial.print(F("Module lo/hi address: "));
                                    Serial.print(svtable.svt.addr_low); Serial.print(F("/")); Serial.println(svtable.svt.addr_high);
                                  }

                                  // Board Blink Rate
                                  void moduleBlinkRate()
                                  {
                                    uint8_t s_board_blink;
                                    char *arg;

                                    // Serial.println(F("Run moduleBlinkRate()"));
                                    arg = SCmd.next();
                                    if (arg != NULL)
                                    {
                                      s_board_blink = atoi(arg);  // convert char string to int
                                      if (s_board_blink > 15 || s_board_blink < 0)
                                      {
                                        Serial.print(F("Invalid board blink rate: "));
                                        Serial.println(s_board_blink);
                                        Serial.println(F("Enter a value between 0 (slow) and 15 (fast)."));
                                        return;
                                      }

                                      // Update global vars
                                      blinkRate = s_board_blink;
                                      blinkDuration = 1000 - 30 * blinkRate;
                                      svtable.data[0] = ((blinkRate * 16) | (svtable.data[0] & 0x0F)); // retain bits 0-3
                                      // set cnfg in EEPROM
                                      EEPROM.write(0, svtable.data[0]);

                                      Serial.println(F("New board blink rate set."));
                                    }

                                    // print values
                                    Serial.print(F("Module blink rate: "));
                                    Serial.println(svtable.data[0] >> 4);
                                  }

                                  void serialHelp()
                                  {
                                    Serial.println(F("GCA51 Serial Commands Help"));
                                    Serial.println(F("==="));
                                    Serial.println(F("H+Enter: Display this command help"));
                                    Serial.println(F("MA+Enter: Display module board low/high address"));
                                    Serial.println(F("MA 82+Enter: Set module board address to 82/1 (fixed hi addr."));
                                    Serial.println(F("MB 6+Enter: Set module blink rate to 6"));
                                    Serial.println(F("MB+Enter: Display module blink rate"));
                                    Serial.println(F("P 2+Enter: Display software address of port 2"));
                                    Serial.println(F("P 2 100+Enter: Set software address of port 2 to 100"));
                                    Serial.println(F("F 2+Enter: Display function of port 2 (code)"));
                                    Serial.println(F("F 2 128+Enter: Set function of port 2 to 128 =output Off (checks for valid codes: from 15 up to 208)"));
                                    Serial.println(F("OFF 2+Enter: Turn port 2 Off"));
                                    Serial.println(F("ON+Enter: Turn onboard LED On"));
                                    Serial.println(F("Z 2+Enter: Factory Reset port 2 (address and function)"));
                                    Serial.println(F("==="));
                                  }

                                  // This gets set as the default handler, and gets called when no other command matches.
                                  // SerialCommand Advanced uses a default handler that receives the command string.
                                  // Use a signature that accepts the command buffer. If your installed SerialCommand
                                  // variant uses a different signature adjust accordingly.
                                  void unrecognized(char *command)
                                  {
                                    Serial.print(F("What? Unrecognized command: "));
                                    if (command && command[0]) Serial.println(command);
                                    else Serial.println();
                                    Serial.println(F(">> Enter H for Command Help"));
                                  }

                                  // util for SerialCommand callbacks
                                  void setPortAddress(uint8_t s_port, uint16_t s_port_addr, bool isInput)
                                  {
                                    // split port address
                                    uint16_t newValue1 = (s_port_addr - 1) & 0x7F;
                                    uint16_t newValue2 = (s_port_addr & 780) >> 7;  // 4 high bits
                                    if (isInput) newValue2 = newValue2 | 0x10;  // sensor bit 4 (input)
                                    if (s_port_addr % 2 == 0) newValue2 = newValue2 | 0x20;  // even bit 5

                                    svtable.svt.pincfg[s_port].value1 = newValue1; // low byte
                                    svtable.svt.pincfg[s_port].value2 = newValue2; // high byte, only change bits 0-3
                                    // update global vars
                                    softwareAddress[s_port] = s_port_addr;
                                    svtable.data[(3 * (s_port + 1)) + 1] = newValue1;
                                    svtable.data[(3 * (s_port + 1)) + 2] = newValue2;
                                    // set in EEPROM for persistence
                                    EEPROM.write((3 * (s_port + 1)) + 1, newValue1);
                                    EEPROM.write((3 * (s_port + 1)) + 2, newValue2);
                                  }
                                  #endif

                                  /********************** SETUP *************************/
                                  // TODO extract a GCA51 setup() method
                                  void setup()
                                  {
                                    uint8_t n;
                                    uint32_t uiStartTimer;
                                    uint16_t uiElapsedDelay;
                                    uint16_t uiSerialOKDelay = 5000;
                                    pinMode (LocoLED, OUTPUT);                    // LocoLED pin to indicate LocoNet communication

                                    // start_setup();  // Start values of the board in LocoGCA51.cpp <<<< Lib not available, copied from latest GCA50a
                                    // lib rfid2ln boardSetup() assumes 1 RFID reader per board, so we must override

                                    // Configure the serial port
                                    Serial.begin(9600); // Initialize serial communications with the PC (old bootloader baud or monitor garbage after flashing; on a new Nano use 115200 bd)

                                    Serial.print(F("GCA51 v.")); Serial.println(VERSION);
                                  #ifdef JMRI4
                                    Serial.println(F("Firmware set up to send JMRI 4.22-5.12 compatible LISSY IR messages (only 2 RFID tag bytes used)."));
                                  #endif
                                    uiStartTimer = millis();
                                    do { // wait for the serial interface, max 1 second.
                                      uiElapsedDelay = millis() - uiStartTimer;
                                    } while ((!Serial) && (uiElapsedDelay < uiSerialOKDelay)); // Do nothing if no serial port is opened (added for Arduinos based on ATMEGA32U4)

                                    if (Serial) { // serial interface OK
                                      bSerialOk = true;
                                      Serial.println(F("************************************************"));
                                    }

                                    // Initialize the LocoNet interface
                                    LocoNet.init(LN_TX_PIN); // Use explicit naming of the Tx Pin to avoid confusion

                                    // Load config from EEPROM
                                    svtable.svt.board_cnfg = EEPROM.read(0); // contains board blink rate, etc.
                                    svtable.svt.addr_low = EEPROM.read(1);
                                    svtable.svt.addr_high = EEPROM.read(2);

                                  #ifdef DEBUG
                                    Serial.println(F("Start reading EEPROM into svtable.data"));
                                  #endif
                                    for (n = 0; n < 101; n++) {
                                      svtable.data[n] = EEPROM.read(n);  // Read the values of SV0 till SV100. The values in EEPROM were OK or standardised in start_setup()
                                  #ifdef DEBUG
                                      Serial.print(n); Serial.print(F(": ")); Serial.println(svtable.data[n]);
                                  #endif
                                    }

                                    // Check for a valid config
                                    if (svtable.data[100] != VERSION || svtable.svt.addr_low < 1 || svtable.svt.addr_low > 240 || svtable.svt.addr_high != 1 ) // GCA51 addr_high fixed 1
                                    {
                                      svtable.data[100] = VERSION;
                                      svtable.svt.addr_low = ucBoardAddrLo;
                                      svtable.svt.addr_high = ucBoardAddrHi;
                                      EEPROM.write(0, 0); // HDL LocoIO compatible board config (stores: refresh at power on, blink rate, etc.)
                                      EEPROM.write(1, svtable.svt.addr_low);
                                      EEPROM.write(2, svtable.svt.addr_high);
                                      EEPROM.write(99, 0); // init JMRI LocoIO decoder storage of o-bits
                                      EEPROM.write(100, VERSION); // HDL LocoIO compatible SV100, readOnly from LocoNet
                                      // ReadCV returns offset x, x+1 and x+2 so we simulate returned values in processPeerPacket()

                                      Serial.println(F("Version mismatch; EEPROM was reset to defaults."));
                                    }
                                    else
                                    {
                                      // Configure I/O

                                      CalculateAddress(); // Calculate software addresses of pins and store in global variable softwareAddress[16]. Prints config to Console

                                      // load board settings from SV0
                                      // from Public_Domain_HDL_LocoIO definition:
                                      //    <variable CV="0" mask="VVVVXXXX" item="Blink Rate" default="0"> DONE, see blinkRate
                                      //        <label>Blink Rate:</label> 0=slow to 15=fast
                                      //    <variable CV="0" mask="XXXVXXXX" item="Board Active High" default="0"> ALWAYS ACTIVE LOW - NO CONFIG
                                      //        <tooltip>Default: unselected = Active Low</tooltip>
                                      //    <variable CV="0" mask="XXXXVVXX" item="Action Mode" default="0"> NOT USED - ALWAYS 0
                                      //    <variable CV="0" mask="XXXXXXVX" item="Alternate Mode" default="0">
                                      //        0 = Fixed; 1 = Alternating
                                      //        <tooltip>Button sends alternating or fixed code</tooltip>
                                      //    <variable CV="0" mask="XXXXXXXV" item="Port Refresh" default="0">

                                      blinkRate = (svtable.data[0] >> 4);  // actual blinkPeriod was matched to an HDL LocoIO
                                      blinkDuration = 1000 - 60 * blinkRate; // use 50% of blinkPeriod. See also FlashTime const
                                      startBlinkMillis = millis();
                                  #ifdef DEBUG
                                      Serial.print(F("Board blink rate: ")); Serial.print(blinkRate); Serial.print( ". blink period: "); Serial.print(blinkDuration * 2); Serial.println(F(" ms"));
                                  #endif

                                      alternateMode = svtable.data[0] & 0x2;
                                      portRefresh = svtable.data[0] & 0x1;

                                      Serial.println(F("LocoIO functions compatible with v148/149"));

                                      // Configure I/O pins and give outputs a start value
                                  #ifdef DEBUG
                                      Serial.println(F("Initializing pins..."));
                                  #endif
                                      for (n = 8; n < 16; n++) // The first 8 I/O ports were already set up and not available to users,
                                        // except to set addresses of ports 0 and 1 (RFID sensor ports).
                                        // The actual hardware Nano pin numbers are declared in the global variable pinMap[]
                                      {
                                        if (bitRead(svtable.svt.pincfg[n].cnfg, 7))                                         // if cnfg bit 7 == 1, pin is an Output
                                        {
                                          pinMode(pinMap[n - 8], OUTPUT);
                                          if (bitRead(svtable.svt.pincfg[n].cnfg, 0)) {                                     // if cnfg bit 0 == 1 the output is HIGH at startup
                                            output_state[n - 8] = 1;                                                          // store for updateBlink
                                            digitalWrite(pinMap[n - 8], HIGH);
                                          } else {                                                                          // else the output is LOW at startup
                                            output_state[n - 8] = 0;                                                          // store for updateBlink
                                            digitalWrite(pinMap[n - 8], LOW);
                                          }
                                        } else {                                                                            // if cnfg bit 7 is 0, pin is an Input
                                          pinMode(pinMap[n - 8], INPUT_PULLUP);
                                          bitWrite(svtable.svt.pincfg[n].value2, 4, 1);  // block detector, no pulse contact
                                        }
                                        inpTimer[n] = 0; // timer initialization

                                        InitialiseInterrupt();                           // (only) inputs will get an interrupt
                                      }
                                    }
                                    Serial.print(F("Module lo/hi address: ")); Serial.print(svtable.svt.addr_low); Serial.print(F("/")); Serial.println(svtable.svt.addr_high);

                                  #ifdef SERIAL_CMD
                                    // Setup callbacks for SerialCommand commands
                                    SCmd.addCommand("ON",turnOn);          // No arg. turns on ESP onboard LED/Two num args. turns output on
                                    SCmd.addCommand("OFF",turnOff);        // No arg. turns off ESP onboard LED/Two num args. turns output off
                                    SCmd.addCommand("MA",moduleAddress);   // No arg. Reads/One num args. sets module address and echos new setting
                                    SCmd.addCommand("MB",moduleBlinkRate); // No arg. Reads/One num args. sets module blink rate and echos new setting
                                    SCmd.addCommand("P",portAddress);      // One num arg. Reads/Two num args. sets port address and echos new setting
                                    SCmd.addCommand("F",portFunction);     // One num arg. Reads/Two num args. sets port function and echos new setting
                                    SCmd.addCommand("Z",portReset);        // One num arg. Resets port address + function to defaults and echos new setting
                                    SCmd.addCommand("H",serialHelp);       // Display Serial Commands Help
                                    SCmd.setDefaultHandler(unrecognized);  // Handler for unmatched command (says "What?")
                                  #endif

                                    // ********************************** init RFID **********************************

                                    SPI.begin();                                       // Init SPI bus

                                  #if USE_INTERRUPT
                                    regVal = 0xA0; //rx irq
                                  #endif

                                    /*
                                       Only initialisation; all readers should be initialised before
                                       any communication
                                    */
                                    for (int i = 0; i < NR_OF_RFID_PORTS; i++) {
                                      mfrc522[i].PCD_Init(mfrc522Cs[i], RST_PIN);
                                    }

                                    /* Detect the active readers. If version read != 0xFF => reader active */
                                    for (int i = 0; i < NR_OF_RFID_PORTS; i++) {
                                      byte readReg = mfrc522[i].PCD_ReadRegister(mfrc522[i].VersionReg);

                                      if (bSerialOk) {
                                        Serial.print(F("RFID Reader [RC522-"));
                                        Serial.print(i + 1);
                                      }

                                      if ((readReg == 0x00) || (readReg == 0xFF) || (readReg == 0x7F)) { // reader missing
                                        if (bSerialOk) {
                                          Serial.println(F("] absent"));
                                        }
                                      } else {
                                        if (bSerialOk) {
                                          Serial.print(F("] present; version = "));
                                          Serial.println(readReg, HEX);
                                        }
                                        if (0 == uiActReaders) { // save the index of the first active reader
                                          uiFirstReaderIdx = i;
                                          uiRfidPort = uiFirstReaderIdx; // initialize the starting reader counter
                                        }
                                        uiActReaders++;
                                        //calcSenAddr(i); // stores rfid reader address (not the port) in ucAddrHiSen[i] and ucAddrLoSen[i] <<<<<<<<<<<<<< wrong arrays, replaced for GCA51

                                  #if USE_INTERRUPT
                                        pinMode(mfrc522Irq[i], INPUT_PULLUP);

                                        /*
                                            Allow the ... irq to be propagated to the IRQ pin
                                            For test purposes propagate the IdleIrq and loAlert
                                        */
                                        mfrc522[i].PCD_WriteRegister(mfrc522[i].ComIEnReg, regVal);

                                        delay(10);
                                        attachInterrupt(digitalPinToInterrupt(mfrc522Irq[i]), readCard[i](), FALLING);
                                        bNewInt[i] = false;
                                  #endif
                                      } //if(readReg)
                                    } //for(uint8_t i = 0

                                    if (bSerialOk) {
                                      Serial.println(F("************************************************"));
                                    }

                                    // **************************** External Interrupts *****************************
                                    // needed for inputs?

                                  } // end of setup()


                                  /************************ MAIN LOOP () *************************/
                                  void loop()
                                  {
                                    uint8_t n;
                                    static unsigned long IO_timing[8];                   // array[8] with Pulse- or Debounce timing for each IO-port
                                    //static unsigned long CurrentTime;                    // time at this moment
                                    static byte remember_input[8];                       // remembers which input was active.  After "waittime" the program will reset this input(s)

                                    LocoNet_communication(0);                            // turn off LocoLED when the wait time has expired

                                    /***************************** Handle LocoNet Messages ********************************
                                       Address programming over LocoNet
                                       compare to GCA50a
                                    */

                                    LnPacket = LocoNet.receive();                        // Check for any received LocoNet packets
                                    if (LnPacket)
                                    {
                                  #ifdef DEBUG
                                      if (bSerialOk) {
                                        Serial.print(F("Received LN mess. "));
                                        dump_byte_array(LnPacket->data, LnPacket->data[1]);
                                        Serial.println();
                                      }
                                  #endif

                                      if (!LocoNet.processSwitchSensorMessage(LnPacket)) // check for PEER packet if this packet was not a Switch or Sensor Message
                                      {
                                        processPeerPacket();                             // method copied from NCaldes GCA50a
                                      }
                                    }

                                  #ifdef SERIAL_CMD
                                    // check for serial commands
                                    SCmd.readSerial();     // We don't do much, just process serial commands
                                  #endif

                                    /********************************** OUTPUTS *******************************************
                                      handled by call-back function notifySwitchRequest to LocoNet.processSwitchSensorMessage
                                      blinking outputs are checked in the next for loop

                                     ******************************* HANDLE INPUTS *****************************************
                                      handles: (delayed) block detectors, toggles/buttons direct/indirect
                                      TODO switch point feedback contact1/contact 2, alternating code for bush buttons (board config)
                                    */
                                    for (n = 8; n < 16; n++)                                                                           // Check I/O ports 8 - 15. I/O ports 0 - 7 are used for the communication with the RFID equipment
                                    {
                                      updateBlink(n);                                                                                  // override pin state for blinking outputs

                                      if ((IO_timing[n - 8] == 0) && (!bitRead(svtable.svt.pincfg[n].cnfg, 7)))                        // no WaitTime active && port is an input
                                      {
                                        if (IO_status[n - 8] == 1)                                                                     // IO_status contains the last known value. At the ISR's this array is filled with new input information
                                        {
                                          IO_timing[n - 8] = millis();                                                                 // input is active, start timer
                                          LocoNet_communication(1);                                                                    // turn on LocoLED
                                          bitWrite(svtable.svt.pincfg[n].value2, 4, IO_status[n - 8]);                                 // Store state in input[n].value2 bit 4 because the next LocoNet.send (OPC_INPUT_REP.... function needs this information

                                          if (svtable.svt.pincfg[n].cnfg & 0x7) // pushbutton/toggle input (15 or 39 or 47) or turnout feedback 1/2 (23 or 55)
                                          {
                                            if (svtable.svt.pincfg[n].cnfg & 0x8) // direct: OPC_SW_REQ (0xB0)
                                            {
                                              LocoNet.send(OPC_SW_REQ, svtable.svt.pincfg[n].value1, svtable.svt.pincfg[n].value2);     // Send the input[n] change to LocoNet
                                            } else {                                                                                    // indirect: OPC_SW_REP (0xB1) 47
                                              LocoNet.send(OPC_SW_REP, svtable.svt.pincfg[n].value1, svtable.svt.pincfg[n].value2);     // Send the input[n] change to LocoNet
                                            }
                                          } else {  //if (svtable.svt.pincfg[n].cnfg & 0x1) // if block detector input active low (31 or 91) - default
                                            LocoNet.send(OPC_INPUT_REP, svtable.svt.pincfg[n].value1, svtable.svt.pincfg[n].value2);    // Send the input[n] change to LocoNet
                                          }
                                  #ifdef DEBUG
                                          if (bSerialOk) {
                                            Serial.println(F("Sent out input as LN mess. "));
                                          }
                                  #endif
                                        }
                                      }

                                      if ((IO_timing[n - 8] > 0) && ((millis() - IO_timing[n - 8]) > WaitTime))                         // Did we wait longer then the WaitTime?
                                      { // from LOCOIO docs: Remark: The switch-off delay depends on the established blinking rate.
                                        IO_timing[n - 8] = 0;                                                                           // reset WaitTime
                                        IO_status[n - 8] = 0;                                                                           // make input (hall-sensor) inactive after WaitTime
                                        LocoNet_communication(1);                                                                       // turn on LocoLED
                                        bitWrite(svtable.svt.pincfg[n].value2, 4, IO_status[n - 8]);                                    // Store state in input[n].value2 bit 4 because the next LocoNet.send (OPC_INPUT_REP.... function needs this information
                                        LocoNet.send(OPC_INPUT_REP, svtable.svt.pincfg[n].value1, svtable.svt.pincfg[n].value2);        // Send the input[n] change to LocoNet
                                      }
                                    }

                                    /********************************** HANDLE RFID ***************************************/
                                    unsigned char i = 0, j = 0;

                                    //    SendPacketSensor[i].data[0]    =  0xE4; //OPC - variable length message
                                    //    SendPacketSensor[i].data[1]    =  Length of the message,  14 bytes
                                    //    SendPacketSensor[i].data[2]    =  0x41; //report type
                                    //    SendPacketSensor[i].data[3]    =  sensor address high
                                    //    SendPacketSensor[i].data[4]    =  sensor address low
                                    //    SendPacketSensor[i].data[5-11] =  data bytes 4 .. 11, total 7 bytes
                                    //    SendPacketSensor[i].data[12]   =  RFID-HI, all MSB bits of the data bytes
                                    //    SendPacketSensor[i].data[13]   =  checksum byte of the RFID-7 report


                                    /********* Check the RFID readers *************/

                                    // v151 added flexible loop, copied from rfid2ln, renamed uiAddrSenFull[i] to softwareAddress[i]
                                    if (uiActReaders > 0) {
                                      if (uiBufCnt < LN_BUFF_LEN - 1) { // if buffer not full
                                  #if USE_INTERRUPT
                                        if (bNewInt[uiRfidPort]) {
                                          bNewInt[uiRfidPort] = false;
                                  #else
                                        if (mfrc522[uiRfidPort].PICC_IsNewCardPresent()) {
                                  #endif

                                          if (mfrc522[uiRfidPort].PICC_ReadCardSerial()) // if tag data
                                          {
                                            if (uiNrEmptyReads[uiRfidPort] > 2) { // send a uid only once
                                              //if (! compareUid( mfrc522[uiRfidPort].uid.uidByte, oldUid[uiRfidPort], mfrc522[uiRfidPort].uid.size)) // if the card-ID differs from the previous card-ID - original GCA51
                                              //{
                                              // set sensor Active/LOW (see rfid2ln)
                                              bitWrite(svtable.svt.pincfg[uiRfidPort].value2, 4, 0x0); // Store state in input[uiRfidPort].value2 bit 4 because the next LocoNet.send(OPC_INPUT_REP, ) function needs this info
                                              LocoNet.send(OPC_INPUT_REP, svtable.svt.pincfg[uiRfidPort].value1, svtable.svt.pincfg[uiRfidPort].value2); // Send the state change to LocoNet
                                              Serial.println();
                                              Serial.print(F("Sending sensor state ACTIVE. Address: ")); Serial.println(softwareAddress[uiRfidPort], DEC);
                                              bSensorActive[uiRfidPort] = true;

                                              if (bSerialOk) { // Show some details of the PICC (that is: the tag/card)
                                                Serial.print(F("Port: "));
                                                Serial.print(uiRfidPort);
                                                Serial.print(F(" Card UID:"));
                                                dump_byte_array(mfrc522[uiRfidPort].uid.uidByte, mfrc522[uiRfidPort].uid.size);
                                                Serial.println();
                                              }

                                              // GCA51 v151 code updated for latest rfid2ln
                                              setMessageHeader(uiBufWrIdx, uiRfidPort);
                                              // fills SendPacketSensor[i].data[0] till .data[4] with data. Address used is the port software address of uiRfidPort.

                                  #ifdef JMRI4

                                              SendPacketSensor[uiBufWrIdx].data[7] = 0;                                                    // clear the byte for the MS bits of the data bytes
                                              // Fill SendPacketSensor.data[5-6] with 2 data bytes from the RFID card UID (becomes the Id Tag in JMRI).
                                              // Note: works as hi and lo bytes so must flip. Only 7 bits per LocoNet byte
                                              if (mfrc522[uiRfidPort].uid.size > 1)
                                              {
                                                SendPacketSensor[uiBufWrIdx].data[5] = mfrc522[uiRfidPort].uid.uidByte[1] & 0x7F;          // lowAddress. LocoNet bytes have only 7 bits;
                                                SendPacketSensor[uiBufWrIdx].data[6] = mfrc522[uiRfidPort].uid.uidByte[2] & 0x7F;          // highAddress. LocoNet bytes have only 7 bits;
                                              }
                                              // no room for MSB but onlu make unique
                                              SendPacketSensor[uiBufWrIdx].data[7] = 0xFF;                                                 // Reset the checksum data byte
                                              for (j = 0; j < 7; j++)
                                              {
                                                SendPacketSensor[uiBufWrIdx].data[7] ^= SendPacketSensor[uiBufWrIdx].data[j];              // calculate the checksum for header + data of the RFID-7 message
                                              }

                                  #else
                                              SendPacketSensor[uiBufWrIdx].data[12] = 0;                                                    // clear the byte for the MS bits of the data bytes
                                              for (i = 0, j = 5; i < UID_LEN; i++, j++)                                                     // Fill SendPacketSensor.data[5-12] with 7 data bytes information from the RFID card
                                              {
                                                if (mfrc522[uiRfidPort].uid.size > i)
                                                {
                                                  SendPacketSensor[uiBufWrIdx].data[j] = mfrc522[uiRfidPort].uid.uidByte[i] & 0x7F;         // LocoNet bytes have only 7 bits;
                                                  // MSbit is transmitted in the SendPacket.data[10] = LnMessage[12])
                                                  if (mfrc522[uiRfidPort].uid.uidByte[i] & 0x80)                                            // if there is an MSB-bit in the data-byte
                                                  {
                                                    SendPacketSensor[uiBufWrIdx].data[12] |= 1 << i;                                        // bring this MSB-bit to the last databyte [12], together with the other MSB-bits
                                                  }
                                                } else {
                                                  SendPacketSensor[uiBufWrIdx].data[j] = 0;
                                                }
                                              } // for (uint8_t i=0, j=5

                                              SendPacketSensor[uiBufWrIdx].data[13] = 0xFF;                                                   // Reset the checksum data byte
                                              for (j = 0; j < 13; j++)
                                              {
                                                SendPacketSensor[uiBufWrIdx].data[13] ^= SendPacketSensor[uiBufWrIdx].data[j];                // calculate the checksum for header + data of the RFID-7 message
                                              }
                                  #endif
                                  #ifdef DEBUG
                                              if (bSerialOk) {
                                                Serial.print(F("Port ")); Serial.print(uiRfidPort); Serial.print(F(" built LN mess.: "));
                                                dump_byte_array(SendPacketSensor[uiBufWrIdx].data, uiLnSendLength);
                                                Serial.println();
                                              }
                                  #endif

                                              uiBufWrIdx++;
                                              if (uiBufWrIdx == LN_BUFF_LEN)
                                              {
                                                uiBufWrIdx = 0;
                                              }
                                              uiBufCnt++;
                                              //} // if(!compareUid( mfrc522[uiRfidPort] - from v150 code

                                            } // if(uiNrEmptyReads[uiRfidPort] > 2)

                                            uiNrEmptyReads[uiRfidPort] = 0;
                                          } // if(mfrc522[uiRfidPort].PICC_ReadCardSerial())

                                  #if USE_INTERRUPT
                                          //clearInt(mfrc522[uiRfidPort]);
                                          //activateRec(mfrc522[uiRfidPort]); // rearm the reading part of the mfrc522
                                  #endif
                                        } else { // if newCard / newInt
                                          /* Reset the sensor indication in Rocrail => RFID can be used as a normal sensor */

                                          if (uiNrEmptyReads[uiRfidPort] == MAX_EMPTY_READS)
                                          {
                                            if (bSensorActive[uiRfidPort])
                                            {
                                  #ifdef DEBUG
                                              if (bSerialOk) {
                                                Serial.print(F("Sending sensor state INACTIVE. Address: ")); Serial.println(softwareAddress[uiRfidPort], DEC); Serial.println(); // spacer
                                              }
                                  #endif
                                              // set sensor Inactive/HIGH (see rfid2ln)
                                              bitWrite(svtable.svt.pincfg[uiRfidPort].value2, 4, 0x1); // Store state in input[n].value2 bit because the next LocoNet.send (OPC_INPUT_REP... function needs this information
                                              LocoNet.send(OPC_INPUT_REP, svtable.svt.pincfg[uiRfidPort].value1, svtable.svt.pincfg[uiRfidPort].value2); // Send the state change to LocoNet
                                            }

                                          } //if(uiNrEmptyReads

                                          if (uiNrEmptyReads[uiRfidPort] <= (MAX_EMPTY_READS + 1)) {
                                            uiNrEmptyReads[uiRfidPort]++;
                                          } // if ( !rc mfrc522.PICC_ReadCard
                                        } // else if ( mfrc522.PICC_IsNewCardPresent()

                                        copyUid(mfrc522[uiRfidPort].uid.uidByte, oldUid[uiRfidPort], mfrc522[uiRfidPort].uid.size);     // fill oldUid with the latest card-ID, send just once in 2 sec.
                                        resetUid[uiRfidPort] = millis() + 2000; // record the time. After 2 seconds the main loop() releases the blockade on the same rfid ID

                                        // Halt PICCs
                                        mfrc522[uiRfidPort].PICC_HaltA();
                                        // Stop encryption on PCD
                                        mfrc522[uiRfidPort].PCD_StopCrypto1();

                                        if (resetUid[uiRfidPort] < millis())
                                        {
                                          oldUid[uiRfidPort][0] = 0;                                                                // Release, after 2 seconds, the blockade on the same rfid ID for Reader[i]
                                          oldUid[uiRfidPort][1] = 0;                                                                // 2 zeros at start of UID never seen, so enough to pass
                                        }

                                        uiRfidPort++;
                                        if (uiRfidPort == uiActReaders + uiFirstReaderIdx) { // set index for next loop(). Check only connected readers
                                          uiRfidPort = uiFirstReaderIdx;
                                        }

                                        // Arduino IDE signals 1 too many } caused by #if USE_INTERRUPT at head of RFID if
                                      } //if(uiBufCnt < LN_BUFF_LEN

                                    } //if(uiActReaders > 0) - end of RFID read

                                    /******************** SEND **************************
                                       Send the tag data on the LocoNet bus
                                       Total message size is 14 bytes, including 7 RFID UID bytes
                                    */
                                    if (uiBufCnt > 0)
                                    {
                                      LocoNet_communication(1); // turn on onboard LocoLED - blink 1x + sensor change
                                      LN_STATUS lnSent = LocoNet.send( &SendPacketSensor[uiBufRdIdx], LN_BACKOFF_MAX - (ucBoardAddrLo % 10)); // trying to differentiate the ln reply time
                                      if (lnSent == LN_DONE) // message sent OK
                                      {
                                  #ifdef DEBUG
                                        // from JMRI 5.12ish LnInterpret() GCA51 RFID-7 size = 12 bytes
                                        Serial.print(F("LN mess sent successfully for RFID tag uid (decoded to verify): "));
                                        // add rfid_hi byte

                                        int start = 5;
                                        int end = 12;
                                  #ifdef JMRI4
                                        start = 5;
                                        end = 7;
                                  #endif

                                        char hexCar[2];
                                        int j, hi;
                                        int rfidHi = SendPacketSensor[uiBufRdIdx].data[end]; // MSbits are transmitted via byte [12]
                                        for (j = start; j < end; j++)                        // print the 7 RFID UID HEX bytes
                                        {
                                          hi = 0x0;
                                          if ((rfidHi >> j) % 2 == 1) hi = 0x80;
                                          sprintf(hexCar, "%02X", SendPacketSensor[uiBufRdIdx].data[j] + hi); // %02X means: pad with leading 0's if required
                                          Serial.print(hexCar); Serial.print(F(" ")); // spacing bytes
                                        }
                                        Serial.println();
                                  #endif

                                        uiBufRdIdx++;
                                        if (uiBufRdIdx == LN_BUFF_LEN)
                                        {
                                          uiBufRdIdx = 0;
                                        }
                                        uiBufCnt--;
                                      } // if(lnSent = LN_DONE)

                                    } // if(uiBufCnt > 0

                                  } // end of Arduino loop()



                                  /********************************** RFID methods ***************************************

                                  ***************************************************************************************************************************
                                     Purpose: calculate the adrr.low and addr.high bytes, needed for the RFID-7 report to Rocrail or other systems.
                                     The software address of the specific port is calculated from the CV's of this port (but we also store it in softwareAddress?!)

                                     rfIndex = index of rfid reader
                                     pIndex = index of SendPacketSensor, 0 or 1 on GCA51
                                  ***************************************************************************************************************************/
                                  void setMessageHeader(uint8_t rfIndex, uint8_t pIndex)
                                  {
                                    uint8_t odd_even;
                                    uint16_t sensorAddr;

                                    SendPacketSensor[rfIndex].data[0] = 0xE4; // OPC - variable length message OPC_LISSY_REP
                                    SendPacketSensor[rfIndex].data[1] = uiLnSendLength;

                                    if (bitRead (svtable.svt.pincfg[pIndex].value2, 5)) odd_even = 2;  // bitread for value2 bit 5 on SV5, SV8, SV11, SV14 etc.
                                    else odd_even = 1;

                                    sensorAddr = (((svtable.svt.pincfg[pIndex].value2 & 0x0F) << 8 ) + (svtable.svt.pincfg[pIndex].value1 << 1 ) + odd_even); // Calculated software address of the port. For Port 1 .value1 == SV4 and .value2 == SV5
                                    //           (SV5 & 0x0F) << 8 == high byte                    +  SV4 << 1 == low byte                   + odd_even       == software-address of the hardware port

                                    // sensorAddr is the complete sensor address.
                                    // Now we send this Address to LocoNet but we must split the port softwareAddress into a high part and a low part
                                    uint8_t addrHi = sensorAddr >> 7;
                                    uint8_t addrLo = sensorAddr & 0x7F;

                                    //#ifdef DEBUG
                                    //  Serial.print ("sensorAddr = "); Serial.println (sensorAddr);
                                    //  Serial.print ("Addr_high  = "); Serial.println (sensorAddr >> 7);
                                    //  Serial.print ("Addr_low   = "); Serial.println (sensorAddr & 0x7F);
                                    //#endif

                                  #ifdef JMRI4                                                                                              // LISSY IR report to JMRI 4.22-5.21
                                    SendPacketSensor[rfIndex].data[2] = 0x00; // short LISSY IR report                                      // category 1 (valid: 0x0 - 0x3)
                                    SendPacketSensor[rfIndex].data[3] = 0x40;                                                               // report type Loco seen. Direction North, South += 0x20
                                    SendPacketSensor[rfIndex].data[4] = addrLo;                                                             // only 1 address byte for reader/sensor, so max. 0x7F = LR126
                                    if (addrHi != 0x0) {
                                      Serial.print ("RFID sensorAddr. "); Serial.print (sensorAddr); Serial.print (" reduced to low byte only: "); Serial.println (addrLo);
                                    }
                                  # else
                                    SendPacketSensor[rfIndex].data[2] = 0x41; // report type unique to RFID-5/7
                                    SendPacketSensor[rfIndex].data[3] = addrHi;                                                             // addr.high for RFID-7 report to Rocrail or JMRI 5.12+
                                    SendPacketSensor[rfIndex].data[4] = addrLo;                                                             // addr.low  for RFID-7 report
                                  #endif

                                  }

                                  /********************************** LocoIO methods ***************************************
                                    Supported .cnfg values in GCA51 v151 see struct configOptions in header

                                    Inputs:
                                    (!bitRead(svtable.svt.pincfg[n].cnfg, 7), active Low
                                    -   7 Toggle Indirect
                                    -  15 Toggle
                                    -  27 Off
                                    -  31 Block detector (default)
                                    -  91 Block detector - delayed
                                    -  103 Push button - active Low - Indirect
                                    -  47 Push button - active Low

                                    Outputs:
                                    (bitRead(svtable.svt.pincfg[n].cnfg, 7)
                                    if bit 0 of .cnfg == 1 then output is high at startup (meaning Off on GCA51 with fixed Active Low)
                                    svt.pincfg[n].value2 bits 4-7 == 1: 1 ==3: 2 (for 2 alternating lights on same software address)
                                    - 128 Fixed 1 - Off             .value2 bits 4-7 = 1
                                    - 129 Fixed 1 - On              .value2 bits 4-7 = 1
                                    - 144 Fixed 1 - Off - Blink     .value2 bits 4-7 = 1
                                    - 145 Fixed 1 - On - Blink      .value2 bits 4-7 = 1

                                    - 128 Fixed 2 - Off             .value2 bits 4-7 = 3
                                    - 129 Fixed 2 - On              .value2 bits 4-7 = 3
                                    - 144 Fixed 2 - Off - Blink     .value2 bits 4-7 = 3
                                    - 145 Fixed 2 - On - Blink      .value2 bits 4-7 = 3
                                    - 192 Block detector
                                    - 208 Block detector - Blink

                                    All LocoIO functions common with GCA50a are in CGA51Func.cpp */

                                  boolean processPeerPacket()
                                  {
                                    // Check it is an OPC_PEER_XFER message
                                    if (LnPacket->px.command != OPC_PEER_XFER) return (false);

                                    // Check it is my destination
                                    if ((LnPacket->px.dst_l != 0 || LnPacket->px.d5 != 0) &&
                                        (LnPacket->px.dst_l != 0x7f || LnPacket->px.d5 != svtable.svt.addr_high) &&
                                        (LnPacket->px.dst_l != svtable.svt.addr_low || LnPacket->px.d5 != svtable.svt.addr_high))
                                    {
                                  #ifdef DEBUG
                                      Serial.println(F("OPC_PEER_XFER not for me!"));
                                      Serial.print(F("LnPacket->px.dst_l: ")); Serial.print(LnPacket->px.dst_l); Serial.print(F(" Addr low: ")); Serial.println(svtable.svt.addr_low);
                                      Serial.print(F("LnPacket->px.d5: ")); Serial.print(LnPacket->px.d5); Serial.print(F(" Addr high: ")); Serial.println(svtable.svt.addr_high);
                                      Serial.print(F("LnPacket->px.dst_h: ")); Serial.print(LnPacket->px.dst_h); Serial.print(F(" Addr high: ")); Serial.println(svtable.svt.addr_high);
                                      Serial.print(F("LnPacket->px.d1: ")); Serial.println(LnPacket->px.d1);
                                      Serial.print(F("LnPacket->px.d2: ")); Serial.println(LnPacket->px.d2);
                                  #endif
                                      return (false);
                                    }

                                    //Set high bits in correct position
                                    bitWrite(LnPacket->px.d1, 7, bitRead(LnPacket->px.pxct1, 0));
                                    bitWrite(LnPacket->px.d2, 7, bitRead(LnPacket->px.pxct1, 1));
                                    bitWrite(LnPacket->px.d3, 7, bitRead(LnPacket->px.pxct1, 2));
                                    bitWrite(LnPacket->px.d4, 7, bitRead(LnPacket->px.pxct1, 3));

                                    bitWrite(LnPacket->px.d5, 7, bitRead(LnPacket->px.pxct2, 0));
                                    bitWrite(LnPacket->px.d6, 7, bitRead(LnPacket->px.pxct2, 1));
                                    bitWrite(LnPacket->px.d7, 7, bitRead(LnPacket->px.pxct2, 2));
                                    bitWrite(LnPacket->px.d8, 7, bitRead(LnPacket->px.pxct2, 3));

                                    //OPC_PEER_XFER D1 -> Command (1=SV_write 2=SV_read)
                                    //OPC_PEER_XFER D2 -> The Register (SV) to read or write

                                    if (LnPacket->px.d1 == 2) // Read
                                    {
                                  #ifdef DEBUG
                                      Serial.print(F("READ ")); Serial.print(LnPacket->px.d2); Serial.print(F(" ")); Serial.print(LnPacket->px.d2 + 1); Serial.print(F(" ")); Serial.println(LnPacket->px.d2 + 2);
                                  #endif

                                      if (LnPacket->px.d2 >= 0) // SV0 contains board config, SV100 is highest SV on LocoIO/GCA51
                                      {
                                        if (LnPacket->px.d2 < 99)
                                        {
                                          sendPeerPacket(svtable.data[LnPacket->px.d2], svtable.data[LnPacket->px.d2 + 1], svtable.data[LnPacket->px.d2 + 2]);
                                          return (true);
                                        } else if (LnPacket->px.d2 == 99) { // A readReply always includes the d2+1 and d2+2 values...
                                          sendPeerPacket(svtable.data[LnPacket->px.d2], svtable.data[LnPacket->px.d2 + 1], 0);
                                          return (true);
                                        } else if (LnPacket->px.d2 == 100) {  // so to read SV100 we must add 2 fake values in the reply
                                          sendPeerPacket(svtable.data[LnPacket->px.d2], 0, 0);
                                          return (true);
                                        } else {
                                          Serial.print(F("Read offset is outside valid range (0-100): ")); Serial.println(LnPacket->px.d2);
                                        }
                                      }
                                    }

                                    if (LnPacket->px.d1 == 1) // Write
                                    {

                                      if (LnPacket->px.d2 >= 0 && LnPacket->px.d2 < 100) // SV 0 contains board config, SV100 (Version) is read only
                                      {
                                        // Store data
                                        svtable.data[LnPacket->px.d2] = LnPacket->px.d4;
                                        // set in EEPROM for persistence
                                        EEPROM.write(LnPacket->px.d2, LnPacket->px.d4);

                                  #ifdef DEBUG
                                        Serial.print(F("WRITE ")); Serial.print(LnPacket->px.d2); Serial.print(F(" <== "));
                                        Serial.print(LnPacket->px.d4); Serial.print(F(" | "));
                                        Serial.print(LnPacket->px.d4, HEX); Serial.print(F(" | "));
                                        Serial.println(LnPacket->px.d4, BIN);
                                  #endif
                                      } else {
                                        Serial.print(F("Write offset is outside valid range (0-99): ")); Serial.println(LnPacket->px.d2);
                                      }

                                      // Reply packet
                                      LocoNet_communication(1); // turn on LocoLED
                                      sendPeerPacket(0x00, 0x00, LnPacket->px.d4);
                                  #ifdef DEBUG
                                      Serial.println(F(">> OPC_PEER_XFER reply sent"));
                                  #endif
                                      return (true);
                                    }

                                    return (false);
                                  }

                                  void sendPeerPacket(uint8_t p0, uint8_t p1, uint8_t p2)
                                  {
                                    lnMsg txPacket;

                                    txPacket.px.command = OPC_PEER_XFER;
                                    txPacket.px.mesg_size = 0x10;
                                    txPacket.px.src = svtable.svt.addr_low;
                                    txPacket.px.dst_l = LnPacket->px.src;
                                    txPacket.px.dst_h = LnPacket->px.dst_h;
                                    txPacket.px.pxct1 = 0x00;
                                    txPacket.px.d1 = LnPacket->px.d1;                       // Original command
                                    txPacket.px.d2 = LnPacket->px.d2;                       // SV requested
                                    txPacket.px.d3 = svtable.data[100];
                                    txPacket.px.d4 = 0x00;
                                    txPacket.px.pxct2 = 0x00;
                                    txPacket.px.d5 = svtable.svt.addr_high;                 // SOURCE high address
                                    txPacket.px.d6 = p0;
                                    txPacket.px.d7 = p1;
                                    txPacket.px.d8 = p2;

                                    //Set high bits in correct position
                                    bitWrite(txPacket.px.pxct1, 0, bitRead(txPacket.px.d1, 7));
                                    bitClear(txPacket.px.d1, 7);
                                    bitWrite(txPacket.px.pxct1, 1, bitRead(txPacket.px.d2, 7));
                                    bitClear(txPacket.px.d2, 7);
                                    bitWrite(txPacket.px.pxct1, 2, bitRead(txPacket.px.d3, 7));
                                    bitClear(txPacket.px.d3, 7);
                                    bitWrite(txPacket.px.pxct1, 3, bitRead(txPacket.px.d4, 7));
                                    bitClear(txPacket.px.d4, 7);
                                    bitWrite(txPacket.px.pxct2, 0, bitRead(txPacket.px.d5, 7));
                                    bitClear(txPacket.px.d5, 7);
                                    bitWrite(txPacket.px.pxct2, 1, bitRead(txPacket.px.d6, 7));
                                    bitClear(txPacket.px.d6, 7);
                                    bitWrite(txPacket.px.pxct2, 2, bitRead(txPacket.px.d7, 7));
                                    bitClear(txPacket.px.d7, 7);
                                    bitWrite(txPacket.px.pxct2, 3, bitRead(txPacket.px.d8, 7));
                                    bitClear(txPacket.px.d8, 7);

                                    LocoNet_communication(1); // turn on LocoLED
                                    LocoNet.send(&txPacket);

                                  #ifdef DEBUG
                                    Serial.println(F("Packet sent!"));
                                  #endif
                                  }

                                  /*********************************************************************************************************************
                                    Purpose:
                                    Description : This call-back function is called from LocoNet.processSwitchSensorMessage
                                                  for all Switch Request messages
                                                  In the LocoNet.processSwitchSensorMessage is a pointer to this function
                                                  The pointer is actually the name of this function
                                                  This function always sends two commands within 0.5 seconds.
                                                  In both commands the Address and Direction are the same, only Output switches from 1 to 0 within this 0.5 second
                                                  This behavior prevents the turnout coil becoming too hot.
                                                  In this function we only deal with steady state outputs, so we only use the variables Direction and Address

                                                  Adapted from GCA51 v150 LocoIO (n=8; n<16) and extra bits checked.
                                                  TODO add support for config Inverted, Nr 1/Nr 2 pairs?
                                  **********************************************************************************************************************/
                                  void notifySwitchRequest( uint16_t Address, uint8_t Output, uint8_t Direction )
                                  {
                                    int n;

                                    Direction ? Direction = 1 : Direction = 0; // Direction must be converted to 0 or 1, not 0 or 32

                                    LocoNet_communication(1); // turn on LocoLED

                                  #ifdef DEBUG
                                    Serial.print(F("Switch Request: "));
                                    Serial.print(Address, DEC);
                                    Serial.print(':');
                                    Serial.print(Direction ? "Closed" : "Thrown");
                                    Serial.print(F(" - "));
                                    Serial.println(Output ? "On" : "Off");
                                  #endif

                                    // Check if Address is assigned on this board, configured as output and same Direction
                                    for (n = 8; n < 16; n++)
                                    {
                                      if ((softwareAddress[n] == Address) && (bitRead(svtable.svt.pincfg[n].cnfg, 7))) // Set up as an Output
                                      {
                                  #ifdef DEBUG
                                        Serial.print(F("Output assigned to port "));
                                        Serial.print(n + 1); Serial.print(F(" and pin ")); Serial.println(pinMap[n]);
                                  #endif
                                        // If pulse (hardware reset) and Direction, only listen for ON message
                                        if ((bitRead(svtable.svt.pincfg[n].cnfg, 3) == 1) && (bitRead(svtable.svt.pincfg[n].value2, 5) == Direction && Output))
                                        {
                                          digitalWrite(pinMap[n], HIGH);
                                          delay(PulseTime);  // pulse delay is board configured: The length of the pulse is then between 1 and 2 * blink pulse length
                                          digitalWrite(pinMap[n], LOW);
                                          break;
                                        }
                                        // If continue and hardware reset and Direction
                                        else if ((bitRead(svtable.svt.pincfg[n].cnfg, 3) == 0) && (bitRead(svtable.svt.pincfg[n].cnfg, 2) == 1 && bitRead(svtable.svt.pincfg[n].value2, 5) == Direction))
                                        {
                                  #ifdef DEBUG
                                          Serial.println(F("Hardware reset output reset")); // pulse duration?
                                  #endif
                                          if (Output)
                                            digitalWrite(pinMap[n], HIGH); // turn off
                                          else
                                            digitalWrite(pinMap[n], LOW);
                                          break;
                                        }
                                        // If continue and software reset, one Direction ON turns on and other Direction ON turns off
                                        // OFF messages are not listened for
                                        else if (bitRead(svtable.svt.pincfg[n].cnfg, 3) == 0 && bitRead(svtable.svt.pincfg[n].cnfg, 2) == 0 && Output)
                                        {
                                          if (!Direction)
                                            digitalWrite(pinMap[n], HIGH);
                                          else
                                            digitalWrite(pinMap[n], LOW);
                                          break;
                                        }
                                      }
                                    }
                                  }

                                  /*********************************************************************************************************************
                                    GCA51 v150 variant, simpler... Also note: [n - 8]
                                  **********************************************************************************************************************/
                                  //void notifySwitchRequest( uint16_t Address, uint8_t Output, uint8_t Direction )
                                  //{
                                  //  int n, i, temp_value1;
                                  //
                                  //   LocoNet_communication(1);                                                                         // turn on LocoLED
                                  //
                                  //  if (Direction > 0) Direction=1;  else Direction = 0;                                               // Direction must be changed to 0 or 1, not 0 or 32
                                  //
                                  //  for (n=8; n<16; n++)                                                                               // Check if Address is assigned on this board, configured as output and same Direction
                                  //  {
                                  //    if ((softwareAddress[n]  == Address) &&  (bitRead(svtable.svt.pincfg[n].cnfg,7) == 1))           // Address OK and setup as Output
                                  //        {
                                  //          #ifdef DEBUG
                                  //          Serial.print ("found port address: "); Serial.println(Address, DEC);
                                  //          #endif
                                  //          break;                                                                                     // found the hardware port
                                  //        }
                                  //  }
                                  //
                                  //    if (Direction) digitalWrite(pinMap[n - 8], HIGH);        // array softwareAddress[16] and pinMap[8] are working together. softwareAddress[16] contains the software addresses of all 16 ports
                                  //    else           digitalWrite(pinMap[n - 8], LOW);         // pinMap[16] has all the 16 hardware pin numbers
                                  //}

                                  /*********************************************************************************************************************
                                    Purpose:      Handle blink timer if output commanded state is ON. Turn output off if commanded state is OFF.
                                    Description : Adapted from GCA51 v150 LocoIO (n=8; n<16) and .cfg bit 4 checked. New in GCA51 v151.

                                    Globals:
                                    blinkRate (Board setting) is in range 0 - 15
                                    blinkPeriod is in range 2000 ms (@0) - 250 ms (@15)
                                    blinkDuration = blinkPeriod/2

                                    Blink config bit 4:
                                    0d144 = 0b10010000
                                    0d145 = 0b10010001
                                    0d208 = 0b11010000
                                    No blink:
                                    0d128 = 0b10000000
                                    0d129 = 0b10000001
                                  **********************************************************************************************************************/
                                  void updateBlink(uint8_t portIdx) {
                                      if ((bitRead(svtable.svt.pincfg[portIdx].cnfg, 7) == 1) && (bitRead(svtable.svt.pincfg[portIdx].cnfg, 4) == 1) && (output_state[portIdx - 8] == 1)) {
                                          // only blink flashing outputs, cnfg 144/145/208, and only if their State is LOW (On)
                                          if (bitRead(svtable.svt.pincfg[portIdx].value2, 5)) { // contact2, state is inverse of contact1
                                              if (((millis() - startBlinkMillis) % (2 * blinkDuration)) < blinkDuration) {
                                                  // write pin only once
                                                  if (blinkState[portIdx - 8] != 0) {
                                                      digitalWrite(pinMap[portIdx - 8], HIGH);
                                                      blinkState[portIdx - 8] = 0;
                                                  }
                                              } else if (blinkState[portIdx - 8] != 1) {
                                                  digitalWrite(pinMap[portIdx - 8], LOW);
                                                  blinkState[portIdx - 8] = 1;
                                              }
                                          } else {
                                              if (((millis() - startBlinkMillis) % (2 * blinkDuration)) < blinkDuration) {
                                                  // write pin only once
                                                  if (blinkState[portIdx - 8] != 1) {
                                                      digitalWrite(pinMap[portIdx - 8], LOW);
                                                      blinkState[portIdx - 8] = 1;
                                                  }
                                              } else if (blinkState[portIdx - 8] != 0) {
                                                  digitalWrite(pinMap[portIdx - 8], HIGH);
                                                  blinkState[portIdx - 8] = 0;
                                              }
                                          }
                                      }
                                  }

    {
        if (bitRead(svtable.svt.pincfg[s_port].cnfg, 7))  // only set outputs
        {
            digitalWrite(pinMap[s_port - 8], LOW);
            output_state[s_port - 8] = 0;
            Serial.print(F("Turned off port "));
            Serial.println(s_port);
        }
        else {
            Serial.print(F("Can't set port "));
            Serial.print(s_port);
            Serial.print(F(" because it is an input."));
        }
    } else {
        Serial.println(F("Enter a port number from 8 to 15"));
    }
  }
  else {
      Serial.println(F("LED off"));
      digitalWrite (LocoLED, LOW);
  }
}

void portAddress()
{
  uint8_t s_port;
  uint16_t s_port_addr;
  char *arg;

  // Serial.println(F("Run portAddress()");
  arg = SCmd.next();
  if (arg != NULL)
  {
    s_port = atoi(arg);  // convert char string to int
    if (s_port > 1 && s_port < 8)
    {
      Serial.print(F("Port "));
      Serial.print(s_port);
      Serial.println(F(" address: N/A"));
      return;
    }
  }
  else {
    Serial.println(F("Enter a port number (0-1, 8-15)"));
    return;
  }

  arg = SCmd.next();
  if (arg != NULL)
  {
    s_port_addr = atol(arg);  // convert char string to int
    if (0 < s_port_addr <= 2048)
    {
      setPortAddress(s_port, s_port_addr, ((svtable.svt.pincfg[s_port].cnfg & 0x80) == 0));
      Serial.print(F("New address set for "));
    }
    else {
      Serial.print(F("Skipping invalid port address: "));
    }
  }
  else {
    Serial.println(arg);
  }
  // print values
  Serial.print(F("Port "));
  Serial.print(s_port);
  Serial.print(F(" address: "));
  Serial.println(softwareAddress[s_port]);
}

void portFunction()
{
  uint8_t s_port;
  uint16_t s_port_func;
  char *arg;

  // Serial.println(F("Run portFunction()"));
  arg = SCmd.next();
  if (arg != NULL)
  {
    s_port = atoi(arg);  // convert char string to int
    if (s_port < 2)
    {
      Serial.print(F("Port "));
      Serial.print(s_port);
      Serial.println(F(" function is fixed (RFID) and can't be set"));
      return;
    }
    if (s_port < 8)
    {
      Serial.print(F("Port "));
      Serial.print(s_port);
      Serial.println(F(" function: N/A"));
      return;
    }
  }
  else {
    Serial.println(F("Enter a port number (8-15)"));
    return;
  }

  arg = SCmd.next();
  if (arg != NULL)
  {
    s_port_func = atol(arg);  // convert char string to int
    // validate
    if (isValidConfig(s_port_func)) {
      // update global vars
      svtable.svt.pincfg[s_port].cnfg = s_port_func;
      svtable.data[3 * (s_port + 1)] = s_port_func;
      // set in EEPROM for persistence
      EEPROM.write(3 * (s_port + 1), s_port_func);
      Serial.print(F("New function set for "));
    }
    else {
      Serial.print(F("Invalid function code: "));
      Serial.println(s_port_func);
      return;
    }
  }
  // print values
  Serial.print(F("Port "));
  Serial.print(s_port);
  Serial.print(F(" function (code): "));
  Serial.println(svtable.svt.pincfg[s_port].cnfg);
}

void portReset()
{
  uint8_t s_port;  // port index, starts at 0
  char *arg;

  // Serial.println(F("Run portReset()"));
  arg = SCmd.next();
  if (arg != NULL)
  {
    s_port = atoi(arg);  // convert char string to int
    if (s_port < 8)
    {
      Serial.print(F("Cannot reset Port "));
      Serial.println(s_port);
      return;
    }
  }
  else {
    Serial.println(F("Enter a port number (8-15)"));
    return;
  }

  // defaults
  uint16_t s_port_addr = s_port;
  uint16_t s_port_func = 128;  // default: output, default off

  setPortAddress(s_port, s_port_addr, false); // check cnfg bit 7 (input?)

  // set function in global vars
  svtable.svt.pincfg[s_port].cnfg = s_port_func;
  svtable.data[3 * (s_port + 1)] = s_port_func;
  // set in EEPROM for persistence
  EEPROM.write(3 * (s_port + 1), s_port_func);

  Serial.print(F("Port ")); Serial.print(s_port); Serial.print(F(" was reset to "));
  // print values
  Serial.print(F("Port "));
  Serial.print(s_port);
  Serial.print(F(" was reset to address: "));
  Serial.print(softwareAddress[s_port]);
  Serial.print(F(", function: "));
  Serial.println(svtable.svt.pincfg[s_port].cnfg);
}

void moduleAddress()
{
  uint8_t s_board_lo;
  uint8_t s_board_hi = 1;  // hi board address always 1 on GCA51
  char *arg;

  // Serial.println(F("Run moduleAddress()"));
  arg = SCmd.next();
  if (arg != NULL)
  {
    s_board_lo = atoi(arg);  // convert char string to int
    if (s_board_lo > 255 || s_board_lo < 1 || s_board_hi == 80)  // 80/1 is reserved LocoBuffer address
    {
      Serial.print(F("Invalid board low address: "));
      Serial.println(s_board_lo);
      Serial.println(F("Enter a value between 1 and 255, excluding 80."));
      return;
    }

    //    arg = SCmd.next();  // for LocoIO GCA50a
    //    if (arg != NULL)
    //    {
    //      s_board_hi = atoi(arg);  // convert char string to int
    //      if (s_board_hi > 255 || s_board_hi < 1)
    //      {
    //        Serial.print(F("Invalid board high address: "));
    //        Serial.println(s_board_hi);
    //        Serial.println(F("Enter a value between 1 and 255 (default: 1)."));
    //        return;
    //      }
    // indent next block and add } for GCA50a variable board high address

    // Set address in global vars
    svtable.svt.addr_low = s_board_lo;
    svtable.svt.addr_high = s_board_hi;
    // set in EEPROM for persistence
    EEPROM.write(1, s_board_lo);
    EEPROM.write(2, 1);

    Serial.println(F("New board address set."));
//    }
  }

  // print values
  Serial.print(F("Module lo/hi address: "));
  Serial.print(svtable.svt.addr_low); Serial.print(F("/")); Serial.println(svtable.svt.addr_high);
}

// Board Blink Rate
void moduleBlinkRate()
{
  uint8_t s_board_blink;
  char *arg;

  // Serial.println(F("Run moduleBlinkRate()"));
  arg = SCmd.next();
  if (arg != NULL)
  {
    s_board_blink = atoi(arg);  // convert char string to int
    if (s_board_blink > 15 || s_board_blink < 0)
    {
      Serial.print(F("Invalid board blink rate: "));
      Serial.println(s_board_blink);
      Serial.println(F("Enter a value between 0 (slow) and 15 (fast)."));
      return;
    }

    // Update global vars
    blinkRate = s_board_blink;
    blinkDuration = 1000 - 30 * blinkRate;
    svtable.data[0] = ((blinkRate * 16) | (svtable.data[0] & 0x0F)); // retain bits 0-3
    // set cnfg in EEPROM
    EEPROM.write(0, svtable.data[0]);

    Serial.println(F("New board blink rate set."));
  }

  // print values
  Serial.print(F("Module blink rate: "));
  Serial.println(svtable.data[0] >> 4);
}

void serialHelp()
{
  Serial.println(F("GCA51 Serial Commands Help"));
  Serial.println(F("==="));
  Serial.println(F("H+Enter: Display this command help"));
  Serial.println(F("MA+Enter: Display module board low/high address"));
  Serial.println(F("MA 82+Enter: Set module board address to 82/1 (fixed hi addr."));
  Serial.println(F("MB 6+Enter: Set module blink rate to 6"));
  Serial.println(F("MB+Enter: Display module blink rate"));
  Serial.println(F("P 2+Enter: Display software address of port 2"));
  Serial.println(F("P 2 100+Enter: Set software address of port 2 to 100"));
  Serial.println(F("F 2+Enter: Display function of port 2 (code)"));
  Serial.println(F("F 2 128+Enter: Set function of port 2 to 128 =output Off (checks for valid codes: from 15 up to 208)"));
  Serial.println(F("OFF 2+Enter: Turn port 2 Off"));
  Serial.println(F("ON+Enter: Turn onboard LED On"));
  Serial.println(F("Z 2+Enter: Factory Reset port 2 (address and function)"));
  Serial.println(F("==="));
}

// This gets set as the default handler, and gets called when no other command matches.
// SerialCommand Advanced uses a default handler that receives the command string.
// Use a signature that accepts the command buffer. If your installed SerialCommand
// variant uses a different signature adjust accordingly.
void unrecognized(char *command)
{
  Serial.print(F("What? Unrecognized command: "));
  if (command && command[0]) Serial.println(command);
  else Serial.println();
  Serial.println(F(">> Enter H for Command Help"));
}

// util for SerialCommand callbacks
void setPortAddress(uint8_t s_port, uint16_t s_port_addr, bool isInput)
{
  // split port address
  uint16_t newValue1 = (s_port_addr - 1) & 0x7F;
  uint16_t newValue2 = (s_port_addr & 780) >> 7;  // 4 high bits
  if (isInput) newValue2 = newValue2 | 0x10;  // sensor bit 4 (input)
  if (s_port_addr % 2 == 0) newValue2 = newValue2 | 0x20;  // even bit 5

  svtable.svt.pincfg[s_port].value1 = newValue1; // low byte
  svtable.svt.pincfg[s_port].value2 = newValue2; // high byte, only change bits 0-3
  // update global vars
  softwareAddress[s_port] = s_port_addr;
  svtable.data[(3 * (s_port + 1)) + 1] = newValue1;
  svtable.data[(3 * (s_port + 1)) + 2] = newValue2;
  // set in EEPROM for persistence
  EEPROM.write((3 * (s_port + 1)) + 1, newValue1);
  EEPROM.write((3 * (s_port + 1)) + 2, newValue2);
}
#endif

/********************** SETUP *************************/
// TODO extract a GCA51 setup() method
void setup()
{
  uint8_t n;
  uint32_t uiStartTimer;
  uint16_t uiElapsedDelay;
  uint16_t uiSerialOKDelay = 5000;
  pinMode (LocoLED, OUTPUT);                    // LocoLED pin to indicate LocoNet communication

  // start_setup();  // Start values of the board in LocoGCA51.cpp <<<< Lib not available, copied from latest GCA50a
  // lib rfid2ln boardSetup() assumes 1 RFID reader per board, so we must override

  // Configure the serial port
  Serial.begin(9600); // Initialize serial communications with the PC (old bootloader baud or monitor garbage after flashing; on a new Nano use 115200 bd)

  Serial.print(F("GCA51 v.")); Serial.println(VERSION);
#ifdef JMRI4
  Serial.println(F("Firmware set up to send JMRI 4.22-5.12 compatible LISSY IR messages (only 2 RFID tag bytes used)."));
#endif
  uiStartTimer = millis();
  do { // wait for the serial interface, max 1 second.
    uiElapsedDelay = millis() - uiStartTimer;
  } while ((!Serial) && (uiElapsedDelay < uiSerialOKDelay)); // Do nothing if no serial port is opened (added for Arduinos based on ATMEGA32U4)

  if (Serial) { // serial interface OK
    bSerialOk = true;
    Serial.println(F("************************************************"));
  }

  // Initialize the LocoNet interface
  LocoNet.init(LN_TX_PIN); // Use explicit naming of the Tx Pin to avoid confusion

  // Load config from EEPROM
  svtable.svt.board_cnfg = EEPROM.read(0); // contains board blink rate, etc.
  svtable.svt.addr_low = EEPROM.read(1);
  svtable.svt.addr_high = EEPROM.read(2);

#ifdef DEBUG
  Serial.println(F("Start reading EEPROM into svtable.data"));
#endif
  for (n = 0; n < 101; n++) {
    svtable.data[n] = EEPROM.read(n);  // Read the values of SV0 till SV100. The values in EEPROM were OK or standardised in start_setup()
#ifdef DEBUG
    Serial.print(n); Serial.print(F(": ")); Serial.println(svtable.data[n]);
#endif
  }

  // Check for a valid config
  if (svtable.data[100] != VERSION || svtable.svt.addr_low < 1 || svtable.svt.addr_low > 240 || svtable.svt.addr_high != 1 ) // GCA51 addr_high fixed 1
  {
    svtable.data[100] = VERSION;
    svtable.svt.addr_low = ucBoardAddrLo;
    svtable.svt.addr_high = ucBoardAddrHi;
    EEPROM.write(0, 0); // HDL LocoIO compatible board config (stores: refresh at power on, blink rate, etc.)
    EEPROM.write(1, svtable.svt.addr_low);
    EEPROM.write(2, svtable.svt.addr_high);
    EEPROM.write(99, 0); // init JMRI LocoIO decoder storage of o-bits
    EEPROM.write(100, VERSION); // HDL LocoIO compatible SV100, readOnly from LocoNet
    // ReadCV returns offset x, x+1 and x+2 so we simulate returned values in processPeerPacket()

    Serial.println(F("Version mismatch; EEPROM was reset to defaults."));
  }
  else
  {
    // Configure I/O

    CalculateAddress(); // Calculate software addresses of pins and store in global variable softwareAddress[16]. Prints config to Console

    // load board settings from SV0
    // from Public_Domain_HDL_LocoIO definition:
    //    <variable CV="0" mask="VVVVXXXX" item="Blink Rate" default="0"> DONE, see blinkRate
    //        <label>Blink Rate:</label> 0=slow to 15=fast
    //    <variable CV="0" mask="XXXVXXXX" item="Board Active High" default="0"> ALWAYS ACTIVE LOW - NO CONFIG
    //        <tooltip>Default: unselected = Active Low</tooltip>
    //    <variable CV="0" mask="XXXXVVXX" item="Action Mode" default="0"> NOT USED - ALWAYS 0
    //    <variable CV="0" mask="XXXXXXVX" item="Alternate Mode" default="0">
    //        0 = Fixed; 1 = Alternating
    //        <tooltip>Button sends alternating or fixed code</tooltip>
    //    <variable CV="0" mask="XXXXXXXV" item="Port Refresh" default="0">

    blinkRate = (svtable.data[0] >> 4);  // actual blinkPeriod was matched to an HDL LocoIO
    blinkDuration = 1000 - 60 * blinkRate; // use 50% of blinkPeriod. See also FlashTime const
    startBlinkMillis = millis();
#ifdef DEBUG
    Serial.print(F("Board blink rate: ")); Serial.print(blinkRate); Serial.print( ". blink period: "); Serial.print(blinkDuration * 2); Serial.println(F(" ms"));
#endif

    alternateMode = svtable.data[0] & 0x2;
    portRefresh = svtable.data[0] & 0x1;

    Serial.println(F("LocoIO functions compatible with v148/149"));

    // Configure I/O pins and give outputs a start value
#ifdef DEBUG
    Serial.println(F("Initializing pins..."));
#endif
    for (n = 8; n < 16; n++) // The first 8 I/O ports were already set up and not available to users,
      // except to set addresses of ports 0 and 1 (RFID sensor ports).
      // The actual hardware Nano pin numbers are declared in the global variable pinMap[]
    {
      if (bitRead(svtable.svt.pincfg[n].cnfg, 7))                                         // if cnfg bit 7 == 1, pin is an Output
      {
        pinMode(pinMap[n - 8], OUTPUT);
        if (bitRead(svtable.svt.pincfg[n].cnfg, 0)) {                                     // if cnfg bit 0 == 1 the output is HIGH at startup
          output_state[n - 8] = 1;                                                          // store for updateBlink
          digitalWrite(pinMap[n - 8], HIGH);
        } else {                                                                          // else the output is LOW at startup
          output_state[n - 8] = 0;                                                          // store for updateBlink
          digitalWrite(pinMap[n - 8], LOW);
        }
      } else {                                                                            // if cnfg bit 7 is 0, pin is an Input
        pinMode(pinMap[n - 8], INPUT_PULLUP);
        bitWrite(svtable.svt.pincfg[n].value2, 4, 1);  // block detector, no pulse contact
      }
      inpTimer[n] = 0; // timer initialization

      InitialiseInterrupt();                           // (only) inputs will get an interrupt
    }
  }
  Serial.print(F("Module lo/hi address: ")); Serial.print(svtable.svt.addr_low); Serial.print(F("/")); Serial.println(svtable.svt.addr_high);

#ifdef SERIAL_CMD
  // Setup callbacks for SerialCommand commands
  SCmd.addCommand("ON",turnOn);          // No arg. turns on ESP onboard LED/Two num args. turns output on
  SCmd.addCommand("OFF",turnOff);        // No arg. turns off ESP onboard LED/Two num args. turns output off
  SCmd.addCommand("MA",moduleAddress);   // No arg. Reads/One num args. sets module address and echos new setting
  SCmd.addCommand("MB",moduleBlinkRate); // No arg. Reads/One num args. sets module blink rate and echos new setting
  SCmd.addCommand("P",portAddress);      // One num arg. Reads/Two num args. sets port address and echos new setting
  SCmd.addCommand("F",portFunction);     // One num arg. Reads/Two num args. sets port function and echos new setting
  SCmd.addCommand("Z",portReset);        // One num arg. Resets port address + function to defaults and echos new setting
  SCmd.addCommand("H",serialHelp);       // Display Serial Commands Help
  SCmd.setDefaultHandler(unrecognized);  // Handler for unmatched command (says "What?")
#endif

  // ********************************** init RFID **********************************

  SPI.begin();                                       // Init SPI bus

#if USE_INTERRUPT
  regVal = 0xA0; //rx irq
#endif

  /*
     Only initialisation; all readers should be initialised before
     any communication
  */
  for (int i = 0; i < NR_OF_RFID_PORTS; i++) {
    mfrc522[i].PCD_Init(mfrc522Cs[i], RST_PIN);
  }

  /* Detect the active readers. If version read != 0xFF => reader active */
  for (int i = 0; i < NR_OF_RFID_PORTS; i++) {
    byte readReg = mfrc522[i].PCD_ReadRegister(mfrc522[i].VersionReg);

    if (bSerialOk) {
      Serial.print(F("RFID Reader [RC522-"));
      Serial.print(i + 1);
    }

    if ((readReg == 0x00) || (readReg == 0xFF) || (readReg == 0x7F)) { // reader missing
      if (bSerialOk) {
        Serial.println(F("] absent"));
      }
    } else {
      if (bSerialOk) {
        Serial.print(F("] present; version = "));
        Serial.println(readReg, HEX);
      }
      if (0 == uiActReaders) { // save the index of the first active reader
        uiFirstReaderIdx = i;
        uiRfidPort = uiFirstReaderIdx; // initialize the starting reader counter
      }
      uiActReaders++;
      //calcSenAddr(i); // stores rfid reader address (not the port) in ucAddrHiSen[i] and ucAddrLoSen[i] <<<<<<<<<<<<<< wrong arrays, replaced for GCA51

#if USE_INTERRUPT
      pinMode(mfrc522Irq[i], INPUT_PULLUP);

      /*
          Allow the ... irq to be propagated to the IRQ pin
          For test purposes propagate the IdleIrq and loAlert
      */
      mfrc522[i].PCD_WriteRegister(mfrc522[i].ComIEnReg, regVal);

      delay(10);
      attachInterrupt(digitalPinToInterrupt(mfrc522Irq[i]), readCard[i](), FALLING);
      bNewInt[i] = false;
#endif
    } //if(readReg)
  } //for(uint8_t i = 0

  if (bSerialOk) {
    Serial.println(F("************************************************"));
  }

  // **************************** External Interrupts *****************************
  // needed for inputs?

} // end of setup()


/************************ MAIN LOOP () *************************/
void loop()
{
  uint8_t n;
  static unsigned long IO_timing[8];                   // array[8] with Pulse- or Debounce timing for each IO-port
  //static unsigned long CurrentTime;                    // time at this moment
  static byte remember_input[8];                       // remembers which input was active.  After "waittime" the program will reset this input(s)

  LocoNet_communication(0);                            // turn off LocoLED when the wait time has expired

  /***************************** Handle LocoNet Messages ********************************
     Address programming over LocoNet
     compare to GCA50a
  */

  LnPacket = LocoNet.receive();                        // Check for any received LocoNet packets
  if (LnPacket)
  {
#ifdef DEBUG
    if (bSerialOk) {
      Serial.print(F("Received LN mess. "));
      dump_byte_array(LnPacket->data, LnPacket->data[1]);
      Serial.println();
    }
#endif

    if (!LocoNet.processSwitchSensorMessage(LnPacket)) // check for PEER packet if this packet was not a Switch or Sensor Message
    {
      processPeerPacket();                             // method copied from NCaldes GCA50a
    }
  }

#ifdef SERIAL_CMD
  // check for serial commands
  SCmd.readSerial();     // We don't do much, just process serial commands
#endif

  /********************************** OUTPUTS *******************************************
    handled by call-back function notifySwitchRequest to LocoNet.processSwitchSensorMessage
    blinking outputs are checked in the next for loop

   ******************************* HANDLE INPUTS *****************************************
    handles: (delayed) block detectors, toggles/buttons direct/indirect
    TODO switch point feedback contact1/contact 2, alternating code for bush buttons (board config)
  */
  for (n = 8; n < 16; n++)                                                                           // Check I/O ports 8 - 15. I/O ports 0 - 7 are used for the communication with the RFID equipment
  {
    updateBlink(n);                                                                                  // override pin state for blinking outputs

    if ((IO_timing[n - 8] == 0) && (!bitRead(svtable.svt.pincfg[n].cnfg, 7)))                        // no WaitTime active && port is an input
    {
      if (IO_status[n - 8] == 1)                                                                     // IO_status contains the last known value. At the ISR's this array is filled with new input information
      {
        IO_timing[n - 8] = millis();                                                                 // input is active, start timer
        LocoNet_communication(1);                                                                    // turn on LocoLED
        bitWrite(svtable.svt.pincfg[n].value2, 4, IO_status[n - 8]);                                 // Store state in input[n].value2 bit 4 because the next LocoNet.send (OPC_INPUT_REP.... function needs this information

        if (svtable.svt.pincfg[n].cnfg & 0x7) // pushbutton/toggle input (15 or 39 or 47) or turnout feedback 1/2 (23 or 55)
        {
          if (svtable.svt.pincfg[n].cnfg & 0x8) // direct: OPC_SW_REQ (0xB0)
          {
            LocoNet.send(OPC_SW_REQ, svtable.svt.pincfg[n].value1, svtable.svt.pincfg[n].value2);     // Send the input[n] change to LocoNet
          } else {                                                                                    // indirect: OPC_SW_REP (0xB1) 47
            LocoNet.send(OPC_SW_REP, svtable.svt.pincfg[n].value1, svtable.svt.pincfg[n].value2);     // Send the input[n] change to LocoNet
          }
        } else {  //if (svtable.svt.pincfg[n].cnfg & 0x1) // if block detector input active low (31 or 91) - default
          LocoNet.send(OPC_INPUT_REP, svtable.svt.pincfg[n].value1, svtable.svt.pincfg[n].value2);    // Send the input[n] change to LocoNet
        }
#ifdef DEBUG
        if (bSerialOk) {
          Serial.println(F("Sent out input as LN mess. "));
        }
#endif
      }
    }

    if ((IO_timing[n - 8] > 0) && ((millis() - IO_timing[n - 8]) > WaitTime))                         // Did we wait longer then the WaitTime?
    { // from LOCOIO docs: Remark: The switch-off delay depends on the established blinking rate.
      IO_timing[n - 8] = 0;                                                                           // reset WaitTime
      IO_status[n - 8] = 0;                                                                           // make input (hall-sensor) inactive after WaitTime
      LocoNet_communication(1);                                                                       // turn on LocoLED
      bitWrite(svtable.svt.pincfg[n].value2, 4, IO_status[n - 8]);                                    // Store state in input[n].value2 bit 4 because the next LocoNet.send (OPC_INPUT_REP.... function needs this information
      LocoNet.send(OPC_INPUT_REP, svtable.svt.pincfg[n].value1, svtable.svt.pincfg[n].value2);        // Send the input[n] change to LocoNet
    }
  }

  /********************************** HANDLE RFID ***************************************/
  unsigned char i = 0, j = 0;

  //    SendPacketSensor[i].data[0]    =  0xE4; //OPC - variable length message
  //    SendPacketSensor[i].data[1]    =  Length of the message,  14 bytes
  //    SendPacketSensor[i].data[2]    =  0x41; //report type
  //    SendPacketSensor[i].data[3]    =  sensor address high
  //    SendPacketSensor[i].data[4]    =  sensor address low
  //    SendPacketSensor[i].data[5-11] =  data bytes 4 .. 11, total 7 bytes
  //    SendPacketSensor[i].data[12]   =  RFID-HI, all MSB bits of the data bytes
  //    SendPacketSensor[i].data[13]   =  checksum byte of the RFID-7 report


  /********* Check the RFID readers *************/

  // v151 added flexible loop, copied from rfid2ln, renamed uiAddrSenFull[i] to softwareAddress[i]
  if (uiActReaders > 0) {
    if (uiBufCnt < LN_BUFF_LEN - 1) { // if buffer not full
#if USE_INTERRUPT
      if (bNewInt[uiRfidPort]) {
        bNewInt[uiRfidPort] = false;
#else
      if (mfrc522[uiRfidPort].PICC_IsNewCardPresent()) {
#endif

        if (mfrc522[uiRfidPort].PICC_ReadCardSerial()) // if tag data
        {
          if (uiNrEmptyReads[uiRfidPort] > 2) { // send a uid only once
            //if (! compareUid( mfrc522[uiRfidPort].uid.uidByte, oldUid[uiRfidPort], mfrc522[uiRfidPort].uid.size)) // if the card-ID differs from the previous card-ID - original GCA51
            //{
            // set sensor Active/LOW (see rfid2ln)
            bitWrite(svtable.svt.pincfg[uiRfidPort].value2, 4, 0x0); // Store state in input[uiRfidPort].value2 bit 4 because the next LocoNet.send(OPC_INPUT_REP, ) function needs this info
            LocoNet.send(OPC_INPUT_REP, svtable.svt.pincfg[uiRfidPort].value1, svtable.svt.pincfg[uiRfidPort].value2); // Send the state change to LocoNet
            Serial.println();
            Serial.print(F("Sending sensor state ACTIVE. Address: ")); Serial.println(softwareAddress[uiRfidPort], DEC);
            bSensorActive[uiRfidPort] = true;

            if (bSerialOk) { // Show some details of the PICC (that is: the tag/card)
              Serial.print(F("Port: "));
              Serial.print(uiRfidPort);
              Serial.print(F(" Card UID:"));
              dump_byte_array(mfrc522[uiRfidPort].uid.uidByte, mfrc522[uiRfidPort].uid.size);
              Serial.println();
            }

            // GCA51 v151 code updated for latest rfid2ln
            setMessageHeader(uiBufWrIdx, uiRfidPort);
            // fills SendPacketSensor[i].data[0] till .data[4] with data. Address used is the port software address of uiRfidPort.

#ifdef JMRI4

            SendPacketSensor[uiBufWrIdx].data[7] = 0;                                                    // clear the byte for the MS bits of the data bytes
            // Fill SendPacketSensor.data[5-6] with 2 data bytes from the RFID card UID (becomes the Id Tag in JMRI).
            // Note: works as hi and lo bytes so must flip. Only 7 bits per LocoNet byte
            if (mfrc522[uiRfidPort].uid.size > 1)
            {
              SendPacketSensor[uiBufWrIdx].data[5] = mfrc522[uiRfidPort].uid.uidByte[1] & 0x7F;          // lowAddress. LocoNet bytes have only 7 bits;
              SendPacketSensor[uiBufWrIdx].data[6] = mfrc522[uiRfidPort].uid.uidByte[2] & 0x7F;          // highAddress. LocoNet bytes have only 7 bits;
            }
            // no room for MSB but onlu make unique
            SendPacketSensor[uiBufWrIdx].data[7] = 0xFF;                                                 // Reset the checksum data byte
            for (j = 0; j < 7; j++)
            {
              SendPacketSensor[uiBufWrIdx].data[7] ^= SendPacketSensor[uiBufWrIdx].data[j];              // calculate the checksum for header + data of the RFID-7 message
            }

#else
            SendPacketSensor[uiBufWrIdx].data[12] = 0;                                                    // clear the byte for the MS bits of the data bytes
            for (i = 0, j = 5; i < UID_LEN; i++, j++)                                                     // Fill SendPacketSensor.data[5-12] with 7 data bytes information from the RFID card
            {
              if (mfrc522[uiRfidPort].uid.size > i)
              {
                SendPacketSensor[uiBufWrIdx].data[j] = mfrc522[uiRfidPort].uid.uidByte[i] & 0x7F;         // LocoNet bytes have only 7 bits;
                // MSbit is transmitted in the SendPacket.data[10] = LnMessage[12])
                if (mfrc522[uiRfidPort].uid.uidByte[i] & 0x80)                                            // if there is an MSB-bit in the data-byte
                {
                  SendPacketSensor[uiBufWrIdx].data[12] |= 1 << i;                                        // bring this MSB-bit to the last databyte [12], together with the other MSB-bits
                }
              } else {
                SendPacketSensor[uiBufWrIdx].data[j] = 0;
              }
            } // for (uint8_t i=0, j=5

            SendPacketSensor[uiBufWrIdx].data[13] = 0xFF;                                                   // Reset the checksum data byte
            for (j = 0; j < 13; j++)
            {
              SendPacketSensor[uiBufWrIdx].data[13] ^= SendPacketSensor[uiBufWrIdx].data[j];                // calculate the checksum for header + data of the RFID-7 message
            }
#endif
#ifdef DEBUG
            if (bSerialOk) {
              Serial.print(F("Port ")); Serial.print(uiRfidPort); Serial.print(F(" built LN mess.: "));
              dump_byte_array(SendPacketSensor[uiBufWrIdx].data, uiLnSendLength);
              Serial.println();
            }
#endif

            uiBufWrIdx++;
            if (uiBufWrIdx == LN_BUFF_LEN)
            {
              uiBufWrIdx = 0;
            }
            uiBufCnt++;
            //} // if(!compareUid( mfrc522[uiRfidPort] - from v150 code

          } // if(uiNrEmptyReads[uiRfidPort] > 2)

          uiNrEmptyReads[uiRfidPort] = 0;
        } // if(mfrc522[uiRfidPort].PICC_ReadCardSerial())

#if USE_INTERRUPT
        //clearInt(mfrc522[uiRfidPort]);
        //activateRec(mfrc522[uiRfidPort]); // rearm the reading part of the mfrc522
#endif
      } else { // if newCard / newInt
        /* Reset the sensor indication in Rocrail => RFID can be used as a normal sensor */

        if (uiNrEmptyReads[uiRfidPort] == MAX_EMPTY_READS)
        {
          if (bSensorActive[uiRfidPort])
          {
#ifdef DEBUG
            if (bSerialOk) {
              Serial.print(F("Sending sensor state INACTIVE. Address: ")); Serial.println(softwareAddress[uiRfidPort], DEC); Serial.println(); // spacer
            }
#endif
            // set sensor Inactive/HIGH (see rfid2ln)
            bitWrite(svtable.svt.pincfg[uiRfidPort].value2, 4, 0x1); // Store state in input[n].value2 bit because the next LocoNet.send (OPC_INPUT_REP... function needs this information
            LocoNet.send(OPC_INPUT_REP, svtable.svt.pincfg[uiRfidPort].value1, svtable.svt.pincfg[uiRfidPort].value2); // Send the state change to LocoNet
          }

        } //if(uiNrEmptyReads

        if (uiNrEmptyReads[uiRfidPort] <= (MAX_EMPTY_READS + 1)) {
          uiNrEmptyReads[uiRfidPort]++;
        } // if ( !rc mfrc522.PICC_ReadCard
      } // else if ( mfrc522.PICC_IsNewCardPresent()

      copyUid(mfrc522[uiRfidPort].uid.uidByte, oldUid[uiRfidPort], mfrc522[uiRfidPort].uid.size);     // fill oldUid with the latest card-ID, send just once in 2 sec.
      resetUid[uiRfidPort] = millis() + 2000; // record the time. After 2 seconds the main loop() releases the blockade on the same rfid ID

      // Halt PICCs
      mfrc522[uiRfidPort].PICC_HaltA();
      // Stop encryption on PCD
      mfrc522[uiRfidPort].PCD_StopCrypto1();

      if (resetUid[uiRfidPort] < millis())
      {
        oldUid[uiRfidPort][0] = 0;                                                                // Release, after 2 seconds, the blockade on the same rfid ID for Reader[i]
        oldUid[uiRfidPort][1] = 0;                                                                // 2 zeros at start of UID never seen, so enough to pass
      }

      uiRfidPort++;
      if (uiRfidPort == uiActReaders + uiFirstReaderIdx) { // set index for next loop(). Check only connected readers
        uiRfidPort = uiFirstReaderIdx;
      }

      // Arduino IDE signals 1 too many } caused by #if USE_INTERRUPT at head of RFID if
    } //if(uiBufCnt < LN_BUFF_LEN

  } //if(uiActReaders > 0) - end of RFID read

  /******************** SEND **************************
     Send the tag data on the LocoNet bus
     Total message size is 14 bytes, including 7 RFID UID bytes
  */
  if (uiBufCnt > 0)
  {
    LocoNet_communication(1); // turn on onboard LocoLED - blink 1x + sensor change
    LN_STATUS lnSent = LocoNet.send( &SendPacketSensor[uiBufRdIdx], LN_BACKOFF_MAX - (ucBoardAddrLo % 10)); // trying to differentiate the ln reply time
    if (lnSent == LN_DONE) // message sent OK
    {
#ifdef DEBUG
      // from JMRI 5.12ish LnInterpret() GCA51 RFID-7 size = 12 bytes
      Serial.print(F("LN mess sent successfully for RFID tag uid (decoded to verify): "));
      // add rfid_hi byte

      int start = 5;
      int end = 12;
#ifdef JMRI4
      start = 5;
      end = 7;
#endif

      char hexCar[2];
      int j, hi;
      int rfidHi = SendPacketSensor[uiBufRdIdx].data[end]; // MSbits are transmitted via byte [12]
      for (j = start; j < end; j++)                        // print the 7 RFID UID HEX bytes
      {
        hi = 0x0;
        if ((rfidHi >> j) % 2 == 1) hi = 0x80;
        sprintf(hexCar, "%02X", SendPacketSensor[uiBufRdIdx].data[j] + hi); // %02X means: pad with leading 0's if required
        Serial.print(hexCar); Serial.print(F(" ")); // spacing bytes
      }
      Serial.println();
#endif

      uiBufRdIdx++;
      if (uiBufRdIdx == LN_BUFF_LEN)
      {
        uiBufRdIdx = 0;
      }
      uiBufCnt--;
    } // if(lnSent = LN_DONE)

  } // if(uiBufCnt > 0

} // end of Arduino loop()



/********************************** RFID methods ***************************************

***************************************************************************************************************************
   Purpose: calculate the adrr.low and addr.high bytes, needed for the RFID-7 report to Rocrail or other systems.
   The software address of the specific port is calculated from the CV's of this port (but we also store it in softwareAddress?!)

   rfIndex = index of rfid reader
   pIndex = index of SendPacketSensor, 0 or 1 on GCA51
***************************************************************************************************************************/
void setMessageHeader(uint8_t rfIndex, uint8_t pIndex)
{
  uint8_t odd_even;
  uint16_t sensorAddr;

  SendPacketSensor[rfIndex].data[0] = 0xE4; // OPC - variable length message OPC_LISSY_REP
  SendPacketSensor[rfIndex].data[1] = uiLnSendLength;

  if (bitRead (svtable.svt.pincfg[pIndex].value2, 5)) odd_even = 2;  // bitread for value2 bit 5 on SV5, SV8, SV11, SV14 etc.
  else odd_even = 1;

  sensorAddr = (((svtable.svt.pincfg[pIndex].value2 & 0x0F) << 8 ) + (svtable.svt.pincfg[pIndex].value1 << 1 ) + odd_even); // Calculated software address of the port. For Port 1 .value1 == SV4 and .value2 == SV5
  //           (SV5 & 0x0F) << 8 == high byte                    +  SV4 << 1 == low byte                   + odd_even       == software-address of the hardware port

  // sensorAddr is the complete sensor address.
  // Now we send this Address to LocoNet but we must split the port softwareAddress into a high part and a low part
  uint8_t addrHi = sensorAddr >> 7;
  uint8_t addrLo = sensorAddr & 0x7F;

  //#ifdef DEBUG
  //  Serial.print ("sensorAddr = "); Serial.println (sensorAddr);
  //  Serial.print ("Addr_high  = "); Serial.println (sensorAddr >> 7);
  //  Serial.print ("Addr_low   = "); Serial.println (sensorAddr & 0x7F);
  //#endif

#ifdef JMRI4                                                                                              // LISSY IR report to JMRI 4.22-5.21
  SendPacketSensor[rfIndex].data[2] = 0x00; // short LISSY IR report                                      // category 1 (valid: 0x0 - 0x3)
  SendPacketSensor[rfIndex].data[3] = 0x40;                                                               // report type Loco seen. Direction North, South += 0x20
  SendPacketSensor[rfIndex].data[4] = addrLo;                                                             // only 1 address byte for reader/sensor, so max. 0x7F = LR126
  if (addrHi != 0x0) {
    Serial.print ("RFID sensorAddr. "); Serial.print (sensorAddr); Serial.print (" reduced to low byte only: "); Serial.println (addrLo);
  }
# else
  SendPacketSensor[rfIndex].data[2] = 0x41; // report type unique to RFID-5/7
  SendPacketSensor[rfIndex].data[3] = addrHi;                                                             // addr.high for RFID-7 report to Rocrail or JMRI 5.12+
  SendPacketSensor[rfIndex].data[4] = addrLo;                                                             // addr.low  for RFID-7 report
#endif

}

/********************************** LocoIO methods ***************************************
  Supported .cnfg values in GCA51 v151 see struct configOptions in header

  Inputs:
  (!bitRead(svtable.svt.pincfg[n].cnfg, 7), active Low
  -   7 Toggle Indirect
  -  15 Toggle
  -  27 Off
  -  31 Block detector (default)
  -  91 Block detector - delayed
  -  103 Push button - active Low - Indirect
  -  47 Push button - active Low

  Outputs:
  (bitRead(svtable.svt.pincfg[n].cnfg, 7)
  if bit 0 of .cnfg == 1 then output is high at startup (meaning Off on GCA51 with fixed Active Low)
  svt.pincfg[n].value2 bits 4-7 == 1: 1 ==3: 2 (for 2 alternating lights on same software address)
  - 128 Fixed 1 - Off             .value2 bits 4-7 = 1
  - 129 Fixed 1 - On              .value2 bits 4-7 = 1
  - 144 Fixed 1 - Off - Blink     .value2 bits 4-7 = 1
  - 145 Fixed 1 - On - Blink      .value2 bits 4-7 = 1

  - 128 Fixed 2 - Off             .value2 bits 4-7 = 3
  - 129 Fixed 2 - On              .value2 bits 4-7 = 3
  - 144 Fixed 2 - Off - Blink     .value2 bits 4-7 = 3
  - 145 Fixed 2 - On - Blink      .value2 bits 4-7 = 3
  - 192 Block detector
  - 208 Block detector - Blink

  All LocoIO functions common with GCA50a are in CGA51Func.cpp */

boolean processPeerPacket()
{
  // Check it is an OPC_PEER_XFER message
  if (LnPacket->px.command != OPC_PEER_XFER) return (false);

  // Check it is my destination
  if ((LnPacket->px.dst_l != 0 || LnPacket->px.d5 != 0) &&
      (LnPacket->px.dst_l != 0x7f || LnPacket->px.d5 != svtable.svt.addr_high) &&
      (LnPacket->px.dst_l != svtable.svt.addr_low || LnPacket->px.d5 != svtable.svt.addr_high))
  {
#ifdef DEBUG
    Serial.println(F("OPC_PEER_XFER not for me!"));
    Serial.print(F("LnPacket->px.dst_l: ")); Serial.print(LnPacket->px.dst_l); Serial.print(F(" Addr low: ")); Serial.println(svtable.svt.addr_low);
    Serial.print(F("LnPacket->px.d5: ")); Serial.print(LnPacket->px.d5); Serial.print(F(" Addr high: ")); Serial.println(svtable.svt.addr_high);
    Serial.print(F("LnPacket->px.dst_h: ")); Serial.print(LnPacket->px.dst_h); Serial.print(F(" Addr high: ")); Serial.println(svtable.svt.addr_high);
    Serial.print(F("LnPacket->px.d1: ")); Serial.println(LnPacket->px.d1);
    Serial.print(F("LnPacket->px.d2: ")); Serial.println(LnPacket->px.d2);
#endif
    return (false);
  }

  //Set high bits in correct position
  bitWrite(LnPacket->px.d1, 7, bitRead(LnPacket->px.pxct1, 0));
  bitWrite(LnPacket->px.d2, 7, bitRead(LnPacket->px.pxct1, 1));
  bitWrite(LnPacket->px.d3, 7, bitRead(LnPacket->px.pxct1, 2));
  bitWrite(LnPacket->px.d4, 7, bitRead(LnPacket->px.pxct1, 3));

  bitWrite(LnPacket->px.d5, 7, bitRead(LnPacket->px.pxct2, 0));
  bitWrite(LnPacket->px.d6, 7, bitRead(LnPacket->px.pxct2, 1));
  bitWrite(LnPacket->px.d7, 7, bitRead(LnPacket->px.pxct2, 2));
  bitWrite(LnPacket->px.d8, 7, bitRead(LnPacket->px.pxct2, 3));

  //OPC_PEER_XFER D1 -> Command (1=SV_write 2=SV_read)
  //OPC_PEER_XFER D2 -> The Register (SV) to read or write

  if (LnPacket->px.d1 == 2) // Read
  {
#ifdef DEBUG
    Serial.print(F("READ ")); Serial.print(LnPacket->px.d2); Serial.print(F(" ")); Serial.print(LnPacket->px.d2 + 1); Serial.print(F(" ")); Serial.println(LnPacket->px.d2 + 2);
#endif

    if (LnPacket->px.d2 >= 0) // SV0 contains board config, SV100 is highest SV on LocoIO/GCA51
    {
      if (LnPacket->px.d2 < 99)
      {
        sendPeerPacket(svtable.data[LnPacket->px.d2], svtable.data[LnPacket->px.d2 + 1], svtable.data[LnPacket->px.d2 + 2]);
        return (true);
      } else if (LnPacket->px.d2 == 99) { // A readReply always includes the d2+1 and d2+2 values...
        sendPeerPacket(svtable.data[LnPacket->px.d2], svtable.data[LnPacket->px.d2 + 1], 0);
        return (true);
      } else if (LnPacket->px.d2 == 100) {  // so to read SV100 we must add 2 fake values in the reply
        sendPeerPacket(svtable.data[LnPacket->px.d2], 0, 0);
        return (true);
      } else {
        Serial.print(F("Read offset is outside valid range (0-100): ")); Serial.println(LnPacket->px.d2);
      }
    }
  }

  if (LnPacket->px.d1 == 1) // Write
  {

    if (LnPacket->px.d2 >= 0 && LnPacket->px.d2 < 100) // SV 0 contains board config, SV100 (Version) is read only
    {
      // Store data
      svtable.data[LnPacket->px.d2] = LnPacket->px.d4;
      // set in EEPROM for persistence
      EEPROM.write(LnPacket->px.d2, LnPacket->px.d4);

#ifdef DEBUG
      Serial.print(F("WRITE ")); Serial.print(LnPacket->px.d2); Serial.print(F(" <== "));
      Serial.print(LnPacket->px.d4); Serial.print(F(" | "));
      Serial.print(LnPacket->px.d4, HEX); Serial.print(F(" | "));
      Serial.println(LnPacket->px.d4, BIN);
#endif
    } else {
      Serial.print(F("Write offset is outside valid range (0-99): ")); Serial.println(LnPacket->px.d2);
    }

    // Reply packet
    LocoNet_communication(1); // turn on LocoLED
    sendPeerPacket(0x00, 0x00, LnPacket->px.d4);
#ifdef DEBUG
    Serial.println(F(">> OPC_PEER_XFER reply sent"));
#endif
    return (true);
  }

  return (false);
}

void sendPeerPacket(uint8_t p0, uint8_t p1, uint8_t p2)
{
  lnMsg txPacket;

  txPacket.px.command = OPC_PEER_XFER;
  txPacket.px.mesg_size = 0x10;
  txPacket.px.src = svtable.svt.addr_low;
  txPacket.px.dst_l = LnPacket->px.src;
  txPacket.px.dst_h = LnPacket->px.dst_h;
  txPacket.px.pxct1 = 0x00;
  txPacket.px.d1 = LnPacket->px.d1;                       // Original command
  txPacket.px.d2 = LnPacket->px.d2;                       // SV requested
  txPacket.px.d3 = svtable.data[100];
  txPacket.px.d4 = 0x00;
  txPacket.px.pxct2 = 0x00;
  txPacket.px.d5 = svtable.svt.addr_high;                 // SOURCE high address
  txPacket.px.d6 = p0;
  txPacket.px.d7 = p1;
  txPacket.px.d8 = p2;

  //Set high bits in correct position
  bitWrite(txPacket.px.pxct1, 0, bitRead(txPacket.px.d1, 7));
  bitClear(txPacket.px.d1, 7);
  bitWrite(txPacket.px.pxct1, 1, bitRead(txPacket.px.d2, 7));
  bitClear(txPacket.px.d2, 7);
  bitWrite(txPacket.px.pxct1, 2, bitRead(txPacket.px.d3, 7));
  bitClear(txPacket.px.d3, 7);
  bitWrite(txPacket.px.pxct1, 3, bitRead(txPacket.px.d4, 7));
  bitClear(txPacket.px.d4, 7);
  bitWrite(txPacket.px.pxct2, 0, bitRead(txPacket.px.d5, 7));
  bitClear(txPacket.px.d5, 7);
  bitWrite(txPacket.px.pxct2, 1, bitRead(txPacket.px.d6, 7));
  bitClear(txPacket.px.d6, 7);
  bitWrite(txPacket.px.pxct2, 2, bitRead(txPacket.px.d7, 7));
  bitClear(txPacket.px.d7, 7);
  bitWrite(txPacket.px.pxct2, 3, bitRead(txPacket.px.d8, 7));
  bitClear(txPacket.px.d8, 7);

  LocoNet_communication(1); // turn on LocoLED
  LocoNet.send(&txPacket);

#ifdef DEBUG
  Serial.println(F("Packet sent!"));
#endif
}

/*********************************************************************************************************************
  Purpose:
  Description : This call-back function is called from LocoNet.processSwitchSensorMessage
                for all Switch Request messages
                In the LocoNet.processSwitchSensorMessage is a pointer to this function
                The pointer is actually the name of this function
                This function always sends two commands within 0.5 seconds.
                In both commands the Address and Direction are the same, only Output switches from 1 to 0 within this 0.5 second
                This behavior prevents the turnout coil becoming too hot.
                In this function we only deal with steady state outputs, so we only use the variables Direction and Address

                Adapted from GCA51 v150 LocoIO (n=8; n<16) and extra bits checked.
                TODO add support for config Inverted, Nr 1/Nr 2 pairs?
**********************************************************************************************************************/
void notifySwitchRequest( uint16_t Address, uint8_t Output, uint8_t Direction )
{
  int n;

  Direction ? Direction = 1 : Direction = 0; // Direction must be converted to 0 or 1, not 0 or 32

  LocoNet_communication(1); // turn on LocoLED

#ifdef DEBUG
  Serial.print(F("Switch Request: "));
  Serial.print(Address, DEC);
  Serial.print(':');
  Serial.print(Direction ? "Closed" : "Thrown");
  Serial.print(F(" - "));
  Serial.println(Output ? "On" : "Off");
#endif

  // Check if Address is assigned on this board, configured as output and same Direction
  for (n = 8; n < 16; n++)
  {
    if ((softwareAddress[n] == Address) && (bitRead(svtable.svt.pincfg[n].cnfg, 7))) // Set up as an Output
    {
#ifdef DEBUG
      Serial.print(F("Output assigned to port "));
      Serial.print(n + 1); Serial.print(F(" and pin ")); Serial.println(pinMap[n]);
#endif
      // If pulse (hardware reset) and Direction, only listen for ON message
      if ((bitRead(svtable.svt.pincfg[n].cnfg, 3) == 1) && (bitRead(svtable.svt.pincfg[n].value2, 5) == Direction && Output))
      {
        digitalWrite(pinMap[n], HIGH);
        delay(PulseTime);  // pulse delay is board configured: The length of the pulse is then between 1 and 2 * blink pulse length
        digitalWrite(pinMap[n], LOW);
        break;
      }
      // If continue and hardware reset and Direction
      else if ((bitRead(svtable.svt.pincfg[n].cnfg, 3) == 0) && (bitRead(svtable.svt.pincfg[n].cnfg, 2) == 1 && bitRead(svtable.svt.pincfg[n].value2, 5) == Direction))
      {
#ifdef DEBUG
        Serial.println(F("Hardware reset output reset")); // pulse duration?
#endif
        if (Output)
          digitalWrite(pinMap[n], HIGH); // turn off
        else
          digitalWrite(pinMap[n], LOW);
        break;
      }
      // If continue and software reset, one Direction ON turns on and other Direction ON turns off
      // OFF messages are not listened for
      else if (bitRead(svtable.svt.pincfg[n].cnfg, 3) == 0 && bitRead(svtable.svt.pincfg[n].cnfg, 2) == 0 && Output)
      {
        if (!Direction)
          digitalWrite(pinMap[n], HIGH);
        else
          digitalWrite(pinMap[n], LOW);
        break;
      }
    }
  }
}

/*********************************************************************************************************************
  GCA51 v150 variant, simpler... Also note: [n - 8]
**********************************************************************************************************************/
//void notifySwitchRequest( uint16_t Address, uint8_t Output, uint8_t Direction )
//{
//  int n, i, temp_value1;
//
//   LocoNet_communication(1);                                                                         // turn on LocoLED
//
//  if (Direction > 0) Direction=1;  else Direction = 0;                                               // Direction must be changed to 0 or 1, not 0 or 32
//
//  for (n=8; n<16; n++)                                                                               // Check if Address is assigned on this board, configured as output and same Direction
//  {
//    if ((softwareAddress[n]  == Address) &&  (bitRead(svtable.svt.pincfg[n].cnfg,7) == 1))           // Address OK and setup as Output
//        {
//          #ifdef DEBUG
//          Serial.print ("found port address: "); Serial.println(Address, DEC);
//          #endif
//          break;                                                                                     // found the hardware port
//        }
//  }
//
//    if (Direction) digitalWrite(pinMap[n - 8], HIGH);        // array softwareAddress[16] and pinMap[8] are working together. softwareAddress[16] contains the software addresses of all 16 ports
//    else           digitalWrite(pinMap[n - 8], LOW);         // pinMap[16] has all the 16 hardware pin numbers
//}

/*********************************************************************************************************************
  Purpose:      Handle blink timer if output commanded state is ON. Turn output off if commanded state is OFF.
  Description : Adapted from GCA51 v150 LocoIO (n=8; n<16) and .cfg bit 4 checked. New in GCA51 v151.

  Globals:
  blinkRate (Board setting) is in range 0 - 15
  blinkPeriod is in range 2000 ms (@0) - 250 ms (@15)
  blinkDuration = blinkPeriod/2

  Blink config bit 4:
  0d144 = 0b10010000
  0d145 = 0b10010001
  0d208 = 0b11010000
  No blink:
  0d128 = 0b10000000
  0d129 = 0b10000001
**********************************************************************************************************************/
void updateBlink(uint8_t portIdx) {
    if ((bitRead(svtable.svt.pincfg[portIdx].cnfg, 7) == 1) && (bitRead(svtable.svt.pincfg[portIdx].cnfg, 4) == 1) && (output_state[portIdx - 8] == 1)) {
        // only blink flashing outputs, cnfg 144/145/208, and only if their State is LOW (On)
        if (bitRead(svtable.svt.pincfg[portIdx].value2, 5)) { // contact2, state is inverse of contact1
            if (((millis() - startBlinkMillis) % (2 * blinkDuration)) < blinkDuration) {
                // write pin only once
                if (blinkState[portIdx - 8] != 0) {
                    digitalWrite(pinMap[portIdx - 8], HIGH);
                    blinkState[portIdx - 8] = 0;
                }
            } else if (blinkState[portIdx - 8] != 1) {
                digitalWrite(pinMap[portIdx - 8], LOW);
                blinkState[portIdx - 8] = 1;
            }
        } else {
            if (((millis() - startBlinkMillis) % (2 * blinkDuration)) < blinkDuration) {
                // write pin only once
                if (blinkState[portIdx - 8] != 1) {
                    digitalWrite(pinMap[portIdx - 8], LOW);
                    blinkState[portIdx - 8] = 1;
                }
            } else if (blinkState[portIdx - 8] != 0) {
                digitalWrite(pinMap[portIdx - 8], HIGH);
                blinkState[portIdx - 8] = 0;
            }
        }
    }
}
