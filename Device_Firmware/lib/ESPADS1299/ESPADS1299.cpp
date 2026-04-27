//
//  ESPADS1299DIAISY.cpp   ARDUINO LIBRARY FOR COMMUNICATING WITH TWO
//  DAISY-CHAINED ESPADS1299 BOARDS
//
//  Created by Conor Russomanno, Luke Travis, and Joel Murphy. Summer, 2013
//
//  Extended by Chip Audette through April 2014
//

// #include "pins_arduino.h"
#include "ESPADS1299.h"

void ESPADS1299::initialize(int _DRDY, int _RST, int _FREQ, boolean _isDaisy)
{
	isDaisy = _isDaisy;
	DRDY = _DRDY;
	FREQ = _FREQ;
	int RST = _RST;

	delay(50); // recommended power up sequence requiers Tpor (~32mS)
	pinMode(RST, OUTPUT);
	digitalWrite(RST, LOW);
	delayMicroseconds(4);
	digitalWrite(RST, HIGH);
	delayMicroseconds(20);

	// **** ----- SPI Setup ----- **** //

	//	spiADS = new SPIClass(spiADS);
	spiADS.begin(ADS_SCLK, ADS_MISO, ADS_MOSI, ADS_SS); // SCLK, MISO, MOSI, SS
	pinMode(SS, OUTPUT);
	_spisettings = SPISettings(FREQ * 1000000, MSBFIRST, SPI_MODE1);

	// **** ----- End of SPI Setup ----- **** //

	// initalize the  data ready chip select and reset pins:
	pinMode(DRDY, INPUT);
	//    pinMode(CS, OUTPUT);

	//	digitalWrite(SS,HIGH);
	digitalWrite(RST, HIGH);
}

// System Commands
void ESPADS1299::WAKEUP()
{
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);
	spiADS.transfer(_WAKEUP);
	digitalWrite(SS, HIGH);
	delayMicroseconds(3); // must wait 4 tCLK cycles before sending another command (Datasheet, pg. 35)
	spiADS.endTransaction();
}

void ESPADS1299::STANDBY()
{ // only allowed to send WAKEUP after sending STANDBY
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);
	spiADS.transfer(_STANDBY);
	digitalWrite(SS, HIGH);
	spiADS.endTransaction();
}

void ESPADS1299::RESET()
{ // reset all the registers to default settings
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);
	spiADS.transfer(_RESET);
	delayMicroseconds(12); // must wait 18 tCLK cycles to execute this command (Datasheet, pg. 35)
	digitalWrite(SS, HIGH);
	spiADS.endTransaction();

	//    char data[1];
	//    data[0] = _RESET;
	//    uint8_t out[sizeof(data)];
	//    spiTransferBytes(spi, (uint8_t *)data, out,sizeof(data));
	//    delayMicroseconds(12);
}

void ESPADS1299::START()
{ // start data conversion
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);
	spiADS.transfer(_START);
	digitalWrite(SS, HIGH);
	spiADS.endTransaction();
	delayMicroseconds(4); // >=4 tCLK before next command (Datasheet, pg. 35)
}

void ESPADS1299::STOP()
{ // stop data conversion
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);
	spiADS.transfer(_STOP);
	digitalWrite(SS, HIGH);
	spiADS.endTransaction();
	delayMicroseconds(4); // >=4 tCLK before next command (Datasheet, pg. 35)
}

void ESPADS1299::RDATAC()
{
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);
	spiADS.transfer(_RDATAC);
	digitalWrite(SS, HIGH);
	delayMicroseconds(3);
	spiADS.endTransaction();

	//    char data[1];
	//    data[0] = _RDATAC;
	//    uint8_t out[sizeof(data)];
	//    spiTransferBytes(spi, (uint8_t *)data, out,sizeof(data));
}
void ESPADS1299::SDATAC()
{
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);
	spiADS.transfer(_SDATAC);
	delayMicroseconds(12);
	digitalWrite(SS, HIGH);
	//    delayMicroseconds(3);   //must wait 4 tCLK cycles after executing this command (Datasheet, pg. 37)
	spiADS.endTransaction();

	//    char data[1];
	//    data[0] = _SDATAC;
	//    uint8_t out[sizeof(data)];
	//    spiTransferBytes(spi, (uint8_t *)data, out,sizeof(data));
}

// Register Read/Write Commands
byte ESPADS1299::getDeviceID()
{ // simple hello world com check
	byte data = RREG(0x00);
	if (verbose)
	{ // verbose otuput
		Serial.print(F("Device ID "));
		printHex(data);
	}
	return data;
}

byte ESPADS1299::RREG(byte _address)
{									//  reads ONE register at _address
	byte opcode1 = _address + 0x20; //  RREG expects 001rrrrr where rrrrr = _address
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);					   //  open SPI
	spiADS.transfer(opcode1);				   //  opcode1
	spiADS.transfer(0x00);					   //  opcode2
	regData[_address] = spiADS.transfer(0x00); //  update mirror location with returned byte
	digitalWrite(SS, HIGH);
	spiADS.endTransaction(); //  close SPI
	if (verbose)
	{ //  verbose output
		printRegisterName(_address);
		printHex(_address);
		Serial.print(", ");
		printHex(regData[_address]);
		Serial.print(", ");
		for (byte j = 0; j < 8; j++)
		{
			Serial.print(bitRead(regData[_address], 7 - j));
			if (j != 7)
				Serial.print(", ");
		}

		Serial.println();
	}
	return regData[_address]; // return requested register value
}

// Read more than one register starting at _address
void ESPADS1299::RREGS(byte _address, byte _numRegistersMinusOne)
{
	//	for(byte i = 0; i < 0x17; i++){
	//		regData[i] = 0;					//  reset the regData array
	//	}
	byte opcode1 = _address + 0x20; //  RREG expects 001rrrrr where rrrrr = _address
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);					//  open SPI
	spiADS.transfer(opcode1);				//  opcode1
	spiADS.transfer(_numRegistersMinusOne); //  opcode2

	for (int i = 0; i <= _numRegistersMinusOne; i++)
	{
		regData[_address + i] = spiADS.transfer(0x00); //  add register byte to mirror array
	}
	digitalWrite(SS, HIGH);
	delayMicroseconds(3);
	spiADS.endTransaction(); //  close SPI
	if (verbose)
	{ //  verbose output
		for (int i = 0; i <= _numRegistersMinusOne; i++)
		{
			printRegisterName(_address + i);
			printHex(_address + i);
			Serial.print(", ");
			printHex(regData[_address + i]);
			Serial.print(", ");
			for (int j = 0; j < 8; j++)
			{
				Serial.print(bitRead(regData[_address + i], 7 - j));
				if (j != 7)
					Serial.print(", ");
			}
			Serial.println();
		}
	}
}

void ESPADS1299::WREG(byte _address, byte _value)
{									//  Write ONE register at _address
	byte opcode1 = _address + 0x40; //  WREG expects 010rrrrr where rrrrr = _address
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);	  //  open SPI
	spiADS.transfer(opcode1); //  Send WREG command & address
	spiADS.transfer(0x00);	  //	Send number of registers to read -1
	spiADS.transfer(_value);  //  Write the value to the register
	digitalWrite(SS, HIGH);
	spiADS.endTransaction(); //  close SPI
	delayMicroseconds(4);	 // >=4 tCLK before next command (Datasheet, pg. 35)

	regData[_address] = _value; //  update the mirror array
	if (verbose)
	{ //  verbose output
		Serial.print(F("Register "));
		printHex(_address);
		Serial.println(F(" modified."));
	}
}

void ESPADS1299::WREGS(byte _address, byte _numRegistersMinusOne)
{
	byte opcode1 = _address + 0x40; //  WREG expects 010rrrrr where rrrrr = _address
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);					//  open SPI
	spiADS.transfer(opcode1);				//  Send WREG command & address
	spiADS.transfer(_numRegistersMinusOne); //	Send number of registers to read -1
	for (int i = _address; i <= (_address + _numRegistersMinusOne); i++)
	{
		spiADS.transfer(regData[i]); //  Write to the registers
	}
	digitalWrite(SS, HIGH);
	spiADS.endTransaction(); //  close SPI
	if (verbose)
	{
		Serial.print(F("Registers "));
		printHex(_address);
		Serial.print(F(" to "));
		printHex(_address + _numRegistersMinusOne);
		Serial.println(F(" modified"));
	}
}

void ESPADS1299::updateChannelData()
{
	byte inByte;
	int nchan = 8;

	// Clear channel data before reading
	for (int i = 0; i < 16; i++)
	{
		channelData[i] = 0;
	}

	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW);

	// READ STATUS (3 bytes)
	stat_1 = 0;
	for (int i = 0; i < 3; i++)
	{
		inByte = spiADS.transfer(0x00);
		stat_1 = (stat_1 << 8) | inByte;
	}

	// READ CHANNEL DATA (8 channels × 3 bytes each)
	for (int i = 0; i < 8; i++)
	{
		// Clear channel before reading its 3 bytes
		long chValue = 0;
		for (int j = 0; j < 3; j++)
		{
			inByte = spiADS.transfer(0x00);
			chValue = (chValue << 8) | inByte;
		}
		channelData[i] = chValue;
	}

	digitalWrite(SS, HIGH);
	spiADS.endTransaction();

	if (isDaisy)
	{
		nchan = 16;
		spiADS.beginTransaction(_spisettings);
		digitalWrite(SS, LOW);

		// READ STATUS FROM SECOND ADS IN DAISY LINE
		stat_2 = 0;
		for (int i = 0; i < 3; i++)
		{
			inByte = spiADS.transfer(0x00);
			stat_2 = (stat_2 << 8) | inByte;
		}

		// READ CHANNEL DATA FROM SECOND ADS (channels 8-15)
		for (int i = 8; i < 16; i++)
		{
			long chValue = 0;
			for (int j = 0; j < 3; j++)
			{
				inByte = spiADS.transfer(0x00);
				chValue = (chValue << 8) | inByte;
			}
			channelData[i] = chValue;
		}

		digitalWrite(SS, HIGH);
		spiADS.endTransaction();
	}

	// reformat the numbers
	for (int i = 0; i < nchan; i++)
	{ // convert 3 byte 2's compliment to 4 byte 2's compliment
		if (bitRead(channelData[i], 23) == 1)
		{
			channelData[i] |= 0xFF000000;
		}
		else
		{
			channelData[i] &= 0x00FFFFFF;
		}
	}
}

// read data
void ESPADS1299::RDATA()
{ //  use in Stop Read Continuous mode when DRDY goes low
	byte inByte;
	stat_1 = 0; //  clear the status registers
	stat_2 = 0;
	int nchan = 8; // assume 8 channel.  If needed, it automatically changes to 16 automatically in a later block.
	spiADS.beginTransaction(_spisettings);
	digitalWrite(SS, LOW); //  open SPI
	spiADS.transfer(_RDATA);

	// READ CHANNEL DATA FROM FIRST ADS IN DAISY LINE
	for (int i = 0; i < 3; i++)
	{ //  read 3 byte status register (1100+LOFF_STATP+LOFF_STATN+GPIO[7:4])
		inByte = spiADS.transfer(0x00);
		stat_1 = (stat_1 << 8) | inByte;
	}

	for (int i = 0; i < 8; i++)
	{
		for (int j = 0; j < 3; j++)
		{ //  read 24 bits of channel data from 1st ADS in 8 3 byte chunks
			inByte = spiADS.transfer(0x00);
			channelData[i] = (channelData[i] << 8) | inByte;
		}
	}

	if (isDaisy)
	{
		nchan = 16;

		// READ CHANNEL DATA FROM SECOND ADS IN DAISY LINE
		for (int i = 0; i < 3; i++)
		{ //  read 3 byte status register (1100+LOFF_STATP+LOFF_STATN+GPIO[7:4])
			inByte = spiADS.transfer(0x00);
			stat_2 = (stat_1 << 8) | inByte;
		}

		for (int i = 8; i < 16; i++)
		{
			for (int j = 0; j < 3; j++)
			{ //  read 24 bits of channel data from 2nd ADS in 8 3 byte chunks
				inByte = spiADS.transfer(0x00);
				channelData[i] = (channelData[i] << 8) | inByte;
			}
		}
	}

	for (int i = 0; i < nchan; i++)
	{ // convert 3 byte 2's compliment to 4 byte 2's compliment
		if (bitRead(channelData[i], 23) == 1)
		{
			channelData[i] |= 0xFF000000;
		}
		else
		{
			channelData[i] &= 0x00FFFFFF;
		}
	}
}

// String-Byte converters for RREG and WREG
void ESPADS1299::printRegisterName(byte _address)
{
	if (_address == ID)
	{
		Serial.print(F("ID, ")); // the "F" macro loads the string directly from Flash memory, thereby saving RAM
	}
	else if (_address == CONFIG1)
	{
		Serial.print(F("CONFIG1, "));
	}
	else if (_address == CONFIG2)
	{
		Serial.print(F("CONFIG2, "));
	}
	else if (_address == CONFIG3)
	{
		Serial.print(F("CONFIG3, "));
	}
	else if (_address == LOFF)
	{
		Serial.print(F("LOFF, "));
	}
	else if (_address == CH1SET)
	{
		Serial.print(F("CH1SET, "));
	}
	else if (_address == CH2SET)
	{
		Serial.print(F("CH2SET, "));
	}
	else if (_address == CH3SET)
	{
		Serial.print(F("CH3SET, "));
	}
	else if (_address == CH4SET)
	{
		Serial.print(F("CH4SET, "));
	}
	else if (_address == CH5SET)
	{
		Serial.print(F("CH5SET, "));
	}
	else if (_address == CH6SET)
	{
		Serial.print(F("CH6SET, "));
	}
	else if (_address == CH7SET)
	{
		Serial.print(F("CH7SET, "));
	}
	else if (_address == CH8SET)
	{
		Serial.print(F("CH8SET, "));
	}
	else if (_address == BIAS_SENSP)
	{
		Serial.print(F("BIAS_SENSP, "));
	}
	else if (_address == BIAS_SENSN)
	{
		Serial.print(F("BIAS_SENSN, "));
	}
	else if (_address == LOFF_SENSP)
	{
		Serial.print(F("LOFF_SENSP, "));
	}
	else if (_address == LOFF_SENSN)
	{
		Serial.print(F("LOFF_SENSN, "));
	}
	else if (_address == LOFF_FLIP)
	{
		Serial.print(F("LOFF_FLIP, "));
	}
	else if (_address == LOFF_STATP)
	{
		Serial.print(F("LOFF_STATP, "));
	}
	else if (_address == LOFF_STATN)
	{
		Serial.print(F("LOFF_STATN, "));
	}
	else if (_address == GPIO)
	{
		Serial.print(F("GPIO, "));
	}
	else if (_address == MISC1)
	{
		Serial.print(F("MISC1, "));
	}
	else if (_address == MISC2)
	{
		Serial.print(F("MISC2, "));
	}
	else if (_address == CONFIG4)
	{
		Serial.print(F("CONFIG4, "));
	}
}

// //SPI communication methods
// byte ESPADS1299::spiADS.transfer(byte _data) {
// 	cli();
//     SPDR = _data;
//     while (!(SPSR & _BV(SPIF)))
//         ;
// 	sei();
//     return SPDR;
// }

// Used for printing HEX in verbose feedback mode
void ESPADS1299::printHex(byte _data)
{
	Serial.print("0x");
	if (_data < 0x10)
		Serial.print("0");
	Serial.print(_data, HEX);
}

//-------------------------------------------------------------------//
//-------------------------------------------------------------------//
//-------------------------------------------------------------------//
