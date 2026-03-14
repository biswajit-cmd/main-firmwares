/*
 * RFID.c
 *
 *  Created on: 02-Jun-2023
 *      Author: Administrator
 */

#include "RFID.h"
#include "peripherals.h"
#include "delay.h"

uint8_t read_address(uint8_t address)
{
	uint8_t temp_address = address | 0x80;
	return temp_address;
}

void PCD_WriteRegister(pcd_register reg, uint8_t value)
{
	uint8_t tempWrite[2] = {0};
	tempWrite[0] = (uint8_t)reg;
	tempWrite[1] = value;

	GPIO_PinWrite(GPIO2, 11U, 0U);

	masterXfer.txData      = tempWrite;
	masterXfer.rxData      = NULL;
	masterXfer.dataSize    = 2;
//	masterXfer.configFlags = LPSPI1_PERIPHERAL | kLPSPI_MasterByteSwap;

	LPSPI_MasterTransferBlocking(LPSPI2_PERIPHERAL, &masterXfer);

	GPIO_PinWrite(GPIO2, 11U, 1U);

//	for(long int j=0; j<1000; j++){}
}

void PCD_WriteRegisterMultiple(pcd_register reg, uint8_t count, uint8_t values[])
{
	uint8_t tempWrite[count+1];
	tempWrite[0] = (uint8_t)reg;
	for(int j=0; j<count; j++)
		tempWrite[j+1] = values[j];

	GPIO_PinWrite(GPIO2, 11U, 0U);

	masterXfer.txData      = tempWrite;
	masterXfer.rxData      = NULL;
	masterXfer.dataSize    = count+1;
//	masterXfer.configFlags = LPSPI1_PERIPHERAL | kLPSPI_MasterByteSwap;

	LPSPI_MasterTransferBlocking(LPSPI2_PERIPHERAL, &masterXfer);

	GPIO_PinWrite(GPIO2, 11U, 1U);

//	for(long int j=0; j<1000; j++){}
}

uint8_t PCD_ReadRegister(pcd_register reg)
{
	uint8_t tempRead = 0;
	uint8_t address = ((uint8_t)reg) | 0x80;
	GPIO_PinWrite(GPIO2, 11U, 0U);

	masterXfer.txData      = &address;
	masterXfer.rxData      = NULL;
	masterXfer.dataSize    = 1;
//	masterXfer.configFlags = LPSPI1_PERIPHERAL | kLPSPI_MasterByteSwap;

	LPSPI_MasterTransferBlocking(LPSPI2_PERIPHERAL, &masterXfer);

	masterXfer.txData      = NULL;
	masterXfer.rxData      = &tempRead;
	masterXfer.dataSize    = 1;
//	masterXfer.configFlags = LPSPI1_PERIPHERAL | kLPSPI_MasterByteSwap;

	LPSPI_MasterTransferBlocking(LPSPI2_PERIPHERAL, &masterXfer);

	GPIO_PinWrite(GPIO2, 11U, 1U);

	for(long int j=0; j<800; j++){}

	return tempRead;
}

void PCD_ReadRegisterMultiple(pcd_register reg, uint8_t count, uint8_t values[], uint8_t rxAlign)
{
	if(count == 0)
		return;
	if (rxAlign) {		// Only update bit positions rxAlign..7 in values[0]
		uint8_t mask = (0xFF << rxAlign) & 0xFF;			// Create bit mask for bit positions rxAlign..7
		uint8_t value = PCD_ReadRegister(reg);				// Read value and tell that we want to read the same address again.
		values[0] = (values[0] & ~mask) | (value & mask);	// Apply mask to both current value of values[0] and the new data in value.
	}
	for(int index = 1; index<count; index++)
		values[index] = PCD_ReadRegister(reg);
}

void PCD_Init()
{
	bool hardReset = false;

	writeTxData[0] = TxModeReg;
	writeTxData[1] = 0x0;
	writeTxData[2] = RxModeReg;
	writeTxData[3] = 0x0;
	writeTxData[4] = ModWidthReg;
    writeTxData[5] = 0x26;
	writeTxData[6] = TModeReg;
	writeTxData[7] = 0x80;
	writeTxData[8] = TPrescalerReg;
	writeTxData[9] = 0xA9;
	writeTxData[10] = TReloadRegH;
	writeTxData[11] = 0x03;
	writeTxData[12] = TReloadRegL;
	writeTxData[13] = 0xE8;
	writeTxData[14] = TxASKReg;
	writeTxData[15] = 0x40;
	writeTxData[16] = ModeReg;
	writeTxData[17] = 0x3D;

	if (!hardReset) { // Perform a soft reset if we haven't triggered a hard reset above.
		PCD_Reset();
	}

	for(int j=0; j<18; j+=2)
		PCD_WriteRegister(writeTxData[j], writeTxData[j+1]);

    PCD_AntennaOn();
}

void PCD_AntennaOn()
{
	uint8_t value = PCD_ReadRegister(TxControlReg);
	if((value & 0x03) != 0x03)
		PCD_WriteRegister(TxControlReg, value | 0x03);
}

void PCD_Reset() {
	PCD_WriteRegister(CommandReg, PCD_SoftReset);	// Issue the SoftReset command.
	// The datasheet does not mention how long the SoftRest command takes to complete.
	// But the MFRC522 might have been in soft power-down mode (triggered by bit 4 of CommandReg)
	// Section 8.8.2 in the datasheet says the oscillator start-up time is the start up time of the crystal + 37,74μs. Let us be generous: 50ms.
	uint8_t count = 0;
	do {
		// Wait for the PowerDown bit in CommandReg to be cleared (max 3x50ms)
//		for(int j=0; j<600000; j++){}
		while(true)
		{
			timeout_flag[10] = 1;
			if(timeout_complete_flag[15])
			{
				timeout_complete_flag[15] = 0;
				timeout_counter[16] = 0;
				timeout_flag[10] = 0;
				break;
			}
//			if(!delay6Completed)
//				Delay(150000, &delay6Completed);
//			else
//			{
//				delay6Completed = false;
//				break;
//			}
		}
	} while ((PCD_ReadRegister(CommandReg) & (1 << 4)) && (++count) < 3);
} // End PCD_Reset()

bool PICC_IsNewCardPresent() {
	uint8_t bufferATQA[2];
	uint8_t bufferSize = sizeof(bufferATQA);

	// Reset baud rates
	PCD_WriteRegister(TxModeReg, 0x00);
	PCD_WriteRegister(RxModeReg, 0x00);
	// Reset ModWidthReg
	PCD_WriteRegister(ModWidthReg, 0x26);

	statuscode result = PICC_RequestA(bufferATQA, &bufferSize);
	return (result == STATUS_OK || result == STATUS_COLLISION);
} // End PICC_IsNewCardPresent()

statuscode PICC_RequestA(uint8_t *bufferATQA,	///< The buffer to store the ATQA (Answer to request) in
					  uint8_t *bufferSize	///< Buffer size, at least two bytes. Also number of bytes returned if STATUS_OK.
					  ) {
	return PICC_REQA_or_WUPA(PICC_CMD_REQA, bufferATQA, bufferSize);
} // End PICC_RequestA()

statuscode PICC_REQA_or_WUPA(	uint8_t command, 		///< The command to send - PICC_CMD_REQA or PICC_CMD_WUPA
												uint8_t *bufferATQA,	///< The buffer to store the ATQA (Answer to request) in
												uint8_t *bufferSize	///< Buffer size, at least two bytes. Also number of bytes returned if STATUS_OK.
											) {
	uint8_t validBits;
	uint8_t status;

	if (bufferATQA == NULL || *bufferSize < 2) {	// The ATQA response is 2 bytes long.
		return STATUS_NO_ROOM;
	}
	PCD_ClearRegisterBitMask(CollReg, 0x80);		// Mask CollReg. ValuesAfterColl=1 => Bits received after collision are cleared.
	validBits = 7;									// For REQA and WUPA we need the short frame format - transmit only 7 bits of the last (and only) byte. TxLastBits = BitFramingReg[2..0]
	bool tempcounter = true;
	status = PCD_TransceiveData(&command, 1, bufferATQA, bufferSize, &validBits, 0, false, &tempcounter);
	if (status != STATUS_OK) {
		return status;
	}
	if (*bufferSize != 2 || validBits != 0) {		// ATQA must be exactly 16 bits.
		return STATUS_ERROR;
	}
	return STATUS_OK;
} // End PICC_REQA_or_WUPA()

void PCD_ClearRegisterBitMask(	pcd_register reg,	///< The register to update. One of the PCD_Register enums.
										uint8_t mask			///< The bits to clear.
									  ) {
	uint8_t tmp;
	tmp = PCD_ReadRegister(reg);
	PCD_WriteRegister(reg, tmp & (~mask));		// clear bit mask
} // End PCD_ClearRegisterBitMask()

void PCD_SetRegisterBitMask(	pcd_register reg,	///< The register to update. One of the PCD_Register enums.
										uint8_t mask			///< The bits to set.
									) {
    uint8_t tmp;
	tmp = PCD_ReadRegister(reg);
	PCD_WriteRegister(reg, tmp | mask);			// set bit mask
} // End PCD_SetRegisterBitMask()

statuscode PCD_TransceiveData(	uint8_t *sendData,		///< Pointer to the data to transfer to the FIFO.
													uint8_t sendLen,		///< Number of bytes to transfer to the FIFO.
													uint8_t *backData,		///< nullptr or pointer to buffer if data should be read back after executing the command.
													uint8_t *backLen,		///< In: Max number of bytes to write to *backData. Out: The number of bytes returned.
													uint8_t *validBits,	///< In/Out: The number of valid bits in the last byte. 0 for 8 valid bits. Default nullptr.
													uint8_t rxAlign,		///< In: Defines the bit position in backData[0] for the first bit received. Default 0.
													bool checkCRC,		///< In: True => The last two bytes of the response is assumed to be a CRC_A that must be validated.
													bool *tempcounter
								 ) {
	uint8_t waitIRq = 0x30;		// RxIRq and IdleIRq
	return PCD_CommunicateWithPICC(PCD_Transceive, waitIRq, sendData, sendLen, backData, backLen, validBits, rxAlign, checkCRC, tempcounter);
} // End PCD_TransceiveData()

statuscode PCD_CommunicateWithPICC(	uint8_t command,		///< The command to execute. One of the PCD_Command enums.
														uint8_t waitIRq,		///< The bits in the ComIrqReg register that signals successful completion of the command.
														uint8_t *sendData,		///< Pointer to the data to transfer to the FIFO.
														uint8_t sendLen,		///< Number of bytes to transfer to the FIFO.
														uint8_t *backData,		///< nullptr or pointer to buffer if data should be read back after executing the command.
														uint8_t *backLen,		///< In: Max number of bytes to write to *backData. Out: The number of bytes returned.
														uint8_t *validBits,	///< In/Out: The number of valid bits in the last byte. 0 for 8 valid bits.
														uint8_t rxAlign,		///< In: Defines the bit position in backData[0] for the first bit received. Default 0.
														bool checkCRC,		///< In: True => The last two bytes of the response is assumed to be a CRC_A that must be validated.
														bool *tempcounter
									 ) {
	// Prepare values for BitFramingReg
	uint8_t txLastBits = validBits ? *validBits : 0;
	uint8_t bitFraming = (rxAlign << 4) + txLastBits;		// RxAlign = BitFramingReg[6..4]. TxLastBits = BitFramingReg[2..0]

	PCD_WriteRegister(CommandReg, PCD_Idle);			// Stop any active command.
	PCD_WriteRegister(ComIrqReg, 0x7F);					// Clear all seven interrupt request bits
	PCD_WriteRegister(FIFOLevelReg, 0x80);				// FlushBuffer = 1, FIFO initialization
	PCD_WriteRegisterMultiple(FIFODataReg, sendLen, sendData);	// Write sendData to the FIFO
	PCD_WriteRegister(BitFramingReg, bitFraming);		// Bit adjustments
	PCD_WriteRegister(CommandReg, command);				// Execute the command
	if (command == PCD_Transceive) {
		PCD_SetRegisterBitMask(BitFramingReg, 0x80);	// StartSend=1, transmission of data starts
	}

	// In PCD_Init() we set the TAuto flag in TModeReg. This means the timer
	// automatically starts when the PCD stops transmitting.
	//
	// Wait here for the command to complete. The bits specified in the
	// `waitIRq` parameter define what bits constitute a completed command.
	// When they are set in the ComIrqReg register, then the command is
	// considered complete. If the command is not indicated as complete in
	// ~36ms, then consider the command as timed out.
	uint8_t counter = 0;
	bool completed = false;

	do {
		uint8_t n = PCD_ReadRegister(ComIrqReg);	// ComIrqReg[7..0] bits are: Set1 TxIRq RxIRq IdleIRq HiAlertIRq LoAlertIRq ErrIRq TimerIRq
		if (n & waitIRq) {					// One of the interrupts that signal success has been set.
			completed = true;
			break;
		}
		if (n & 0x01) {						// Timer interrupt - nothing received in 25ms
			return STATUS_TIMEOUT;
		}
		counter++;
	}
	while (counter < 40);

	// 36ms and nothing happened. Communication with the MFRC522 might be down.
	if (!completed) {
		return STATUS_TIMEOUT;
	}

	// Stop now if any errors except collisions were detected.
	uint8_t errorRegValue = PCD_ReadRegister(ErrorReg); // ErrorReg[7..0] bits are: WrErr TempErr reserved BufferOvfl CollErr CRCErr ParityErr ProtocolErr
	if (errorRegValue & 0x13) {	 // BufferOvfl ParityErr ProtocolErr
		return STATUS_ERROR;
	}

	uint8_t _validBits = 0;

	// If the caller wants data back, get it from the MFRC522.
	if (backData && backLen) {
		uint8_t n = PCD_ReadRegister(FIFOLevelReg);	// Number of bytes in the FIFO
		if (n > *backLen) {
			return STATUS_NO_ROOM;
		}
		*backLen = n;											// Number of bytes returned
		PCD_ReadRegisterMultiple(FIFODataReg, n, backData, rxAlign);	// Get received data from FIFO

		if(!(*tempcounter))
		{
			for(int i = 2; i<6; i++)
				sendData[i] = sendData[i+1];
			sendData[6] = sendData[2]^sendData[3]^sendData[4]^sendData[5];
			*tempcounter = true;
		}
		_validBits = PCD_ReadRegister(ControlReg) & 0x07;		// RxLastBits[2:0] indicates the number of valid bits in the last received byte. If this value is 000b, the whole byte is valid.
		if (validBits) {
			*validBits = _validBits;
		}
	}

	// Tell about collisions
	if (errorRegValue & 0x08) {		// CollErr
		return STATUS_COLLISION;
	}
	return STATUS_OK;
} // End PCD_CommunicateWithPICC()

statuscode PCD_CalculateCRC(	uint8_t *data,		///< In: Pointer to the data to transfer to the FIFO for CRC calculation.
												uint8_t length,	///< In: The number of bytes to transfer.
												uint8_t *result	///< Out: Pointer to result buffer. Result is written to result[0..1], low byte first.
					 ) {
	PCD_WriteRegister(CommandReg, PCD_Idle);		// Stop any active command.
	PCD_WriteRegister(DivIrqReg, 0x04);				// Clear the CRCIRq interrupt request bit
	PCD_WriteRegister(FIFOLevelReg, 0x80);			// FlushBuffer = 1, FIFO initialization
	PCD_WriteRegisterMultiple(FIFODataReg, length, data);	// Write data to the FIFO
	PCD_WriteRegister(CommandReg, PCD_CalcCRC);		// Start the calculation

	// Wait for the CRC calculation to complete. Check for the register to
	// indicate that the CRC calculation is complete in a loop. If the
	// calculation is not indicated as complete in ~90ms, then time out
	// the operation.
	uint32_t counterIndex = 0;

	do {
		// DivIrqReg[7..0] bits are: Set2 reserved reserved MfinActIRq reserved CRCIRq reserved reserved
		uint8_t n = PCD_ReadRegister(DivIrqReg);
		if (n & 0x04) {									// CRCIRq bit set - calculation done
			PCD_WriteRegister(CommandReg, PCD_Idle);	// Stop calculating CRC for new content in the FIFO.
			// Transfer the result from the registers to the result buffer
			result[0] = PCD_ReadRegister(CRCResultRegL);
			result[1] = PCD_ReadRegister(CRCResultRegH);
			return STATUS_OK;
		}
		counterIndex++;
	}
	while (counterIndex < 40);

	// 89ms passed and nothing happened. Communication with the MFRC522 might be down.
	return STATUS_TIMEOUT;
} // End PCD_CalculateCRC()


statuscode PICC_Select(	Uid *uid,			///< Pointer to Uid struct. Normally output, but can also be used to supply a known UID.
						uint8_t validBits		///< The number of known UID bits supplied in *uid. Normally 0. If set you must also supply uid->size.
							) {
	bool uidComplete;
	bool selectDone;
	bool useCascadeTag;
	uint8_t cascadeLevel = 1;
	statuscode result;
	uint8_t count;
	uint8_t checkBit;
	uint8_t index;
	uint8_t uidIndex;					// The first index in uid->uidByte[] that is used in the current Cascade Level.
	int8_t currentLevelKnownBits;		// The number of known UID bits in the current Cascade Level.
	//uint8_t buffer[9] = {0x00,0x94,0xFE,0xFB,0x3F,0x78,0xDC,0xFB,0x3F};					// The SELECT/ANTICOLLISION commands uses a 7 byte standard frame + 2 bytes CRC_A
	uint8_t buffer[9];
	uint8_t bufferUsed;				// The number of bytes used in the buffer, ie the number of bytes to transfer to the FIFO.
	uint8_t rxAlign;					// Used in BitFramingReg. Defines the bit position for the first bit received.
	uint8_t txLastBits;				// Used in BitFramingReg. The number of valid bits in the last transmitted byte.
	uint8_t *responseBuffer;
	uint8_t responseLength;
	_7byteflag = false;
	// Description of buffer structure:
	//		Byte 0: SEL 				Indicates the Cascade Level: PICC_CMD_SEL_CL1, PICC_CMD_SEL_CL2 or PICC_CMD_SEL_CL3
	//		Byte 1: NVB					Number of Valid Bits (in complete command, not just the UID): High nibble: complete bytes, Low nibble: Extra bits.
	//		Byte 2: UID-data or CT		See explanation below. CT means Cascade Tag.
	//		Byte 3: UID-data
	//		Byte 4: UID-data
	//		Byte 5: UID-data
	//		Byte 6: BCC					Block Check Character - XOR of bytes 2-5
	//		Byte 7: CRC_A
	//		Byte 8: CRC_A
	// The BCC and CRC_A are only transmitted if we know all the UID bits of the current Cascade Level.
	//
	// Description of bytes 2-5: (Section 6.5.4 of the ISO/IEC 14443-3 draft: UID contents and cascade levels)
	//		UID size	Cascade level	Byte2	Byte3	Byte4	Byte5
	//		========	=============	=====	=====	=====	=====
	//		 4 bytes		1			uid0	uid1	uid2	uid3
	//		 7 bytes		1			CT		uid0	uid1	uid2
	//						2			uid3	uid4	uid5	uid6
	//		10 bytes		1			CT		uid0	uid1	uid2
	//						2			CT		uid3	uid4	uid5
	//						3			uid6	uid7	uid8	uid9

	// Sanity checks
	if (validBits > 80) {
		return STATUS_INVALID;
	}

	// Prepare MFRC522
	PCD_ClearRegisterBitMask(CollReg, 0x80);		// ValuesAfterColl=1 => Bits received after collision are cleared.

	// Repeat Cascade Level loop until we have a complete UID.
	uidComplete = false;
	while (!uidComplete) {
		// Set the Cascade Level in the SEL byte, find out if we need to use the Cascade Tag in byte 2.

		bool tempcounter = false;
		switch (cascadeLevel) {
			case 1:
				buffer[0] = PICC_CMD_SEL_CL1;
				uidIndex = 0;
				useCascadeTag = validBits && uid->size > 4;	// When we know that the UID has more than 4 bytes
				break;

			case 2:
				buffer[0] = PICC_CMD_SEL_CL2;
				uidIndex = 3;
				useCascadeTag = validBits && uid->size > 7;	// When we know that the UID has more than 7 bytes
				break;

			case 3:
				buffer[0] = PICC_CMD_SEL_CL3;
				uidIndex = 6;
				useCascadeTag = false;						// Never used in CL3.
				break;

			default:
				return STATUS_INTERNAL_ERROR;
				break;
		}

		// How many UID bits are known in this Cascade Level?
		currentLevelKnownBits = validBits - (8 * uidIndex);
		if (currentLevelKnownBits < 0) {
			currentLevelKnownBits = 0;
		}

		// Copy the known bits from uid->uidByte[] to buffer[]
		index = 2; // destination index in buffer[]
		if (useCascadeTag) {
			buffer[index++] = PICC_CMD_CT;
		}

		uint8_t bytesToCopy = currentLevelKnownBits / 8 + (currentLevelKnownBits % 8 ? 1 : 0); // The number of bytes needed to represent the known bits for this level.

		if (bytesToCopy) {
			uint8_t maxBytes = useCascadeTag ? 3 : 4; // Max 4 bytes in each Cascade Level. Only 3 left if we use the Cascade Tag
			if (bytesToCopy > maxBytes) {
				bytesToCopy = maxBytes;
			}
			for (count = 0; count < bytesToCopy; count++) {
				buffer[index++] = uid->uidByte[uidIndex + count];
			}
		}

		// Now that the data has been copied we need to include the 8 bits in CT in currentLevelKnownBits
		if (useCascadeTag) {
			currentLevelKnownBits += 8;
		}

		// Repeat anti collision loop until we can transmit all UID bits + BCC and receive a SAK - max 32 iterations.
		selectDone = false;
		while (!selectDone) {
			// Find out how many bits and bytes to send and receive.
			if (currentLevelKnownBits >= 32) { // All UID bits in this Cascade Level are known. This is a SELECT.
				//Serial.print(F("SELECT: currentLevelKnownBits=")); Serial.println(currentLevelKnownBits, DEC);
				buffer[1] = 0x70; // NVB - Number of Valid Bits: Seven whole bytes
				// Calculate BCC - Block Check Character
				buffer[6] = buffer[2] ^ buffer[3] ^ buffer[4] ^ buffer[5];
				// Calculate CRC_A
				result = PCD_CalculateCRC(buffer, 7, &buffer[7]);
				if (result != STATUS_OK) {
					return result;
				}
				txLastBits		= 0; // 0 => All 8 bits are valid.
				bufferUsed		= 9;
				// Store response in the last 3 bytes of buffer (BCC and CRC_A - not needed after tx)
				responseBuffer	= &buffer[6];
				responseLength	= 3;
			}
			else { // This is an ANTICOLLISION.
				//Serial.print(F("ANTICOLLISION: currentLevelKnownBits=")); Serial.println(currentLevelKnownBits, DEC);
				txLastBits		= currentLevelKnownBits % 8;
				count			= currentLevelKnownBits / 8;	// Number of whole bytes in the UID part.
				index			= 2 + count;					// Number of whole bytes: SEL + NVB + UIDs
				buffer[1]		= (index << 4) + txLastBits;	// NVB - Number of Valid Bits
				bufferUsed		= index + (txLastBits ? 1 : 0);
				// Store response in the unused part of buffer
				responseBuffer	= &buffer[index];
				responseLength	= sizeof(buffer) - index;
			}

			// Set bit adjustments
			rxAlign = txLastBits;											// Having a separate variable is overkill. But it makes the next line easier to read.
			PCD_WriteRegister(BitFramingReg, (rxAlign << 4) + txLastBits);	// RxAlign = BitFramingReg[6..4]. TxLastBits = BitFramingReg[2..0]

			// Transmit the buffer and receive the response.

			result = PCD_TransceiveData(buffer, bufferUsed, responseBuffer, &responseLength, &txLastBits, rxAlign, false, &tempcounter);
			if (result == STATUS_COLLISION) { // More than one PICC in the field => collision.
				uint8_t valueOfCollReg = PCD_ReadRegister(CollReg); // CollReg[7..0] bits are: ValuesAfterColl reserved CollPosNotValid CollPos[4:0]
				if (valueOfCollReg & 0x20) { // CollPosNotValid
					return STATUS_COLLISION; // Without a valid collision position we cannot continue
				}
				uint8_t collisionPos = valueOfCollReg & 0x1F; // Values 0-31, 0 means bit 32.
				if (collisionPos == 0) {
					collisionPos = 32;
				}
				if (collisionPos <= currentLevelKnownBits) { // No progress - should not happen
					return STATUS_INTERNAL_ERROR;
				}
				// Choose the PICC with the bit set.
				currentLevelKnownBits	= collisionPos;
				count			= currentLevelKnownBits % 8; // The bit to modify
				checkBit		= (currentLevelKnownBits - 1) % 8;
				index			= 1 + (currentLevelKnownBits / 8) + (count ? 1 : 0); // First byte is index 0.
				buffer[index]	|= (1 << checkBit);
			}
			else if (result != STATUS_OK) {
				return result;
			}
			else { // STATUS_OK
				if (currentLevelKnownBits >= 32) { // This was a SELECT.
					selectDone = true; // No more anticollision
					// We continue below outside the while.
				}
				else { // This was an ANTICOLLISION.
					// We now have all 32 bits of the UID in this Cascade Level
					currentLevelKnownBits = 32;
					// Run loop again to do the SELECT.
				}
				//for (count = 0; count < 4; count++) {
					//uid->uidByte[count] = buffer[count+3];
				//}
			}
		} // End of while (!selectDone)
		// We do not check the CBB - it was constructed by us above.
		// Copy the found UID bytes from buffer[] to uid->uidByte[]
		index			= (buffer[2] == PICC_CMD_CT) ? 3 : 2; // source index in buffer[]
		bytesToCopy		= (buffer[2] == PICC_CMD_CT) ? 3 : 4;
		for (count = 0; count < bytesToCopy; count++) {
			uid->uidByte[uidIndex + count] = buffer[index++];
		}
		// Check response SAK (Select Acknowledge)
		if (responseLength != 3 || txLastBits != 0) { // SAK must be exactly 24 bits (1 byte + CRC_A).
			return STATUS_ERROR;
		}
		if (buffer[2] == 0x88) { // Cascade bit set - UID not complete yes
			_7byteflag = true;
			cascadeLevel = 2;
		}
		//else if (responseBuffer[0] & 0x04) { // Cascade bit set - UID not complete yes
			//cascadeLevel = 2;
		//}
		else {
			uidComplete = true;
			uid->sak = responseBuffer[0];
		}
	} // End of while (!uidComplete)

	// Set correct uid->size
	uid->size = 3 * cascadeLevel + 1;

	return STATUS_OK;
} // End PICC_Select()

bool PICC_ReadCardSerial() {
	statuscode result = PICC_Select(&uid, 0);
	return (result == STATUS_OK);
} // End

void ReadRegister()
{
	//HAL_UART_Transmit_IT(&huart1, read_value, 64);
	// Page 0: Command and status
	read_value[0x01] = PCD_ReadRegister(CommandReg);
	read_value[0x02] = PCD_ReadRegister(ComIEnReg);
	read_value[0x03] = PCD_ReadRegister(DivIEnReg);
	read_value[0x04] = PCD_ReadRegister(ComIrqReg);
	read_value[0x05] = PCD_ReadRegister(DivIrqReg);
	read_value[0x06] = PCD_ReadRegister(ErrorReg);
	read_value[0x07] = PCD_ReadRegister(Status1Reg);
	read_value[0x08] = PCD_ReadRegister(Status2Reg);
	read_value[0x09] = PCD_ReadRegister(FIFODataReg);
	read_value[0x0A] = PCD_ReadRegister(FIFOLevelReg);
	read_value[0x0B] = PCD_ReadRegister(WaterLevelReg);
	read_value[0x0C] = PCD_ReadRegister(ControlReg);
	read_value[0x0D] = PCD_ReadRegister(BitFramingReg);
	read_value[0x0E] = PCD_ReadRegister(CollReg);

	// Page 1: Command
	read_value[0x11] = PCD_ReadRegister(ModeReg);
	read_value[0x12] = PCD_ReadRegister(TxModeReg);
	read_value[0x13] = PCD_ReadRegister(RxModeReg);
	read_value[0x14] = PCD_ReadRegister(TxControlReg);
	read_value[0x15] = PCD_ReadRegister(TxASKReg);
	read_value[0x16] = PCD_ReadRegister(TxSelReg);
	read_value[0x17] = PCD_ReadRegister(RxSelReg);
	read_value[0x18] = PCD_ReadRegister(RxThresholdReg);
	read_value[0x19] = PCD_ReadRegister(DemodReg);
	read_value[0x1C] = PCD_ReadRegister(MfTxReg);
	read_value[0x1D] = PCD_ReadRegister(MfRxReg);
	read_value[0x1F] = PCD_ReadRegister(SerialSpeedReg);

	// Page 2: Configuration
	read_value[0x21] = PCD_ReadRegister(CRCResultRegH);
	read_value[0x22] = PCD_ReadRegister(CRCResultRegL);
	read_value[0x24] = PCD_ReadRegister(ModWidthReg);
	read_value[0x26] = PCD_ReadRegister(RFCfgReg);
	read_value[0x27] = PCD_ReadRegister(GsNReg);
	read_value[0x28] = PCD_ReadRegister(CWGsPReg);
	read_value[0x29] = PCD_ReadRegister(ModGsPReg);
	read_value[0x2A] = PCD_ReadRegister(TModeReg);
	read_value[0x2B] = PCD_ReadRegister(TPrescalerReg);
	read_value[0x2C] = PCD_ReadRegister(TReloadRegH);
	read_value[0x2D] = PCD_ReadRegister(TReloadRegL);
	read_value[0x2E] = PCD_ReadRegister(TCounterValueRegH);
	read_value[0x2F] = PCD_ReadRegister(TCounterValueRegL);

	// Page 3: Test Registers
	read_value[0x31] = PCD_ReadRegister(TestSel1Reg);
	read_value[0x32] = PCD_ReadRegister(TestSel2Reg);
	read_value[0x33] = PCD_ReadRegister(TestPinEnReg);
	read_value[0x34] = PCD_ReadRegister(TestPinValueReg);
	read_value[0x35] = PCD_ReadRegister(TestBusReg);
	read_value[0x36] = PCD_ReadRegister(AutoTestReg);
	read_value[0x37] = PCD_ReadRegister(VersionReg);
	read_value[0x38] = PCD_ReadRegister(AnalogTestReg);
	read_value[0x39] = PCD_ReadRegister(TestDAC1Reg);
	read_value[0x3A] = PCD_ReadRegister(TestDAC2Reg);
	read_value[0x3B] = PCD_ReadRegister(TestADCReg);
}
