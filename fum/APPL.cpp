// APPL.cpp  (build as C++)
#include "APPL.h"

// If you need CRT functions:
#include <stdio.h>
#include <string.h>

// IMPORTANT:
// - DO NOT #define WIN_API here (APPL.h does that for Windows)
// - DO NOT include <iostream> unless you really need it
// - DO NOT wrap any standard headers in extern "C"

// =======================================================
// Global buffers (as in your code)
// =======================================================
uint8_t APPL_TX_BUFFER[APPL_TX_BUFFER_SIZE];
int32_t APPL_TX_SIZE = 0;

uint8_t APPL_RX_BUFFER[APPL_RX_BUFFER_SIZE];
int32_t APPL_RX_IN_POINTER  = 0;
int32_t APPL_RX_OUT_POINTER = 0;
uint8_t APPL_RX_BUF_ERROR   = APPL_OK;

// =======================================================
// CRC table (same as yours)
// =======================================================
static uint8_t crc8_table[256] = {
    0x00,0x98,0xA8,0x30,0xC8,0x50,0x60,0xF8,0x08,0x90,0xA0,0x38,0xC0,0x58,0x68,0xF0,
    0x10,0x88,0xB8,0x20,0xD8,0x40,0x70,0xE8,0x18,0x80,0xB0,0x28,0xD0,0x48,0x78,0xE0,
    0x20,0xB8,0x88,0x10,0xE8,0x70,0x40,0xD8,0x28,0xB0,0x80,0x18,0xE0,0x78,0x48,0xD0,
    0x30,0xA8,0x98,0x00,0xF8,0x60,0x50,0xC8,0x38,0xA0,0x90,0x08,0xF0,0x68,0x58,0xC0,
    0x40,0xD8,0xE8,0x70,0x88,0x10,0x20,0xB8,0x48,0xD0,0xE0,0x78,0x80,0x18,0x28,0xB0,
    0x50,0xC8,0xF8,0x60,0x98,0x00,0x30,0xA8,0x58,0xC0,0xF0,0x68,0x90,0x08,0x38,0xA0,
    0x60,0xF8,0xC8,0x50,0xA8,0x30,0x00,0x98,0x68,0xF0,0xC0,0x58,0xA0,0x38,0x08,0x90,
    0x70,0xE8,0xD8,0x40,0xB8,0x20,0x10,0x88,0x78,0xE0,0xD0,0x48,0xB0,0x28,0x18,0x80,
    0x80,0x18,0x28,0xB0,0x48,0xD0,0xE0,0x78,0x88,0x10,0x20,0xB8,0x40,0xD8,0xE8,0x70,
    0x90,0x08,0x38,0xA0,0x58,0xC0,0xF0,0x68,0x98,0x00,0x30,0xA8,0x50,0xC8,0xF8,0x60,
    0xA0,0x38,0x08,0x90,0x68,0xF0,0xC0,0x58,0xA8,0x30,0x00,0x98,0x60,0xF8,0xC8,0x50,
    0xB0,0x28,0x18,0x80,0x78,0xE0,0xD0,0x48,0xB8,0x20,0x10,0x88,0x70,0xE8,0xD8,0x40,
    0xC0,0x58,0x68,0xF0,0x08,0x90,0xA0,0x38,0xC8,0x50,0x60,0xF8,0x00,0x98,0xA8,0x30,
    0xD0,0x48,0x78,0xE0,0x18,0x80,0xB0,0x28,0xD8,0x40,0x70,0xE8,0x10,0x88,0xB8,0x20,
    0xE0,0x78,0x48,0xD0,0x28,0xB0,0x80,0x18,0xE8,0x70,0x40,0xD8,0x20,0xB8,0x88,0x10,
    0xF0,0x68,0x58,0xC0,0x38,0xA0,0x90,0x08,0xF8,0x60,0x50,0xC8,0x30,0xA8,0x98,0x00
};

// =======================================================
// Your functions (unchanged logic)
// =======================================================
RAM_FUNC uint8_t CRC8(uint8_t* data, uint8_t crc, uint8_t len)
{
    for (uint8_t i = 0; i < len; i++) {
        crc = crc8_table[data[i] ^ crc];
    }
    return crc;
}

RAM_FUNC void APPL_PACK(uint8_t address, uint8_t* DATA_IN, uint8_t* PACK_OUT)
{
    PACK_OUT[7] = 0;
    PACK_OUT[0] = address | 0x80;
    for (uint8_t i = 0; i < APPL_DATA_SIZE; i++) {
        PACK_OUT[i + 1] = DATA_IN[i] & 0x7F;
        PACK_OUT[7] |= (DATA_IN[i] & 0x80) >> (7 - i);
    }
    PACK_OUT[8] = CRC8(PACK_OUT, 0, 8);
    PACK_OUT[7] |= (PACK_OUT[8] & 0x80) >> 1;
    PACK_OUT[8] &= 0x7F;
}

RAM_FUNC uint8_t APPL_UNPACK(uint8_t* PACK_IN, uint8_t* DATA_OUT)
{
    if (!(PACK_IN[0] & 0x80)) return APPL_FLAG_ERROR;
    uint8_t address = (PACK_IN[0] & 0x7F);
    uint8_t crc = CRC8(PACK_IN, 0, 7);
    uint8_t temp_data = PACK_IN[7] & 0x3F;
    crc = CRC8(&temp_data, crc, 1);
    temp_data = PACK_IN[8] | ((PACK_IN[7] & 0x40) << 1);
    crc = CRC8(&temp_data, crc, 1);
    if (crc) return APPL_CRC_ERROR;

    for (uint8_t i = 0; i < APPL_DATA_SIZE; i++) {
        temp_data = PACK_IN[i + 1];
        if (PACK_IN[7] & (1 << i)) {
            temp_data |= 0x80;
        }
        DATA_OUT[i] = temp_data;
    }
    return address;
}

RAM_FUNC uint8_t APPL_MEM_CPY(uint8_t* INPUT_BUFFER, uint32_t RCEIVED_BYTES)
{
    uint32_t APPL_RX_UNREAD = (uint32_t)(APPL_RX_IN_POINTER - APPL_RX_OUT_POINTER);
    // Note: your original had "if (APPL_RX_UNREAD < 0)" which cannot be true for uint32_t.
    // Keeping behavior simple: wrap if needed.
    // If you want exact behavior, make APPL_RX_UNREAD int32_t instead.
    for (uint32_t i = 0; i < RCEIVED_BYTES; i++) {
        APPL_RX_BUFFER[APPL_RX_IN_POINTER] = INPUT_BUFFER[i];
        APPL_RX_IN_POINTER++;
        if (APPL_RX_IN_POINTER >= APPL_RX_BUFFER_SIZE) {
            APPL_RX_IN_POINTER = 0;
        }
    }

    // Conservative overflow check (keep your logic if you prefer)
    if ((int32_t)RCEIVED_BYTES >= APPL_RX_BUFFER_SIZE) {
        APPL_RX_BUF_ERROR = APPL_BUFFER_FULL;
    }
    return APPL_RX_BUF_ERROR;
}

RAM_FUNC void APPL_SCAN(void)
{
    uint8_t APPL_RX_PACKET[APPL_PACKET_SIZE];
    uint8_t APPL_RX_DATA[APPL_DATA_SIZE];
    uint8_t APPL_ADDRESS;

    int32_t inPtr = APPL_RX_IN_POINTER;
    if (APPL_RX_BUF_ERROR == APPL_BUFFER_FULL) {
        APPL_RX_OUT_POINTER = inPtr + 1;
        if (APPL_RX_OUT_POINTER >= APPL_RX_BUFFER_SIZE) {
            APPL_RX_OUT_POINTER = 0;
        }
    }

    int32_t unread = inPtr - APPL_RX_OUT_POINTER;
    if (unread < 0) unread += APPL_RX_BUFFER_SIZE;

    while (unread >= APPL_PACKET_SIZE) {
        if (APPL_RX_BUFFER[APPL_RX_OUT_POINTER] & 0x80) {
            for (uint32_t i = 0; i < 9; i++) {
                APPL_RX_PACKET[i] = APPL_RX_BUFFER[APPL_RX_OUT_POINTER];
                APPL_RX_OUT_POINTER++;
                if (APPL_RX_OUT_POINTER >= APPL_RX_BUFFER_SIZE) {
                    APPL_RX_OUT_POINTER = 0;
                }
            }
            APPL_ADDRESS = APPL_UNPACK(APPL_RX_PACKET, APPL_RX_DATA);
            APPL_RECEIVE_CALLBACK(APPL_ADDRESS, APPL_RX_DATA);
        } else {
            APPL_RX_OUT_POINTER++;
            if (APPL_RX_OUT_POINTER >= APPL_RX_BUFFER_SIZE) {
                APPL_RX_OUT_POINTER = 0;
            }
        }

        unread = inPtr - APPL_RX_OUT_POINTER;
        if (unread < 0) unread += APPL_RX_BUFFER_SIZE;
    }

    APPL_RX_BUF_ERROR = APPL_OK;
}

RAM_FUNC uint8_t APPL_ADD_PACKET(uint8_t address, uint8_t* DATA)
{
    if (APPL_TX_SIZE + APPL_PACKET_SIZE < APPL_TX_BUFFER_SIZE) {
        APPL_PACK(address, DATA, &APPL_TX_BUFFER[APPL_TX_SIZE]);
        APPL_TX_SIZE += APPL_PACKET_SIZE;
        return APPL_OK;
    }
    return APPL_BUFFER_FULL;
}

// =======================================================
// Windows serial functions (as in your code)
// =======================================================
#ifdef TARGET_PC
#ifdef WIN_API

int32_t APPL_TRANSMIT(HANDLE hCom)
{
    int32_t bytesWritten = 0;
    if (!WriteFile(hCom, APPL_TX_BUFFER, (DWORD)APPL_TX_SIZE, (DWORD*)&bytesWritten, NULL)) {
        return -1;
    }
    APPL_TX_SIZE = 0;
    return bytesWritten;
}

HANDLE SERIAL_INIT(int COM_NUM)
{
    char COM_STR[30];
    if (COM_NUM > 10000) return 0;

    sprintf_s(COM_STR, 30, "\\\\.\\COM%d", COM_NUM);
    HANDLE hCom = CreateFileA(COM_STR,
        GENERIC_READ | GENERIC_WRITE,
        0,
        NULL,
        OPEN_EXISTING,
        0,
        NULL);

    if (hCom == INVALID_HANDLE_VALUE) {
        return INVALID_HANDLE_VALUE;
    }

    COMMTIMEOUTS timeouts = { 0 };
    SetCommTimeouts(hCom, &timeouts);

    return hCom;
}

int SERIAL_RECEIVE(HANDLE hCom)
{
    static uint8_t rxbuffer[APPL_RX_BUFFER_SIZE];
    DWORD bytesRead = 0;
    DWORD errors = 0;
    COMSTAT status = { 0 };

    if (!ClearCommError(hCom, &errors, &status)) {
        return -1;
    }

    if (status.cbInQue > 0) {
        if (!ReadFile(hCom, rxbuffer, status.cbInQue, &bytesRead, NULL)) {
            return -1;
        }
        APPL_MEM_CPY(rxbuffer, status.cbInQue);
        APPL_SCAN();
    }

    return (int)bytesRead;
}

void CloseAllHandles(int comNum)
{
    char COM_STR[30];
    sprintf_s(COM_STR, 30, "\\\\.\\COM%d", comNum);
    HANDLE hTemp = CreateFileA(COM_STR,
        GENERIC_READ | GENERIC_WRITE,
        0, NULL, OPEN_EXISTING, 0, NULL);

    if (hTemp != INVALID_HANDLE_VALUE) {
        CloseHandle(hTemp);
    }
}

#endif
#endif
