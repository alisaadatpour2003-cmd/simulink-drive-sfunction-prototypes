#ifndef INC_APPL_H_
#define INC_APPL_H_

// ================= Platform selection =================
#if defined(_WIN32) || defined(_WIN64)
  #define TARGET_PC
  #define WIN_API

  // Use standard headers with angle brackets
  #include <stdint.h>
  #include <windows.h>

  // IMPORTANT:
  // Do NOT include C++ iostream in this shared header for mex builds.
  // It is unnecessary for your API declarations and can contribute to linkage issues.
  // If you need printing in a .cpp, include <iostream> there instead.
  // #include <iostream>

#elif defined(__STM32F0xx_HAL_H) || defined(__STM32F1xx_HAL_H) || defined(__STM32F2xx_HAL_H) || \
      defined(__STM32F3xx_HAL_H) || defined(__STM32F4xx_HAL_H) || defined(__STM32F7xx_HAL_H) || \
      defined(__STM32L0xx_HAL_H) || defined(__STM32L1xx_HAL_H) || defined(__STM32L4xx_HAL_H) || \
      defined(STM32G0xx_HAL_H) || defined(STM32G4xx_HAL_H) || defined(STM32H7xx_HAL_H) || \
      defined(STM32WBxx_HAL_H) || defined(STM32WLxx_HAL_H)
  #define TARGET_MCU
#else
  #error "Unsupported target platform"
#endif

// ================= RAM_FUNC attribute =================
#ifdef TARGET_MCU
  #define RAM_FUNC __attribute__((section(".RamFunc")))
#else
  #define RAM_FUNC
#endif

// ================= Constants =================
#define APPL_RX_BUFFER_SIZE 4096
#define APPL_TX_BUFFER_SIZE 4096
#define APPL_CRC_ERROR      0xFF
#define APPL_FLAG_ERROR     0xFE
#define APPL_OK             0
#define APPL_BUFFER_FULL    1
#define APPL_PACKET_SIZE    9
#define APPL_DATA_SIZE      6
#define APPL_ADDRESS_SIZE   128

// ================= C-linkage for cross C/C++ use =================
// This prevents C++ headers/templates from being treated as C linkage.
#ifdef __cplusplus
extern "C" {
#endif

RAM_FUNC uint8_t CRC8(uint8_t* data, uint8_t crc, uint8_t len);
RAM_FUNC void    APPL_PACK(uint8_t address, uint8_t* DATA_IN, uint8_t* PACK_OUT);
RAM_FUNC uint8_t APPL_UNPACK(uint8_t* PACK_IN, uint8_t* DATA_OUT);
RAM_FUNC void    APPL_SCAN(void);
RAM_FUNC uint8_t APPL_MEM_CPY(uint8_t* INPUT_BUFFER, uint32_t RCEIVED_BYTES);
RAM_FUNC uint8_t APPL_ADD_PACKET(uint8_t address, uint8_t* DATA);
RAM_FUNC void    APPL_RECEIVE_CALLBACK(uint8_t rx_address, uint8_t rx_data[6]);

#ifdef TARGET_MCU
RAM_FUNC void APPL_TRANSMIT(void);
#else
  #ifdef WIN_API
int32_t APPL_TRANSMIT(HANDLE hCom);
HANDLE  SERIAL_INIT(int COM_NUM);
int     SERIAL_RECEIVE(HANDLE hCom);
void    CloseAllHandles(int comNum);
  #endif
#endif

#ifdef __cplusplus
} // extern "C"
#endif

#endif /* INC_APPL_H_ */
