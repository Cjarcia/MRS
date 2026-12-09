/**
 * @file BLE_UART.h
 * @brief Header file for the BLE UART driver (Adafruit Bluefruit LE UART Friend).
 *
 * Uses EUSCI_A3 in UART mode:
 *  - P9.6: UCA3RXD (connect to Bluefruit TXO)
 *  - P9.7: UCA3TXD (connect to Bluefruit RXI)
 *  - P1.6: MOD pin (HIGH = CMD mode, LOW = DATA mode)
 *
 * @author Cristian Garcia
 */

#ifndef INC_BLE_UART_H_
#define INC_BLE_UART_H_

#include <stdint.h>
#include <string.h>
#include "msp.h"
#include "Clock.h"

/**
 * @brief Specifies the size of the buffer used to store incoming BLE UART data.
 */
#define BLE_UART_BUFFER_SIZE 128

// ASCII control characters
#define CR   0x0D   // Carriage return
#define LF   0x0A   // Line feed
#define BS   0x08   // Backspace
#define ESC  0x1B   // Escape
#define SP   0x20   // Space
#define DEL  0x7F   // Delete

/**
 * @brief Configures EUSCI_A3 for UART at 9600 baud and sets up P1.6 as the MOD pin.
 */
void BLE_UART_Init();

/**
 * @brief Waits for a byte from the BLE module and returns it.
 */
uint8_t BLE_UART_InChar();

/**
 * @brief Waits until the TX buffer is empty, then sends one byte.
 */
void BLE_UART_OutChar(uint8_t data);

/**
 * @brief Reads characters into a buffer until LF is received. Handles backspace.
 * @return Number of characters stored (not counting the null terminator).
 */
int BLE_UART_InString(char *buffer_pointer, uint16_t buffer_size);

/**
 * @brief Sends a null-terminated string to the BLE module.
 */
void BLE_UART_OutString(char *pt);

/**
 * @brief Checks if data_string appears anywhere in the received buffer.
 * @return 1 if found, 0 if not.
 */
uint8_t Check_BLE_UART_Data(char BLE_UART_Data_Buffer[], char *data_string);

/**
 * @brief Resets the Bluefruit module by sending ATZ in CMD mode.
 */
void BLE_UART_Init(uint32_t baud_rate);

/**
 * @brief Returns nonzero if a byte has been received and is waiting to be read.
 */
uint8_t BLE_UART_Available();

#endif /* INC_BLE_UART_H_ */
