/**
 * @file LD19_Lidar.h
 * @brief Header file for the LDROBOT LD19 lidar driver.
 *
 * The LD19 streams 47-byte packets at 230400 baud as soon as it is powered.
 * Each packet holds 12 distance measurements. This driver uses EUSCI_A2 in
 * UART mode with an RX interrupt that stores every byte in a ring buffer.
 * LD19_Process() is called from the main loop to decode the packets and
 * build a 360 degree scan with 1 degree bins.
 *
 * Wiring (LD19 connector -> LaunchPad):
 *  - Tx   -> P3.2 (UCA2RXD)
 *  - PWM  -> GND  (grounded = internal speed control, 10 Hz)
 *  - GND  -> GND
 *  - P5V  -> 5V
 *
 * The LD19 Tx line is 3.3 V, so it connects directly to P3.2.
 *
 * @author Cristian Garcia
 */

#ifndef INC_LD19_LIDAR_H_
#define INC_LD19_LIDAR_H_

#include <stdint.h>
#include "msp.h"

// Packet format
#define LD19_PACKET_SIZE        47
#define LD19_HEADER             0x54
#define LD19_VER_LEN            0x2C
#define LD19_POINTS_PER_PACKET  12

// Ring buffer for raw bytes from the ISR (must be a power of 2)
#define LD19_RX_BUFFER_SIZE     1024

// One bin per degree, 0 = front, angles increase clockwise
#define LD19_NUM_BINS           360

// Points closer than this are ignored (chassis, cable, etc.)
#define LD19_MIN_DISTANCE_MM    150

// Added to every angle so 0 degrees matches the front of the robot
#define LD19_ANGLE_OFFSET_DEG   0

/**
 * @brief Configures EUSCI_A2 for 230400 baud UART receive on P3.2 and enables the RX interrupt.
 */
void LD19_Init(void);

/**
 * @brief Decodes all bytes received since the last call.
 * @return 1 if a new full 360 degree scan is ready, 0 otherwise.
 */
uint8_t LD19_Process(void);

/**
 * @brief Returns the distance in mm stored for one angle (0-359), or 0 if there is no reading.
 */
uint16_t LD19_Get_Distance(uint16_t angle_deg);

/**
 * @brief Returns the closest distance in mm within center_deg +/- half_width_deg, or 0 if none.
 *
 * Example: LD19_Get_Sector_Min(0, 20) gives the nearest obstacle in front.
 */
uint16_t LD19_Get_Sector_Min(int16_t center_deg, uint16_t half_width_deg);

/**
 * @brief Returns a pointer to the latest full scan: 360 distances in mm, index = angle in degrees.
 */
const uint16_t *LD19_Get_Scan(void);

/**
 * @brief Returns the rotation speed reported by the lidar in degrees per second (about 3600).
 */
uint16_t LD19_Get_Speed(void);

/**
 * @brief Number of packets dropped because of a bad CRC.
 */
uint32_t LD19_Get_CRC_Errors(void);

/**
 * @brief Number of bytes dropped because the ring buffer was full.
 */
uint32_t LD19_Get_Overflows(void);

#endif /* INC_LD19_LIDAR_H_ */
