/**
 * @file LD19_Lidar.c
 * @brief Source code for the LDROBOT LD19 lidar driver.
 *
 * Data flow:
 *  1. EUSCIA2_IRQHandler stores each received byte in a ring buffer.
 *  2. LD19_Process (main loop) pulls bytes out, finds 47-byte packets,
 *     checks the CRC and decodes 12 points per packet.
 *  3. Points go into a 360-bin working scan (closest distance per degree).
 *  4. When the angle wraps past 0, the working scan is copied to the
 *     finished scan and LD19_Process returns 1.
 *
 * @author Cristian Garcia
 */

#include <string.h>
#include "../inc/LD19_Lidar.h"

#define RX_MASK (LD19_RX_BUFFER_SIZE - 1)

// CRC8 lookup table from the LD19 datasheet (polynomial 0x4D)
static const uint8_t CRC_TABLE[256] =
{
    0x00, 0x4D, 0x9A, 0xD7, 0x79, 0x34, 0xE3, 0xAE, 0xF2, 0xBF, 0x68, 0x25, 0x8B, 0xC6, 0x11, 0x5C,
    0xA9, 0xE4, 0x33, 0x7E, 0xD0, 0x9D, 0x4A, 0x07, 0x5B, 0x16, 0xC1, 0x8C, 0x22, 0x6F, 0xB8, 0xF5,
    0x1F, 0x52, 0x85, 0xC8, 0x66, 0x2B, 0xFC, 0xB1, 0xED, 0xA0, 0x77, 0x3A, 0x94, 0xD9, 0x0E, 0x43,
    0xB6, 0xFB, 0x2C, 0x61, 0xCF, 0x82, 0x55, 0x18, 0x44, 0x09, 0xDE, 0x93, 0x3D, 0x70, 0xA7, 0xEA,
    0x3E, 0x73, 0xA4, 0xE9, 0x47, 0x0A, 0xDD, 0x90, 0xCC, 0x81, 0x56, 0x1B, 0xB5, 0xF8, 0x2F, 0x62,
    0x97, 0xDA, 0x0D, 0x40, 0xEE, 0xA3, 0x74, 0x39, 0x65, 0x28, 0xFF, 0xB2, 0x1C, 0x51, 0x86, 0xCB,
    0x21, 0x6C, 0xBB, 0xF6, 0x58, 0x15, 0xC2, 0x8F, 0xD3, 0x9E, 0x49, 0x04, 0xAA, 0xE7, 0x30, 0x7D,
    0x88, 0xC5, 0x12, 0x5F, 0xF1, 0xBC, 0x6B, 0x26, 0x7A, 0x37, 0xE0, 0xAD, 0x03, 0x4E, 0x99, 0xD4,
    0x7C, 0x31, 0xE6, 0xAB, 0x05, 0x48, 0x9F, 0xD2, 0x8E, 0xC3, 0x14, 0x59, 0xF7, 0xBA, 0x6D, 0x20,
    0xD5, 0x98, 0x4F, 0x02, 0xAC, 0xE1, 0x36, 0x7B, 0x27, 0x6A, 0xBD, 0xF0, 0x5E, 0x13, 0xC4, 0x89,
    0x63, 0x2E, 0xF9, 0xB4, 0x1A, 0x57, 0x80, 0xCD, 0x91, 0xDC, 0x0B, 0x46, 0xE8, 0xA5, 0x72, 0x3F,
    0xCA, 0x87, 0x50, 0x1D, 0xB3, 0xFE, 0x29, 0x64, 0x38, 0x75, 0xA2, 0xEF, 0x41, 0x0C, 0xDB, 0x96,
    0x42, 0x0F, 0xD8, 0x95, 0x3B, 0x76, 0xA1, 0xEC, 0xB0, 0xFD, 0x2A, 0x67, 0xC9, 0x84, 0x53, 0x1E,
    0xEB, 0xA6, 0x71, 0x3C, 0x92, 0xDF, 0x08, 0x45, 0x19, 0x54, 0x83, 0xCE, 0x60, 0x2D, 0xFA, 0xB7,
    0x5D, 0x10, 0xC7, 0x8A, 0x24, 0x69, 0xBE, 0xF3, 0xAF, 0xE2, 0x35, 0x78, 0xD6, 0x9B, 0x4C, 0x01,
    0xF4, 0xB9, 0x6E, 0x23, 0x8D, 0xC0, 0x17, 0x5A, 0x06, 0x4B, 0x9C, 0xD1, 0x7F, 0x32, 0xE5, 0xA8
};

// Ring buffer written by the ISR, read by LD19_Process
static volatile uint8_t rx_buffer[LD19_RX_BUFFER_SIZE];
static volatile uint16_t rx_head = 0;
static uint16_t rx_tail = 0;
static volatile uint32_t overflow_count = 0;

// Packet being assembled
static uint8_t packet[LD19_PACKET_SIZE];
static uint8_t packet_index = 0;

// Scans: one being filled, one finished and ready to read
static uint16_t working_scan[LD19_NUM_BINS];
static uint16_t finished_scan[LD19_NUM_BINS];

static uint32_t last_angle = 0;
static uint16_t lidar_speed = 0;
static uint32_t crc_errors = 0;

static uint8_t LD19_CRC8(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0;

    for (uint8_t i = 0; i < length; i++)
    {
        crc = CRC_TABLE[(crc ^ data[i]) & 0xFF];
    }

    return crc;
}

/**
 * Decodes one packet that already passed the CRC check.
 * Returns 1 if a full rotation finished while adding these points.
 */
static uint8_t LD19_Parse_Packet(void)
{
    uint8_t scan_completed = 0;

    // Multi-byte fields are little-endian (low byte first)
    lidar_speed = packet[2] | (packet[3] << 8);
    uint16_t start_angle = packet[4] | (packet[5] << 8);     // 0.01 degree units
    uint16_t end_angle = packet[42] | (packet[43] << 8);

    // The packet can cross 360 degrees, e.g. start 359.00, end 1.00
    uint32_t span;
    if (end_angle >= start_angle)
    {
        span = end_angle - start_angle;
    }
    else
    {
        span = (end_angle + 36000) - start_angle;
    }

    for (uint8_t i = 0; i < LD19_POINTS_PER_PACKET; i++)
    {
        // Spread the 12 points evenly from start to end angle
        uint32_t angle = (start_angle + (span * i) / (LD19_POINTS_PER_PACKET - 1)) % 36000;
        uint16_t distance = packet[6 + 3 * i] | (packet[7 + 3 * i] << 8);

        // Angle jumped back by more than 180 degrees: a new rotation started
        if (angle + 18000 < last_angle)
        {
            memcpy(finished_scan, working_scan, sizeof(working_scan));
            memset(working_scan, 0, sizeof(working_scan));
            scan_completed = 1;
        }
        last_angle = angle;

        // 0 means no return; also skip anything too close
        if (distance < LD19_MIN_DISTANCE_MM)
        {
            continue;
        }

        uint16_t bin = ((angle / 100) + LD19_ANGLE_OFFSET_DEG) % LD19_NUM_BINS;

        // Keep the closest reading in each 1 degree bin
        if (working_scan[bin] == 0 || distance < working_scan[bin])
        {
            working_scan[bin] = distance;
        }
    }

    return scan_completed;
}

void LD19_Init(void)
{
    // P3.2 as UCA2RXD (primary function). P3.3 (TX) is not needed.
    P3->SEL0 |= 0x04;
    P3->SEL1 &= ~0x04;

    // Hold EUSCI_A2 in reset while configuring
    EUSCI_A2->CTLW0 |= 0x01;

    // No parity, LSB first, 8-bit data, 1 stop bit, UART mode, asynchronous
    EUSCI_A2->CTLW0 &= ~0xFF00;

    // Clock source = SMCLK (12 MHz)
    EUSCI_A2->CTLW0 |= 0x00C0;

    // 230400 baud from 12 MHz (TRM baud rate table):
    // N = 12,000,000 / 230,400 = 52.083 -> oversampling mode
    // UCBRx = INT(52.083 / 16) = 3
    // UCBRFx = INT((3.255 - 3) * 16) = 4
    // UCBRSx = 0x02 (fractional part 0.083)
    EUSCI_A2->BRW = 3;
    EUSCI_A2->MCTLW = (0x02 << 8) | (4 << 4) | 0x01;

    // Release from reset
    EUSCI_A2->CTLW0 &= ~0x01;

    // Enable only the receive interrupt (UCRXIE, bit 0)
    EUSCI_A2->IE = 0x01;

    // NVIC: priority 2, enable EUSCIA2 (IRQ 18)
    NVIC->IP[EUSCIA2_IRQn] = (2 << 5);
    NVIC->ISER[0] = 1 << EUSCIA2_IRQn;
}

void EUSCIA2_IRQHandler(void)
{
    if (EUSCI_A2->IFG & 0x01)
    {
        // Reading RXBUF clears UCRXIFG
        uint8_t data = EUSCI_A2->RXBUF;
        uint16_t next_head = (rx_head + 1) & RX_MASK;

        if (next_head != rx_tail)
        {
            rx_buffer[rx_head] = data;
            rx_head = next_head;
        }
        else
        {
            // Main loop fell too far behind, drop the byte
            overflow_count++;
        }
    }
}

uint8_t LD19_Process(void)
{
    uint8_t scan_ready = 0;

    while (rx_tail != rx_head)
    {
        uint8_t data = rx_buffer[rx_tail];
        rx_tail = (rx_tail + 1) & RX_MASK;

        // Wait for the header byte
        if (packet_index == 0)
        {
            if (data == LD19_HEADER)
            {
                packet[packet_index++] = data;
            }
            continue;
        }

        // Second byte must be 0x2C, otherwise start over
        if (packet_index == 1 && data != LD19_VER_LEN)
        {
            packet_index = (data == LD19_HEADER) ? 1 : 0;
            continue;
        }

        packet[packet_index++] = data;

        if (packet_index == LD19_PACKET_SIZE)
        {
            packet_index = 0;

            if (LD19_CRC8(packet, LD19_PACKET_SIZE - 1) == packet[LD19_PACKET_SIZE - 1])
            {
                if (LD19_Parse_Packet())
                {
                    scan_ready = 1;
                }
            }
            else
            {
                crc_errors++;
            }
        }
    }

    return scan_ready;
}

uint16_t LD19_Get_Distance(uint16_t angle_deg)
{
    return finished_scan[angle_deg % LD19_NUM_BINS];
}

uint16_t LD19_Get_Sector_Min(int16_t center_deg, uint16_t half_width_deg)
{
    uint16_t min_distance = 0;

    for (int16_t offset = -(int16_t)half_width_deg; offset <= (int16_t)half_width_deg; offset++)
    {
        // Wrap negative angles, e.g. -10 -> 350
        int16_t angle = (center_deg + offset) % LD19_NUM_BINS;
        if (angle < 0)
        {
            angle += LD19_NUM_BINS;
        }

        uint16_t distance = finished_scan[angle];

        if (distance != 0 && (min_distance == 0 || distance < min_distance))
        {
            min_distance = distance;
        }
    }

    return min_distance;
}

const uint16_t *LD19_Get_Scan(void)
{
    return finished_scan;
}

uint16_t LD19_Get_Speed(void)
{
    return lidar_speed;
}

uint32_t LD19_Get_CRC_Errors(void)
{
    return crc_errors;
}

uint32_t LD19_Get_Overflows(void)
{
    return overflow_count;
}
