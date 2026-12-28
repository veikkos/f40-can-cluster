#pragma once

// MCP2515 SPI adapter. Install the "mcp_can" library.
// More at https://github.com/coryjfowler/MCP_CAN_lib
// The CAN bus runs at 500 kbit/s.

#ifndef MCP_CAN_SPI_SPEED
    // Set to MCP_16MHZ if the adapter has a 16 MHz crystal
    #define MCP_CAN_SPI_SPEED MCP_8MHZ
#endif

#ifndef MCP_CAN_SPI_CS_PIN
    #define MCP_CAN_SPI_CS_PIN 10
#endif

#ifndef CAN_FRAME_INTERVAL_US
    // Minimum time between sent CAN frames
    #define CAN_FRAME_INTERVAL_US 1000
#endif

// Serial baud rate
#ifndef PC_SERIAL_BAUD
    #define PC_SERIAL_BAUD 921600
#endif

// Cluster parameters
#ifndef NUMBER_OF_GEARS
    #define NUMBER_OF_GEARS 8
#endif

// Uncomment for a cluster coded as an M4: M layout, redline, M1 and M2, oil temperature gauge
//#define M_CODING

// Debug: uncomment to log CAN frames from cluster
//#define READ_FRAMES_FROM_CLUSTER_2CA  // Outside temperature
//#define READ_FRAMES_FROM_CLUSTER_330  // Fuel and range
