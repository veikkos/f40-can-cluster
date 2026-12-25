# BMW F40 cluster Arduino project

![Arduino Build](https://github.com/veikkos/f40-can-cluster/actions/workflows/build.yml/badge.svg)

> __Work in progress.__ The cluster wakes up and the display stays on, but most of the functions are not checked yet. Expect changes.

Aims to drive a real BMW F40 (1 series) fully digital instrument cluster from a PC, for use in driving games. A spinoff of [f02-can-cluster](https://github.com/veikkos/f02-can-cluster). The PC side, the proxy and the BeamNG plugin, is documented in [e90-can-cluster](https://github.com/veikkos/e90-can-cluster), and the binary serial protocol in the [proxy](https://github.com/veikkos/e90-can-cluster-proxy#binary-serial-protocol).

The target is the 10.25" cluster with part number 5A2FC89.

![F40 cluster](./media/highlight.jpg)

Most of the frames come from the F02 cluster. IDs, CRC constants and layouts may differ on the F40.

## Pinout

Ethernet and temperature are from the BMW wiring diagram only, not tested.

```
  Eth    -    Temp  Temp  12V   12V
                          KL30B KL30
+-----+-----+-----+-----+-----+-----+
|  1  |  2  |  3  |  4  |  5  |  6  |
+-----+-----+-----+-----+-----+-----+
|  7  |  8  |  9  | 10  | 11  | 12  |
+-----+-----+-----+-----+-----+-----+
  Eth    -   CAN H CAN L  GND   GND
```

Check the numbering on the connector and find GND with a multimeter before connecting power.

- 12V: Pin 6 is the permanent supply. Pin 5 is switched on when the car wakes up. Both were connected to 12V on the bench.
- CAN: 500 kbit/s. With H and L swapped there is no answer, but it does no harm. The cluster sleeps when nothing keeps it awake, and is then silent too.
- Temperature: Outside temperature is measured with a resistive sensor between pins 3 and 4. A 10k Ohm resistor shows about 10°C on the E90 and is the first value to try here.
- Ethernet: 100BASE-T1, not used. It does not work with a normal Ethernet port.

Connect the cluster GND and the Pro Micro GND together. Use a current-limited 12V supply for the first power up. The voltage at the cluster has to stay at about 12V under load.

Start the Pro Micro first and switch the cluster 12V on after it. The cluster wakes up when the 12V comes on, and only stays awake if it gets the right frames. If it has fallen asleep, switch the 12V off and on.

The MCP2515 is connected to the SPI pins of the Pro Micro, with CS on pin 10.

## Building

Runs on a Pro Micro (ATmega32U4) with an MCP2515 CAN adapter. Build it with the Arduino IDE for the Arduino Leonardo, with the `mcp_can` library installed. The folder has to be named `f40-can-cluster`. Pins and options are in [config.h](config.h). Check the crystal of the adapter, 8 MHz is the default.

## Credits

- [f02-can-cluster](https://github.com/veikkos/f02-can-cluster#credits) and its credits
