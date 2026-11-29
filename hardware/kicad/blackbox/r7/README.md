# Blackbox R7 prototype

Open the [KiCad project](project/blackbox.kicad_pro) in KiCad 10. The four-layer 104 × 84 mm board keeps onboard vehicle 12 V conversion, USB-C and optional battery operation. The 12 V switcher and source protection remain beside the vehicle input. The [assembly matrix](project/assembly-options.csv) lists the fitted parts for each supply configuration, including the mutually exclusive charger and R204 bypass.

## Storage

R7 replaces the microSD socket with the 8 GB ISSI IS22ES08G-JQLA2 eMMC. Its 3.3 V native SDMMC interface uses one data bit and leaves the CAN and LoRa SPI signals on their existing bus. The boot and recovery header remains accessible. Expansion connector J4 pin 2 is unconnected because GPIO8 now serves the eMMC.

| Function | Connection |
|---|---|
| eMMC CLK | ESP32-S3 GPIO11 |
| eMMC CMD | ESP32-S3 GPIO21 |
| eMMC DAT0 | ESP32-S3 GPIO8 |
| Charger STAT | MCP2518FD GPIO0, pin 9 |
| Charger PG | MCP2518FD GPIO1, pin 8 |

Use the native SDMMC host for recording. The R6.2 SPI storage driver requires a firmware port. Keep both CAN-controller status pins configured as GPIO inputs and retain their pull-ups in chargerless builds. Format blank storage as a controlled provisioning step. Verify file export, shutdown flushing, recovery after interrupted writes, and the 3.3 V write-current transient on hardware. [ISSI eMMC datasheet](https://www.issi.com/WW/pdf/IS21_22ES08G.pdf) · [Espressif SDMMC host](https://docs.espressif.com/projects/esp-idf/en/v5.1.2/esp32s3/api-reference/peripherals/sdmmc_host.html) · [Microchip MCP2518FD datasheet](https://ww1.microchip.com/downloads/aemDocuments/documents/OTH/ProductDocuments/DataSheets/External-CAN-FD-Controller-with-SPI-Interface-DS20006027B.pdf)

## Connector access

J1 USB-C and J6 CAN/12 V face the wiring side so they can be connected after closing the lid. Keep the J6 latch at the top and leave room above it for the release tool. The keyed J6 mating harness carries CANH on pin 1, CANL on pin 2, vehicle input on pin 3 and ground on pin 4. Configure the J5 termination bridge before closing the case if the logger is the bus endpoint.

1. Lay the optional pack in the tray and route the battery and thermistor leads around the PCB edge. Fasten the PCB with USB and vehicle power disconnected.
2. Seat the J2 battery and J13 thermistor plugs vertically while the lid is off. Leave slack to lift the lid without loading the PCB headers.
3. Fit the RF bulkheads to the trim before installing the lid. Plug the GPS harness into J10 from the board's +X side and secure the coax clear of screw posts and light guides.
4. With the assembly in its intended mount, check that the USB plug seats fully, the vehicle cable latch can be released and both cables can bend without loading the board.

The [connector fit report](connector-fit.json) records nominal checks against the R6.2 enclosure geometry. Check the first assembled unit with the actual cable housings, fasteners and printed parts. A reused R6.2 case still has the previous card opening.

## Circuit simplification

The CAN signals use direct copper in place of R18 and R19. The LIS2DH12 I²C address strap is tied to VDD_IO and the unused USB current-limit fault pull-up R106 is DNP. R72 and R74 share existing 91 kΩ and 10 kΩ 0603 lines. Use ±1% parts for these positions. The 5 V rail calculates to 5.05 V nominal and 4.91–5.19 V across resistor and reference tolerance. C6 and C15 share the 1 µF, 16 V X7R specification already used on the board. [TI TPS631000 datasheet](https://www.ti.com/lit/ds/symlink/tps631000.pdf) · [ST LIS2DH12 datasheet](https://www.st.com/resource/en/datasheet/lis2dh12.pdf)

## Validation

| Supply configuration | Mounted parts | Part types |
|---|---:|---:|
| USB | 158 | 67 |
| USB + battery | 175 | 76 |
| USB + 12 V | 172 | 76 |
| USB + 12 V + battery | 189 | 85 |

The [electrical rule check](project/erc.json) and [board design rule check](project/drc.json) report zero errors and zero unrouted connections. An independent comparison matched all 766 schematic pin assignments to the board. The fully fitted R6.2 had 193 placements and 88 types. R7 retains the USB startup logic and individual UART pull-ups for first bring-up.

The raw vehicle input remains a prototype circuit. Validate reverse polarity, cranking, jump start, load dump, source handover and thermal behavior on hardware before vehicle installation.
