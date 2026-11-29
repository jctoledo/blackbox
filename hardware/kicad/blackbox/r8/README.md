# Blackbox R8 USB-C prototype

Open the [KiCad project](project/blackbox.kicad_pro) in KiCad 10. This is the primary custom Blackbox PCB. J1 USB-C provides all input power and handles laptop flashing. The four-layer, 104 × 84 mm board includes a Seeed Studio Wio-SX1262 LoRa module, 8 GB eMMC, GPS and CAN FD.

RN1, RN2, and RN3 are Panasonic EXB38V472JV arrays. Each package contains four independent 4.7 kΩ resistors. RX, TX, DTR, and RTS keep their individual pull-ups. The GPS pull-ups still use the rail on their own side of the translator. [Panasonic EXB38V472JV](https://industrial.panasonic.com/ww/products/pt/resistor-network-array/models/EXB38V472JV)

U102 combines the USB current grant logic into one SN74LVC1G3208 gate. The TPS2553 main USB switch is enabled only after the auxiliary rail is ready and either the CP2102N signals a host grant or the CC controller detects an above-default current advertisement. Program the CP2102N for the 500 mA USB configuration before use. The ESP32-S3 still flashes over the bridge and retains UART recovery at J8. [TI SN74LVC1G3208](https://www.ti.com/product/SN74LVC1G3208)

## Assembly

Fit **147 parts across 65 part types** using the [BOM](project/assembly-bom.csv) and [reference-by-reference assembly list](project/assembly-options.csv). The schematic and PCB mark the battery, charger, and vehicle-power footprints as DNP. Use the USB-C stencil, which omits paste on the DNP footprints. Fit R204 to connect the USB power path to the system supply. Leave J5 open unless the board is a CAN bus endpoint.

J1 USB-C and J6 CAN face the wiring side. On J6, pin 1 is CANH, pin 2 is CANL, and pin 4 is ground. Leave pin 3 unconnected. Mate the keyed harness with the latch facing up and leave clearance for release. Connect the GPS harness to J10 from the +X side with the lid open, and keep the LoRa antenna lead clear of the screw posts. Connector and fastener locations match the [nominal enclosure fit check](connector-fit.json).

## Bring-up

The [ERC](project/erc.json) and [DRC](project/drc.json) cover the design files. On the first assembly, connect only USB-C to a default-current laptop port. Verify that the CP2102N enumerates before the main rails rise, then flash and read back an ESP32-S3 image. Repeat with USB-A to USB-C and USB-C to USB-C, and check bootloader recovery. The eMMC recorder still requires the [native SDMMC firmware port](../r7/README.md#storage).
