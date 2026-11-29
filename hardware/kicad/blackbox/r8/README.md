# Blackbox R8 prototype

Open the [KiCad project](project/blackbox.kicad_pro) in KiCad 10. R8 keeps the four-layer 104 × 84 mm outline, onboard vehicle 12 V conversion, 8 GB eMMC, and the USB-C and optional battery paths from R7.

RN1, RN2, and RN3 are Panasonic EXB38V472JV arrays. Each package contains four independent 4.7 kΩ resistors. RX, TX, DTR, and RTS keep their individual pull-ups. The GPS pull-ups still use the rail on their own side of the translator. [Panasonic EXB38V472JV](https://industrial.panasonic.com/ww/products/pt/resistor-network-array/models/EXB38V472JV)

U102 combines the USB current grant logic into one SN74LVC1G3208 gate. The TPS2553 main USB switch is enabled only after the auxiliary rail is ready and either the CP2102N signals a host grant or the CC controller detects an above-default current advertisement. Program the CP2102N for the 500 mA USB configuration before use. The ESP32-S3 still flashes over the bridge and retains UART recovery at J8. [TI SN74LVC1G3208](https://www.ti.com/product/SN74LVC1G3208)

## Assembly

| Supply configuration | Mounted parts | Part types |
|---|---:|---:|
| USB | 147 | 65 |
| USB + battery | 164 | 74 |
| USB + 12 V | 161 | 74 |
| USB + 12 V + battery | 178 | 83 |

Use the [assembly matrix](project/assembly-options.csv) for the selected supply configuration. Connector and fastener locations match R7. The [connector geometry comparison](connector-fit.json) and the [R7 connector and harness instructions](../r7/README.md#connector-access) apply to the same nominal enclosure.

## Bring-up

The [ERC](project/erc.json) and [DRC](project/drc.json) cover the design files. On the first assembly, disconnect the battery and vehicle harness. Cold-start from a default-current laptop connection and verify that the CP2102N enumerates before the main rails rise. Flash and verify an ESP32-S3 image through USB-C. Repeat with USB-A to USB-C and USB-C to USB-C, then check reset recovery and power-source handover. The eMMC recorder still requires the [native SDMMC firmware port](../r7/README.md#storage). Validate the vehicle protection circuit before use in a vehicle.
