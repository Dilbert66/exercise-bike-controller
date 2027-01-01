Open bike_controller.kicad_pro in KiCad 10 or later (the board file no longer opens in older versions). Accept any offer to upgrade.
The board layout is already routed (bike_controller.kicad_pcb). Run the rules checks after any change.

CHECK BEFORE ORDERING BOARDS
1. ESP32 footprint: measure your board's row spacing (footprint assumes 25.4 mm) and check the pin names along both sides.
2. J1: the footprint is KiCad's Molex SL 171971 9 pin. Compare it with the drawing for 70543-0008 (outline and latch side).
3. F1: the footprint assumes 5.1 mm lead spacing; match it to the fuse you buy.
4. C1: the footprint is 18 mm diameter; match it to your capacitor.
5. U1: the footprint is drawn for the RECOM R-78E-0.5 series. Compare it with the outline and pin order of the converter you buy.
See bike_board_schematic.pdf for the electrical checks.
