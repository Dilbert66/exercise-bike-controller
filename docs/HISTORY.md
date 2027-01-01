# Development history (December 2026)

A summary written from the working conversation, not a transcript. Order is approximate; there was no version control.

1. **Motor and sensor control.** Calibration and move tests from the serial monitor. Added separate low and high
   stopping allowances; tuned braking and minimum power against overshoot and jerkiness near the ends.
2. **Bluetooth (FTMS).** Speed, cadence, distance and resistance control; resistance and estimated power reporting
   as options; fixes found with nRF Connect and QZ. Cadence set for one magnet on the crank. Speed now returns
   to zero properly and shows below 7 km/h. A 100 nF capacitor on the speed sensor caused false high readings.
3. **Wi-Fi and web.** Setup network only collects home Wi-Fi details and opens by itself when needed; the page at
   bike.local gained live values, log, commands, settings and a setup wizard. Fixed a blank page and constant
   motor hunting.
4. **Safety and defaults.** Changes that affect safety need a press on the bike. Calibration now finds the low end
   and adds a fixed travel range; upper safe limit moved to 3400.
5. **Installer.** One-click web installer and GitHub workflow.
6. **Motor power scaling.** Added for higher supply voltages, after rig measurements.
7. **Board.** Schematic, then a routed PCB around the bike's connectors. Added the lid button header (J3), R9 with
   bypass jumper JP1 as a hardware current limit, and the lid LED header (J4). Parts list, order spreadsheet and
   perfboard wiring drawings.
8. **Enclosure.** Box mounting on the handlebar post discussed and sketched.
9. **Resistance and power.** 100 levels by default; Echelon power table; settling fixes (r35); supported ranges
   and training status (r36).
10. **Documentation.** User README with web page screenshots, this project folder, notes and history.
11. **Public installer.** The install page went live on GitHub Pages. The first install on a real board restarted
    endlessly, because its flash chip refuses QIO mode. Builds now use DIO mode (r37, no other change), which
    starts normally on that board.
12. **Finding networks (r38).** Every press of "Find networks" started another search, so the list appeared and
    disappeared and the page was slow. Now there is one search at a time with a "Searching" notice, each search is
    shorter, and the bike searches once at start so the setup page opens with the list.
13. **Speed drop-outs (r39).** A second pulse arriving soon after a real one is now ignored, so the speed no longer
    drops to 0 while pedalling. This was first made on a copy of r36 and called "r37" there; that is not the r37 above.
14. **Stopping (r40 to r42).** The bike's own log showed downward moves stopping short, waiting and starting again, because the
    position reads low while the motor is powered. The firmware now learns this error and corrects for it.
    r41 judges a stop only at standstill and corrects more gently, for steadier upward moves.
    r42 keeps what was learned across restarts.
15. **Knob during app rides (r43).** A turn of the knob used to be undone by the app's next road grade. It is now kept on
    top of the grade, as an option on the web page (on by default).
16. **"Make this my normal" (r44).** The web page shows what the app and the knob each add during an app ride, and can save
    the knob part for every later ride.
17. **Settings missing on the web page (r45).** With little free memory the settings list was cut off. The big answers now
    come from a fixed buffer, and the page makes one request at a time.
18. **Memory in the log (r46).** One line per startup step (Wi-Fi, web server, Bluetooth, app connected) shows what it took.
19. **Hills after a reconnect (r47).** QZ kept sending grades without asking for control again, and the bike refused them all.
    A grade or resistance now counts as the request.
20. **NimBLE (r48).** A lighter Bluetooth library. It leaves about 90 kB free instead of about 20 kB. People who compile the
    sketch themselves have to install it.
21. **Calibration on the page (r49).** One confirmation, a countdown, no restart; the motor power is asked first. The top of the page
    shows whether the bike is calibrated, messages stay in view, and a factory reset keeps the motor power.
22. **Fine tune (r50).** Both ends of the range can be set by hand, with the page, the arrow keys or the knob, and saved with the button.
23. **Flickering knob (r51).** One flickering contact in the resting knob counted as clicks back and forth; now it does not.
24. **Fine tune per end (r52).** The low and the high end are set separately, and recalibrating keeps an end set by hand, since the motor can move past the lightest point.
25. **Small moves (r53).** Moves of a few clicks often ended too high. They now use the full learned stop correction, are cut a little
    earlier, run for a minimum time and are never reversed by the dip in the reading.
26. **Board rev E.** Knob connector (J2) moved 3 mm away from J1 and turned so its grooves face the board edge, pull-ups (R10, R11) on the knob signals and four test points (position signal, ground, 3.3 V, motor supply). The
    lid button (J3) is no longer called optional: a closed box needs it. The board has still not been built.
