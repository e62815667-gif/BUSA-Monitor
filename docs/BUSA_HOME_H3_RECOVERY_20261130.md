# HOME H3 temporary recovery pair

Owner approval on 30 November 2026 permits temporary UART 115200 recovery.
The owner reports updating MAIN only; MAIN diagnostics show WAITING with no
valid DISPLAY frames. The previous supported source used 115200. Installed
DISPLAY source/baud have not been independently read back.

This pair retains the approved HOME composition and one decimal digit.
Both boards use 115200, SERIAL_8N1; physical pins remain unchanged.
DISPLAY H3 keeps its required -N5-HW2 capability suffix.
Android and charter item 0.6 remain excluded by owner instruction.
The permanent project target remains 1152000; this release is temporary.

Delivery: four separate BIN files from one successful workflow/source.
OTA sequence: install MAIN first, then check display_diagnostics for CONNECTED;
only after connection returns upload DISPLAY through the MAIN display updater.
If the connection does not return, stop and collect diagnostics; do not force
DISPLAY OTA or change pins. USB merged images are board-specific at offset 0x0
and include the NVS region. Hardware acceptance has not yet been performed.
