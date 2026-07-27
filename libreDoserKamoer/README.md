# LibreDoserKamoer ESP-IDF Project

This folder is now an ESP-IDF project for the Libre Doser hardware.

Build instructions:
1. Open a terminal in `libreDoserKamoer`.
2. Make sure `IDF_PATH` is set to your ESP-IDF installation.
3. Run `idf.py set-target esp32` if needed.
4. Run `idf.py build`.
5. Flash with `idf.py flash`.

The project uses the Arduino ESP32 component and the existing control logic migrated into `main/main.cpp`.
If the build system cannot find Arduino libraries, make sure the ESP-IDF Arduino component is installed and available to IDF.
