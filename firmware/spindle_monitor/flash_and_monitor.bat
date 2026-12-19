@echo off
echo ====================================================================
echo  Team_20 Glyph C3 - Local ESP-IDF Build, Flash ^& Monitor (No FirmGen)
echo  IMPORTANT: Unplug 2x18650 battery (J1) before connecting USB-C!
echo ====================================================================
call "C:\Firmgen\Prereq\Prerequisites\06_ESP-IDF\esp-idf-release-v5.5\export.bat"
cd /d "C:\Users\muska\OneDrive\Documents\hh4\spindle_diag\spindle_monitor"
idf.py build flash monitor
pause
