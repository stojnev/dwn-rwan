# rŵan firmware

The firmware for rŵan, and how to get it onto the board.

## Requirements

* Seeed Studio XIAO nRF52840 Sense
* Arduino IDE 2.x
* Board package *Seeed nRF52 Boards* (not the mbed one), from the board manager URL ```https://files.seeedstudio.com/arduino/package_seeeduino_boards_index.json```
* Library *Seeed Arduino LSM6DS3*

In the Arduino IDE, select the board *Seeed XIAO nRF52840 Sense*.

## Upload

Open ```rwan/rwan.ino``` and upload it. The board advertises over Bluetooth as ```rwan```. The blue LED blinks while advertising and stays on when connected.

The sketch has two tabs, ```rwan.ino``` and ```rpm_tracker.h```, and both are edited directly in the Arduino IDE.

## Upload fix on macOS

On macOS the upload stops with *"Python was configured to use ASCII"*. The fix is to wrap the upload tool once, and again after every board package update:

```bash
find ~/Library/Arduino15/packages -type f -name adafruit-nrfutil | while read -r f; do
  if [ -e "$f.orig" ]; then echo "Already wrapped: $f"; continue; fi
  mv "$f" "$f.orig"
  printf '#!/bin/bash\nexport LANG=en_US.UTF-8\nexport LC_ALL=en_US.UTF-8\nexec "$0.orig" "$@"\n' > "$f"
  chmod +x "$f"; echo "Wrapped: $f"
done
```

## Test Bed

From the repository folder, ```setup.sh``` creates the Python environment for the tools:

```bash
./setup.sh
source .venv/bin/activate
python tools/monitor.py
```

## First Use

Mount the board flat and firm near the centre of the platter, and power it with a USB-C power bank that stays on at low current, or a cut USB-C cable to three AA cells.

The first time, power it on with the platter stopped and leave it still for fifteen seconds. Start the motor and let it measure. At the end, stop the motor for fifteen seconds. The board stores its gyroscope calibration and noise floor in flash, and from then on it can be dropped straight onto a spinning platter.