# rŵan

"rŵan" (Welsh for "now") is a turntable speed meter in the shape of a record weight. It tells you how fast your platter really turns, with nothing more than placing it on the record.

Its primary premise is to measure absolute speed to a precision beyond any strobe disc, without calibration, and without touching the turntable in any way.

It needs no Hall sensor, no magnet, no marker and no strobe. It does not need to know anything about the deck it sits on. It measures mean speed to ±0.0015 % in one minute, follows the live speed revolution by revolution, and reports wow and flutter alongside.

What it does is time the platter's own rotation against a quartz crystal, using the one imperfection every turntable has: no platter is perfectly level.

# Concept

rŵan is based on off-the-shelf hardware.

The workings of the system are a combination of two sensors that complete each other - (1) a gyroscope, which sees every small change in speed, and (2) the pull of gravity, which sweeps once per revolution across the platter and gives an exact angle. Timed by the board's crystal, the second continuously corrects the first.

## Hardware

rŵan is designed around a Seeed Studio XIAO nRF52840 Sense, which carries a six axis motion sensor (LSM6DS3TR-C) and a 32 MHz crystal on a single board.

The board sits flat on the platter and turns rigidly with it.

rŵan knows when it is being moved or handled on the platter, and leaves those seconds out of the measurement.

## Firmware

The firmware works out the speed on the board itself and sends the results over Bluetooth twice a second, advertising as ```rwan```. When plugged in, the same results are printed on the USB serial port.

It is built with the Arduino IDE 2.x, using the *Seeed nRF52 Boards* package (not mbed) and the *Seeed Arduino LSM6DS3* library.

Requirements, upload and first-time setup are in the ```firmware``` folder, in a separate setup readme.

## Tools

A set of Python scripts on the computer side, in the ```tools``` folder.

```monitor.py``` shows the on-board results live, once per second. ```capture.py``` records the raw sensor stream for analysis, and ```analyze.py``` plots a recording offline.

Dependencies are within ```tools/requirements.txt```, and ```setup.sh``` creates the Python environment.

## Workings

**Rotation rate.** The gyroscope gives the rotation rate from all three axes, so it does not matter how the board is tilted on the platter. Every sample is timestamped by the crystal rather than the sensor's own clock.

**Gravity.** On a platter tilted by a fraction of a degree, gravity rotates once per revolution in the sensor's X and Y axes. Its phase, timed by the crystal, is an absolute angle. The gyroscope's scale and offset show up as a slow drift of that phase, and are removed. No per unit calibration is needed, and it should work on any deck.

**Mean Speed.** The mean speed is the slope of the corrected angle over the last 60 seconds, the same "drift per minute" a strobe is read by in the NAB standard. Spin-up and handling are left out of the window.

**Live Speed.** The live speed is the gyroscope rate averaged over exactly one revolution, corrected by the same scale.

**Wow & Flutter.** The speed deviation from 0.5 Hz upwards, with the sensor's own noise removed, reported as an NAB style average deviation.

**Display.** Every digit shown is a digit the measurement backs up.

**Memory.** Once the board has seen the platter stopped, it stores its gyroscope calibration and noise floor in flash. After that it can be dropped straight onto a spinning platter.

The full method is in ```docs/METHOD.md```.

# Operation

Put rŵan on the platter and start the motor.

The board finds the once per revolution signal within a couple of revolutions and starts measuring. It shows *settling* while it locks on, *measuring* with 10 to 30 seconds of data, and *settled* after 30 seconds. From then on, the mean speed is taken over the last minute. If the board is moved or handled, it shows *moving* and those seconds are left out.

The first time, power it with the platter stopped for fifteen seconds, and stop the motor for fifteen seconds at the end, so it learns its own calibration. After that it is ready whenever it is put down.

# Results

On a testbed belt drive deck at 33⅓, rŵan measures approximately ±0.0013 to 0.002 RPM in 60 seconds, with wow and flutter of 0.03 to 0.04 %.

The gyroscope and gravity estimates agree to 0.005 % over 40 second windows, and a simulated recording at a known 33.400 RPM is recovered as 33.399 to 33.401.