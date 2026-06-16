# Guitar Tuner

An Arduino-based chromatic guitar tuner for standard tuning (E2 A2 D3 G3 B3 E4).
Accepts input from a microphone or an audio jack, detects pitch via autocorrelation,
and shows the selected string and measured frequency on a 16x2 I2C LCD.

## Hardware

- Arduino (Uno or compatible)
- 16x2 I2C LCD (address `0x27`)
- Microphone module → `A0`
- Audio jack → `A1`
- 6 string-select buttons → pins `2`–`7` (input pullup)

## Usage

1. Open `guitar_tuner/guitar_tuner.ino` in the Arduino IDE.
2. Install the `LiquidCrystal_I2C` library.
3. Flash to the board.
4. Press a button to pick a string, then play it. The LCD shows the target note and the measured frequency.

The input source (mic or jack) is selected automatically based on signal strength.
