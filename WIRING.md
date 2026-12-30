# Wiring

The display is a standard **Arduino UNO TFT shield** (8-bit parallel). The shield does **not** plug into an ESP32,
so each shield pin is wired to an ESP32 GPIO with jumper wires.

> Match wires by the **labels printed on the shield** (LCD_D0 ... LCD_D7, LCD_WR, LCD_RS, LCD_CS, LCD_RST),
> not by Arduino pin numbers. Shield versions vary: check yours before powering up.

## Pin table

| Shield pin | ESP32 GPIO |
|---|---|
| LCD_D0 | 13 |
| LCD_D1 | 14 |
| LCD_D2 | 25 |
| LCD_D3 | 26 |
| LCD_D4 | 27 |
| LCD_D5 | 16 |
| LCD_D6 | 17 |
| LCD_D7 | 18 |
| LCD_WR | 19 |
| LCD_RS (CD) | 23 |
| LCD_RST | 22 |
| LCD_CS | 4 |
| LCD_RD | **3V3** (read is not used, tie it high) |
| 5V | **VIN** (ESP32 5V input) |
| GND | GND |
| 3V3 (if your shield has it) | 3V3 |

## Touch
The resistive touch plates share the display wires, so **no extra touch wires** are needed:

| Touch plate | Shared with | GPIO |
|---|---|---|
| XP | LCD_D0 | 13 |
| YM | LCD_D1 | 14 |
| XM | LCD_RS | 23 |
| YP | LCD_CS | 4 |

The firmware switches these pins between display and touch mode (see `touchRaw()`).

## Not used in this build
No MPU6050, GPS, pulse sensor, buttons, buzzer or vibration motor.
(`ENABLE_SENSORS 1` in the sketch brings back an old MPU6050 + GPS build: MPU SDA 33 / SCL 21, GPS TX to GPIO39. Not tested in v0.13.)

## Power
- The shield wants **5 V** on VIN. USB gives that directly.
- For battery use you need a LiPo **charger/protection** board and a **boost converter to 5 V** feeding VIN.
  This part is **not finalised or tested in this repo**: check your modules and current capacity
  (ESP32 with Bluetooth plus a TFT backlight can draw a few hundred mA).
- The backlight is hard-wired on the shield, so it cannot be dimmed in software.

## Before first power-up
1. Double-check D0-D7 order, since a swapped pair gives wrong colours or a white screen.
2. Check there is no short between 5V and 3V3.
3. Upload the sketch with USB first, then try the battery.
