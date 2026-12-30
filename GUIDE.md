# Setup guide

## 1. Install the tools
1. Install **Arduino IDE 2.x** from arduino.cc.
2. Open `File -> Preferences`, and in *Additional boards manager URLs* add:
   `https://espressif.github.io/arduino-esp32/package_esp32_index.json`
3. `Tools -> Board -> Boards Manager`, search **esp32** (by Espressif), install version **3.3.x**.
4. `Sketch -> Include Library -> Manage Libraries`, search **LovyanGFX** (by lovyan03), install.
   (`Wire`, `Preferences` and BLE come with the ESP32 core.)

## 2. Open the sketch
Open `firmware/meowee_v13/meowee_v13.ino`.
The folder name and the file name must be the same, so do not rename only one of them.

## 3. Upload settings
Set these in the `Tools` menu:

| Setting | Value |
|---|---|
| Board | **ESP32 Dev Module** |
| Partition Scheme | **Huge APP (3MB No OTA/1MB SPIFFS)** |
| Upload Speed | 921600 (use 115200 if upload fails) |
| Port | your ESP32's COM port |

Then press Upload. If you see `text section exceeds available space in board`, the partition scheme is wrong.
Re-select Huge APP; the IDE sometimes resets it to default.

If the upload hangs on `Connecting...`, hold the **BOOT** button on the ESP32 until it starts.

## 4. Pair with the iPhone
1. On first use, forget any old "Meowee" entry: iPhone `Settings -> Bluetooth -> (i) next to Meowee -> Forget This Device`.
2. Open `Settings -> Bluetooth` and tap **Meowee**.
3. Tap **Pair** on the popup. This is required for music and notifications.
4. Tap the (i) next to Meowee and turn on **Share System Notifications**.
5. For WhatsApp text: `Settings -> Notifications -> WhatsApp -> Show Previews -> Always`.
6. Play a song. The Music page should show it within a few seconds.

The bottom of the eyes screen and the Music page show the link status
(for example "tap PAIR on the iPhone popup" or "no music: Forget Meowee, re-pair").

## 5. Controls
| Gesture | Action |
|---|---|
| Tap | select, open, play / pause |
| Swipe | next, previous, scroll, change value |
| Swipe up on eyes | Menu |
| Swipe down on eyes | Home (clock, weather, pet) |
| Swipe left / right on eyes | change theme |
| Back | swipe right from the left edge, tap `<`, or long press |
| SOS | hold the top bar for 2 s |

## 6. Touch tuning
In the top of the sketch:

```
#define TOUCH_PRESS_MAX 3000
```
- Touch not reacting: raise it (up to 3500).
- Ghost touches: lower it to 2000, then 1200.

## 7. Troubleshooting
| Problem | Try |
|---|---|
| White or blank screen | Re-check the D0-D7 wires and RST/CS/WR/RS |
| Wrong colours | Two data wires swapped |
| Touch is off or inverted | Menu -> Settings -> Touch to recalibrate |
| No music or notifications | Forget Meowee on the iPhone, Arduino `Tools -> Erase All Flash Before Sketch Upload -> Enabled`, upload once, set it back to Disabled, then pair again |
| Screen flickers or is dim | In the sketch set `ENABLE_BLE 0` or `ENABLE_TOUCH 0` to find the cause; check your power source |
| Compile error about size | Partition scheme (see section 3) |
| Compile error in iOS code | Set `ENABLE_IOS_MEDIA 0` or `ENABLE_IOS_NOTIF 0` and report it as an issue |

For debugging, open `Tools -> Serial Monitor` at **115200** baud. Useful lines: `iOS link...`, `pairing OK/FAILED`, `ANCS action...`.

## 8. Feature flags (top of the sketch)
| Flag | Default | Meaning |
|---|---|---|
| ENABLE_SENSORS | 0 | 1 = old MPU6050 + GPS build |
| ENABLE_TOUCH | 1 | 0 = touch off (for testing) |
| ENABLE_BLE | 1 | 0 = Bluetooth off (for testing) |
| ENABLE_IOS_MEDIA | 1 | iPhone Now Playing |
| ENABLE_IOS_NOTIF | 1 | iPhone notifications and calls |
| ENABLE_HID | 0 | camera shutter via BLE remote (experimental) |
| ENABLE_BATTERY | 0 | battery level (needs a divider on GPIO36) |
