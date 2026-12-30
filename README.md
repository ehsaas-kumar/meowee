# Meowee 🐱

A cute touch-screen smart companion for a bag / keychain, built on an **ESP32** and a cheap **2.4" TFT shield**.
It talks to an **iPhone over Bluetooth** and shows music, notifications, calls and more.

> **Status: work in progress.** The firmware compiles, but the iPhone link (music, calls, notifications)
> is **not yet confirmed working on hardware**. Expect rough edges. Issues and test reports are welcome.

## Features
- Animated **eyes** idle face that follows your finger, with moods and reactions
- **Music**: now playing from the iPhone (Apple Media Service), generated cover art, play / pause / next / previous
- **Notifications** (Apple Notification Center Service): WhatsApp and others, full message text, scrollable
- **Incoming call** screen with caller name, Accept / Decline buttons
- Clock (3 faces), weather (needs a phone app, see limits), pet, games (Catch Mouse, Tap Rush, Quick Paws, Snake, Memory Match)
- Dice / coin, habit tracker, water reminder, quotes, colour lamp, camera shutter (experimental)
- **20 themes** (Graphite dark and Paper light by default)
- SOS gesture: hold the top bar for 2 s
- Touch-only: no buttons, no sensors

## Hardware
| Part | Notes |
|---|---|
| ESP32 WROOM dev board | ESP32 Dev Module |
| 2.4" 8-bit parallel TFT **Arduino UNO shield** | ILI9341-class, resistive touch (shared with the display bus) |
| LiPo battery | 280 mAh planned, about 1 hour runtime |
| Jumper wires | See [docs/WIRING.md](docs/WIRING.md) |

## Quick start
1. Wire it: [docs/WIRING.md](docs/WIRING.md)
2. Install tools and upload: [docs/GUIDE.md](docs/GUIDE.md)
3. Pair with your iPhone and enable notifications: [docs/GUIDE.md#4-pair-with-the-iphone](docs/GUIDE.md#4-pair-with-the-iphone)

**Important:** set `Tools -> Partition Scheme -> Huge APP (3MB No OTA/1MB SPIFFS)`. The firmware is about 1.3 MB and will not fit the default partition.

## Known limits
- **iPhone cannot reply to messages** over Bluetooth. Call *Accept* is answered on the phone itself; the charm has no audio.
- **Weather** needs a phone app that sends it, or a future Wi-Fi mode. Not working out of the box.
- **Album art** is not provided by iOS; the cover is generated from the title and artist.
- **No call log** from the phone; the Calls page only shows calls since the charm was switched on.
- WhatsApp text needs **Show Previews = Always** on the iPhone.
- ASCII only: emoji and Hindi characters show as `?`.
- Screen **backlight is hard-wired** on this shield, so no brightness control. Some flicker or dimming is possible on shared power.
- Touch is resistive and shares the display bus, so it is less smooth than a capacitive screen.

## Phone protocol
A text protocol over the Nordic UART service lets any app send time, weather, music and notifications.
See [docs/PROTOCOL.md](docs/PROTOCOL.md).

## Repo layout
```
firmware/meowee_v13/meowee_v13.ino   the sketch
docs/WIRING.md                       pinout and wiring
docs/GUIDE.md                        setup, upload, pairing, troubleshooting
docs/PROTOCOL.md                     BLE text protocol
```

## License
MIT, see [LICENSE](LICENSE).
