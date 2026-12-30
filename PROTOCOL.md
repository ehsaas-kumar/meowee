# Phone protocol (Nordic UART service)

BLE device name: **Meowee**

| UUID | Role |
|---|---|
| 6E400001-B5A3-F393-E0A9-E50E24DCCA9E | service |
| 6E400002-B5A3-F393-E0A9-E50E24DCCA9E | RX (phone writes) |
| 6E400003-B5A3-F393-E0A9-E50E24DCCA9E | TX (Meowee notifies) |

Messages are text lines ending in `\n`. You can test them with the **nRF Connect** app.

## Phone to Meowee
| Message | Example |
|---|---|
| `T,<unix epoch UTC>,<tz minutes>` | `T,1762600000,330` |
| `W,<tempC>,<clear\|cloud\|rain\|storm\|snow>,<city>` | `W,28,clear,Delhi` |
| `M,<title>\|<artist>\|<playing 0/1>\|<pos sec>\|<dur sec>` | `M,Song\|Artist\|1\|30\|200` |
| `N,<app>\|<text>` | `N,WhatsApp\|Mom: call me` |

## Meowee to phone (notify)
`CMD,PREV`, `CMD,NEXT`, `CMD,PLAYPAUSE`, `SOS,<lat>,<lon>,<age sec>`, `LOC,<lat>,<lon>`

## iPhone built-in services (no app needed)
Besides the UART service, the firmware also connects back to the iPhone as a client:
- **AMS** (Apple Media Service): now playing and remote commands
- **ANCS** (Apple Notification Center Service): notifications, call accept / decline
- **CTS** (Current Time Service): sets the clock
These need **pairing** and *Share System Notifications* turned on.
