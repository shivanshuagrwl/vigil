# Vigil

A camera for a small shop or room, built on a cheap ESP32-CAM board. It shows a live view, records to an SD card, and lets you pick your Wi-Fi from your phone instead of editing code.

This is a hobby project that grew out of a real need. It works within the limits of a very small chip, and this README tries to be honest about those limits.

## What it does

- Live view in a browser on your own network
- Records one-minute clips to SD and deletes the oldest when the card fills up
- Marks clips with motion, if you add a PIR sensor
- Wi-Fi setup from a phone (hotspot page or QR code), remembers the last 3 networks
- Restarts itself if the camera or connection gets stuck
- Optional: sends video to a relay server so you can watch from outside (see below)

## What is not in this repo

The firmware can talk to a relay server, but **the relay and the phone web app are not included yet**. Out of the box you get local viewing and SD recording only.

## Shopping list

Needed:

| Item | Notes |
|---|---|
| AI-Thinker ESP32-CAM (with PSRAM) | The board this code targets |
| GC2145 camera module | Often what ships on these boards. The wide-view settings are written for it |
| USB programmer | An ESP32-CAM-MB base is easiest. An FTDI adapter plus jumper wires also works |
| 5 V power supply, 2 A | Weak USB ports cause random restarts |
| microSD card, FAT32 | Needed for recording |

Optional:

| Item | Why |
|---|---|
| PIR sensor (HC-SR501 or AM312) | Motion marks. Signal goes to GPIO 13 |
| Enclosure and wall mount | Keeps dust out and the camera still |
| OV2640 camera with a 120 degree lens (24-pin) | Wider picture from the lens itself. **Not tested with this code**: the view settings are skipped for it, and it would need a JPEG capture mode to run fast |

## Flashing

1. Install the Arduino IDE.
2. In Boards Manager, install **esp32 by Espressif Systems**, version 3.x.
3. Open `firmware/vigil/vigil.ino`. Keep all the files in that folder together.
4. Choose the board **AI Thinker ESP32-CAM**.
5. In the `CONFIG` block, change `WEB_PASS` and set `TZ_INFO` to your time zone.
6. With an FTDI adapter, connect GPIO 0 to GND before uploading, then remove it and press reset. The MB base usually does this for you.
7. Open the Serial Monitor at 115200 with line ending "Newline".

## First start

If the camera knows no Wi-Fi, it opens a hotspot for a few minutes:

- Name: `Vigil-Setup`
- Password: `vigil1234`
- Page: `http://192.168.4.1`

Tap your network and enter the password. Only 2.4 GHz works.

Two other ways: show the camera a Wi-Fi QR code while it is in setup mode, or put a `wifi.txt` file on the SD card (name on line 1, password on line 2). The file is deleted after it is read.

Once connected, the Serial Monitor prints the camera's address. Open it and log in with the user `admin` and your `WEB_PASS`.

At boot you get 10 seconds to type `WIPE`. This erases the whole SD card, so only do it on purpose.

## Picture settings

| Setting | Meaning |
|---|---|
| `PROFILE` | 4 = fast (240x176), 2 = 320x240, 1 = 640x480 |
| `VIEW` | 3 to 6. Higher is wider and slower (profile 4, GC2145) |
| `SENSOR_PLL` | 0x82 is the driver default. Higher values may break frames |

You can also type `v4` or `p82` in the Serial Monitor to try values without flashing. They reset on restart.

Expect low frame rates. On the author's board, the widest view managed about 3 to 4 fps. The current defaults (VIEW 5, 0x82) have not been tested on hardware.

## Troubleshooting

| You see | Try |
|---|---|
| `FB-SIZE: x != 84480` over and over | Frames are arriving incomplete. Set `SENSOR_PLL` to 0x82, then try a smaller `VIEW` |
| Camera init FAILED | Reseat the camera ribbon with the power off |
| Random restarts | Use a better 5 V supply and a short cable |
| SD mount FAILED | Format the card as FAT32 |

## Safety and privacy

- The local page uses plain HTTP. Use it only on a network you trust and do not forward the port to the internet.
- Change `WEB_PASS`. The setup hotspot password is public too, since it is written here (change it in `wifi_qr.h`).
- Never commit your Wi-Fi password or relay key.
- If you record people, tell them, and check the rules where you live.

## Using your own relay

Set `RELAY_HOST` and `RELAY_KEY`, and set `LOCAL_WEB` to 0 to save memory. The camera opens a secure WebSocket to `/ws/cam?key=...` on your host. Setting a real key also turns on wireless upload from the Arduino IDE, using that key as the password.

## Licence

MIT. The bundled QR library, [quirc](https://github.com/dlbeer/quirc) by Daniel Beer, is under the ISC licence.

## Developed by Shivanshu Agarwal.

