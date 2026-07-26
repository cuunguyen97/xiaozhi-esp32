# ESP32-LyraT V4.3 board support for Xiaozhi

## Implemented hardware

| Function | LyraT resource |
|---|---|
| Audio codec | ES8388 over I2C0 |
| Audio data | I2S0, 24 kHz full duplex |
| Microphone | Left onboard analog microphone, mixed down from ES8388 stereo frames |
| Speaker | Xiaozhi mono output through the ES8388/NS4150 onboard path |
| Speaker PA enable | GPIO21 |
| Record button | GPIO36, push-to-talk |
| Mode button | GPIO39, click to toggle chat; hold 1.5 s for Wi-Fi setup |
| Status LED | GPIO22 |
| Display | None |

## Pin map

| Signal | GPIO |
|---|---:|
| ES8388 MCLK | 0 |
| ES8388 BCLK | 5 |
| ES8388 LRCK/WS | 25 |
| ESP32 -> ES8388 data | 26 |
| ES8388 -> ESP32 data | 35 |
| I2C SDA | 18 |
| I2C SCL | 23 |
| PA enable | 21 |
| Record button | 36 |
| Mode button | 39 |
| Green LED | 22 |

## Deliberately not enabled yet

- microSD and its shared GPIO/DIP-switch modes
- headphone-insertion detection on GPIO19
- AUX input detection on GPIO12
- capacitive touch keys
- battery measurement
- an LCD/OLED
- local acoustic echo cancellation

GPIO36 and GPIO39 are input-only pins without internal software pull-ups. The
LyraT board's external button circuit is therefore required; do not copy these
button definitions to a bare ESP32 module.
