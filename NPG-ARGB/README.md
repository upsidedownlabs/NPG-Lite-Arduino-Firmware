# NPG ARGB

Control the six onboard NeoPixel LEDs on NPG Lite with one-channel EMG. Flex to fade the LEDs in, relax to fade them out.

## What You Need

- NPG Lite with the `NPG-ARGB.ino` firmware
- Three gel electrodes and three BioAmp Snap Cables
- Alcohol swabs for cleaning the skin

## Connections

No LED wiring is needed. The sketch is set up for the six NeoPixels on NPG Lite (pin 15).

External LED strips are not supported yet, as the wiring and power need to be tested for each strip.

## Upload Firmware

1. In Arduino IDE, install **esp32** by Espressif Systems version **3.2.0** from Boards Manager and **Adafruit NeoPixel** from Library Manager. Select **ESP32C6 Dev Module** with **USB CDC On Boot: Enabled**.
2. Disconnect the electrode leads from NPG Lite before connecting USB for upload or Serial Monitor checks. Turn on the board and upload the firmware over USB.
3. Unplug the USB cable. Run NPG Lite on battery whenever the electrode leads are connected to the board.

## Electrode Placement

1. Clean the skin on the back of your upper arm (triceps) with alcohol swabs and let it dry completely.
2. Connect the EMG electrodes to channel A0:
   - Place the positive and negative electrodes on the triceps, a few centimetres apart.
   - Keep both electrodes parallel to the muscle fibres.
   - Place the reference electrode on a nearby bony area, for example the elbow.

With USB unplugged and the board on battery, flex your arm to fade the onboard LEDs in and relax to fade them out.

## Customization

All settings are at the top of the sketch. Upload the sketch again after changing any of them.

| Setting         | What it does                                          |
|-----------------|-------------------------------------------------------|
| `EMG_THRESHOLD` | Envelope level above which the LEDs fade in           |
| `FADE_MS`       | Time in ms for a full fade from off to full, and back |

### Setting the Threshold

1. With NPG Lite running on battery and USB unplugged, use the LEDs to check the threshold while your arm is relaxed and while you flex.
   - LEDs turn on without flexing: increase `EMG_THRESHOLD`.
   - LEDs do not turn on when flexing: decrease `EMG_THRESHOLD`.
2. Disconnect the electrode leads from NPG Lite before reconnecting USB to upload each change. Unplug USB before reconnecting the leads.

The sketch prints the EMG envelope at 115200 baud for USB Serial checks with the electrode leads disconnected from the board. Use the battery-powered LED feedback to tune with electrodes connected.

### Setting the Fade Speed

Use a positive value for `FADE_MS`.

- Lower `FADE_MS`: faster fade.
- Higher `FADE_MS`: slower, smoother fade. For example, `2000` gives a 2 second fade.
