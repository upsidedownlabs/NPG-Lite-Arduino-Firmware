# NPG ARGB

Control the six onboard NeoPixel LEDs on NPG Lite with one-channel EMG. Flex to fade the LEDs in, relax to fade them out.

## What You Need

- NPG Lite with the `NPG-ARGB.ino` firmware
- Three gel electrodes and three BioAmp Snap Cables
- Alcohol swabs for cleaning the skin

## Connections

No LED wiring is needed. The sketch is set up for the six NeoPixels on NPG Lite (pin 15).

External LED strips are not supported yet, as the wiring and power need to be tested for each strip.

## Electrode Placement

1. Clean the skin on the back of your upper arm (triceps) with alcohol swabs and let it dry completely.
2. Connect the EMG electrodes to channel A0:
   - Place the positive and negative electrodes on the triceps, a few centimetres apart.
   - Keep both electrodes parallel to the muscle fibres.
   - Place the reference electrode on a nearby bony area, for example the elbow.

## Getting Started

1. In Arduino IDE, install **Adafruit NeoPixel** from the Library Manager. Select **ESP32C6 Dev Module** with **USB CDC On Boot: Enabled**.
2. Turn on NPG Lite and upload the firmware.
3. Flex your arm to fade the LEDs in, relax to fade them out.

## Customization

All settings are at the top of the sketch. Upload the sketch again after changing any of them.

| Setting         | What it does                                          |
|-----------------|-------------------------------------------------------|
| `EMG_THRESHOLD` | Envelope level above which the LEDs fade in           |
| `FADE_MS`       | Time in ms for a full fade from off to full, and back |

### Setting the Threshold

1. Open the Serial Plotter or Serial Monitor at 115200 baud. The sketch prints the EMG envelope.
2. Note the value when the muscle is relaxed and when it is flexed.
3. Set `EMG_THRESHOLD` somewhere between the two.
   - LEDs turn on without flexing: increase it.
   - LEDs do not turn on when flexing: decrease it.

### Setting the Fade Speed

Use a positive value for `FADE_MS`.

- Lower `FADE_MS`: faster fade.
- Higher `FADE_MS`: slower, smoother fade. For example, `2000` gives a 2 second fade.
