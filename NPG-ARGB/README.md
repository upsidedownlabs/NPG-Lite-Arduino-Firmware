# NPG ARGB

Control the NeoPixel LEDs on NPG Lite, or any addressable RGB (NeoPixel / WS2812) LED strip, with one-channel EMG. Flex to fade the LEDs in, relax to fade them out.

## What You Need

**Using the NPG Lite NeoPixels (default):**

- NPG Lite with the `NPG-ARGB.ino` firmware
- Three gel electrodes
- Alcohol swabs for cleaning the skin

**Using a custom LED strip (optional), also add:**

- Any addressable RGB LED strip (NeoPixel / WS2812)
- STEMMA QT / Qwiic cable

## Connections

### NPG Lite NeoPixels (default)

No wiring needed. The sketch is set up for the 6 NeoPixels on NPG Lite (pin 15).

### Custom LED Strip

1. Connect the strip to the Qwiic port of NPG Lite using a STEMMA QT / Qwiic cable:
   - Blue (SDA, pin 22) to the strip's data-in (DIN)
   - Red (3V3) to the strip's power
   - Black (GND) to the strip's GND

   The data wire can be either Blue (SDA, pin 22) or Yellow (SCL, pin 23). Just set `LED_PIN` to the pin of the wire you used.

   You can use a STEMMA QT to male jumper cable, or cut one end of the cable and solder the wires directly to the strip.

   **Power:** The strip is powered from the Qwiic port's 3V3, so use a short strip. For longer strips, use a separate power supply and connect its GND to NPG Lite's GND.
2. In the sketch, set `LED_PIN` to `22` (or `23` if you used the Yellow wire) and `NUM_PIXELS` to the number of LEDs on your strip.

## Electrode Placement

1. Clean the skin on the back of your upper arm (triceps) with alcohol swabs and let it dry completely.
2. Connect the EMG electrodes to channel A0:
   - Place the positive and negative electrodes on the triceps, a few centimetres apart.
   - Keep both electrodes parallel to the muscle fibres.
   - Place the reference electrode on a nearby bony area, for example the elbow.

## Getting Started

1. Upload the firmware and turn on or reset NPG Lite.
2. Flex your arm to fade the LEDs in, relax to fade them out.

## Customization

All settings are at the top of the sketch.

| Setting         | What it does                                                        |
|-----------------|---------------------------------------------------------------------|
| `LED_PIN`       | Pin driving the LEDs (default 15 for NPG Lite, 22 or 23 for a Qwiic strip) |
| `NUM_PIXELS`    | Number of LEDs (default 6 for NPG Lite)                             |
| `EMG_THRESHOLD` | Envelope level above which the LEDs fade in                         |
| `FADE_MS`       | Time in ms for a full fade from off to full, and back               |

### Setting the Threshold

1. Open the Serial Plotter or Serial Monitor at 115200 baud. The sketch prints the EMG envelope.
2. Note the value when the muscle is relaxed and when it is flexed.
3. Set `EMG_THRESHOLD` somewhere between the two.
   - LEDs turn on without flexing: increase it.
   - LEDs do not turn on when flexing: decrease it.

### Setting the Fade Speed

- Lower `FADE_MS`: faster fade.
- Higher `FADE_MS`: slower, smoother fade. For example, `2000` gives a 2 second fade.