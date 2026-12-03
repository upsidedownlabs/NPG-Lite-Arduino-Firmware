# EOG Dino

Play the Chrome Dino game or take photos on your phone just by blinking. NPG Lite detects your eye blinks (EOG) and sends them as key presses over Bluetooth, like a wireless keyboard.

- **Dino mode:** a blink presses `Space` to make the Dino jump.
- **Camera mode:** a blink presses `Volume Up`. It takes a photo only if the camera app uses Volume Up as the shutter.

Both modes were tested with the built-in camera app and Chrome on:

- iPhone 16 Pro (iOS 26)
- Samsung Galaxy S24 (Android 16)
- Motorola Edge 70 Max (Android 17)

## What You Need

- NPG Lite with the `EOG-Dino.ino` firmware
- Three gel electrodes
- Three BioAmp Snap Cables
- Alcohol swabs for cleaning the skin
- A computer or phone with Bluetooth

## Electrode Placement

1. Clean the skin on your forehead and behind both ears with alcohol swabs and let it dry completely.
2. Snap the cables onto the gel electrodes and place them:
   - **A0P (positive):** centre of the forehead
   - **A0N (negative):** behind the right ear, on the bony part
   - **REF (reference):** behind the left ear, on the bony part

![NPG electrode placement](../assets/NPGConnectionDiagram.jpeg)

## Getting Started

1. In Arduino IDE, install **Adafruit NeoPixel** from the Library Manager. Select **ESP32C6 Dev Module** with **USB CDC On Boot: Enabled**.
2. Turn on NPG Lite and upload the firmware.
3. Unplug the USB cable. Always run NPG Lite on battery while the electrodes are attached.
4. In your computer or phone's Bluetooth settings, connect to **Blinky Dino xx:xx** (`xx:xx` is from the board's MAC address).
5. Press the **BOOT** button to pick a mode.
6. **Dino:** open `chrome://dino` in Chrome, then blink to jump.
7. **Camera:** open your phone's camera app, then blink to take a photo.

## Modes and LEDs

Press the **BOOT** button to cycle through the modes: Off → Dino → Camera → Off. NPG Lite starts in **Off** mode, so it does not send keys until you choose a mode.

| LED     | Colour     | Meaning                 | A blink sends                  |
|---------|------------|-------------------------|--------------------------------|
| Pixel 0 | Red        | Bluetooth not connected | -                              |
| Pixel 0 | Green      | Bluetooth connected     | -                              |
| Pixel 0 | Blue flash | Blink detected          | -                              |
| Pixel 5 | Red        | Off mode                | Nothing                        |
| Pixel 5 | Blue       | Dino mode               | `Space`, at most every 250 ms  |
| Pixel 5 | Green      | Camera mode             | `Volume Up`, at most once a second |

## Customization

All settings are at the top of the sketch.

| Setting               | What it does                                                  |
|-----------------------|---------------------------------------------------------------|
| `BlinkThreshold`      | Signal level that counts as a blink                           |
| `BlinkResetThreshold` | Signal must fall below this before the next blink is detected |
| `BLINK_DEBOUNCE_MS`   | Minimum time between blinks in Dino mode                      |
| `CAMERA_DEBOUNCE_MS`  | Minimum time between photos in Camera mode                    |

### Setting the Threshold

Pixel 0 flashes blue every time a blink is detected. You can also open the Serial Monitor at 115200 baud to see `Blink detected` messages.

- Blinks are detected when you are not blinking: increase `BlinkThreshold`.
- Your blinks are missed: decrease `BlinkThreshold`.

Keep `BlinkResetThreshold` a little below `BlinkThreshold`.
