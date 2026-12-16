# Setup and troubleshooting

How to build and flash the sorter, and what to check when the board or the camera does not come up. The [main README](../README.md) covers the hardware, the wiring, and how the firmware decides to sort.

## Requirements

- Arduino IDE with the Espressif ESP32 board package installed: `esp32` by Espressif **2.0.17**.
- The Edge Impulse Arduino export `waste_detection_inferencing` **v1.0.5**. The sketch includes `waste_detection_inferencing.h`.
- An FTDI USB-to-serial adapter, for the upload and for the serial monitor.

## Board settings

| Setting | Value |
| --- | --- |
| Board | AI Thinker ESP32-CAM |
| PSRAM | Enabled (required) |
| Partition scheme | Huge APP (3 MB No OTA / 1 MB SPIFFS) |
| ESP32 core | esp32 by Espressif 2.0.17 |

## Import the Edge Impulse library

1. In Arduino IDE, open **Sketch -> Include Library -> Add .ZIP Library...** and select the `waste_detection_inferencing` ZIP exported from Edge Impulse.
2. Check that the sketch finds `waste_detection_inferencing.h`. If the include is still reported as missing, reopen the IDE and confirm the library is listed under **Sketch -> Include Library**.

## Upload and restart

1. Open `firmware/waste_detection_sorter/waste_detection_sorter.ino`.
2. Compile with the board settings above.
3. Connect the FTDI adapter and put the board in its serial bootloader mode. On this board GPIO0 is both the camera's XCLK pin (`XCLK_GPIO_NUM` in the sketch) and the boot-mode pin: hold it to GND, reset the board, and start the upload.
4. Remove the GPIO0 link and reset the board again, so it starts the sketch in normal boot mode.
5. Open the Serial Monitor at **115200 baud**.

Never connect the FTDI 5 V output and the buck converter's 5 V output to the rail at the same time.

## A normal boot

```text
Center point = 135
Labels: can=#1 plastic=#2 (of 3)
Ready. Keys: l=left r=right c=center s=sweep +/-=adjust k=save center d=default
```

The label numbers are the model's own indices, so they can differ between exports. Set and save the servo centre before the first sort; the calibration keys are listed in the [main README](../README.md#firmware-and-setup).

## Troubleshooting

| Serial output | What it means | What to do |
| --- | --- | --- |
| `ERR: PSRAM not found. In Arduino IDE set Tools > PSRAM > Enabled` | The build has PSRAM switched off. | Set **Tools -> PSRAM -> Enabled**, recompile and upload. |
| `ERR: failed to allocate the image buffer in PSRAM` | The frame buffer for the 320 x 240 RGB snapshot could not be allocated. | Same PSRAM setting. If it still fails, reset the board and check that the module really has PSRAM. |
| `Camera init failed with error 0x...` then `ERR: camera init failed - check the camera ribbon and power, restarting...` | `esp_camera_init()` returned an error. | Reseat the camera ribbon and check the supply. The board restarts itself after three seconds. |
| `ERR: labels 'can' and 'plastic' were not found in the model` | The imported library is not the v1.0.5 export with these labels. | Re-import the correct Edge Impulse ZIP. |
| `ERR: too many capture/inference failures, restarting...` | Ten frames in a row failed to capture or classify. | Check the ribbon and the power; the board restarts itself. |
| Nothing at all on the Serial Monitor | The board is not running the sketch. | Check the port and the 115200 baud rate, and that the board was restarted in normal boot mode rather than left in bootloader mode. |
| The log runs but the servo does not move | The sorter is running, the servo is not. | Check the servo signal on GPIO 13, its own 5 V supply, and the shared ground, as drawn in the wiring references. |
