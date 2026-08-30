# XIAO ESP32-C6 Zigbee PIR

Battery-powered occupancy sensor for a Seeed Studio XIAO ESP32-C6. It joins an existing Zigbee network (Zigbee2MQTT), reports motion and battery, then deep-sleeps.

## Hardware

| Signal | XIAO pin | GPIO | Notes |
|---|---|---|---|
| SR602 OUT | D1 | GPIO1 | Active HIGH, ~2.5 s pulse. LP pin used for ext1 wakeup. |
| Battery divider midpoint | D0 | GPIO0 | 20k / 20k across the cell. ADC1_CH0. |
| BOOT | B0 | GPIO9 | Hold 5 s at power-on to factory-reset Zigbee NVS. |
| Cell | BAT+ / BAT− | — | Single Li-ion through TP4056. |

GPIO0 and GPIO1 are also the 32 kHz XTAL pins. Firmware uses the internal RC oscillator so those pads stay free. Do not enable an external 32 k crystal.

The 20k/20k divider draws about 90 µA continuously. That is the largest always-on load after the SR602 (~20 µA). A later swap to 200k/200k (same ratio) cuts divider current by 10×; firmware does not change.

Power the XIAO from the cell, not from a leaking TP4056 load output if you can avoid it. Cheap TP4056 modules and charge LEDs can waste more than the MCU in sleep.

## Build and flash (PlatformIO + ESP-IDF)

```bash
pio run
pio run -t upload
pio device monitor
```

The project uses the pioarduino Espressif32 platform (ESP-IDF 5.5) and `espressif/esp-zigbee-lib` 2.x. The first build downloads the platform, IDF, and Zigbee components.

If Homebrew PlatformIO fails with `ModuleNotFoundError: littlefs` or `fatfs`, install those packages into PIO’s Python:

```bash
$(brew --prefix platformio)/libexec/bin/python -m pip install littlefs-python fatfs-ng
```

## Pairing with Zigbee2MQTT

1. Copy [`z2m/xiao_pir.mjs`](z2m/xiao_pir.mjs) into Zigbee2MQTT’s `external_converters` folder (same directory as `configuration.yaml`).
2. Restart Zigbee2MQTT.
3. Enable **Permit join** in Zigbee2MQTT (the coordinator must be open; status `0x03` means no open network was found).
4. Keep the XIAO near the coordinator for the first join. Firmware turns on the XIAO RF switch (GPIO3 low) and uses the ceramic antenna.
5. Power the sensor. First join stays awake about 60 seconds so Z2M can interview it.
6. You should see occupancy and battery entities. Model ID is `XIAO-PIR`, vendor `SeeedDIY`.

### Factory reset

Hold **BOOT** for 5 seconds at power-on, then release. NVS is erased and the device steers again.

## Runtime behavior

- **Motion:** GPIO1 HIGH wakes the chip. It rejoins, reports occupied + battery, waits until the PIR goes LOW (90 s cap), reports unoccupied, then sleeps.
- **Battery:** Reported on every motion event and every 15 minutes from the RTC timer.
- **Sleep:** Deep sleep with ext1 `ANY_HIGH` on GPIO1 plus a 15-minute timer. The firmware will not re-arm HIGH wakeup while the PIR is still HIGH.

## Power notes

Six months on a 2000 mAh cell is realistic only if deep-sleep current stays in the tens of microamps, the TP4056/LEDs are quiet, and motion is not constant. Stock XIAO light sleep is milliamps and will not last months; this firmware does not use it.
