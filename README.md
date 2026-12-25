# ChiplessLRS for the Lun-E RC: bench fixes

A modified copy of the `esp-sdr-main` firmware and `lun-e-rc` files from
[ChiplessLRS](https://github.com/misaelzapata/ChiplessLRS), which drives a whybit Lun-E RC
(ESP32-C3) from an ExpressLRS 3.x radio using only the ESP32-C3's own Wi-Fi receiver.

The upstream Lun-E RC target had only run in simulation. These changes were made on
25 December 2026 while bringing it up on a real rover with a RadioMaster T8L
(250 Hz, ELRS 3.x). With them the rover holds 100 to 124 of 125 asked packets a second
at 3 m and drives from the right stick.

## Changes

All in `esp-sdr-main/main/targets/esp32c3/`; `fixes.patch` holds the three link fixes as a diff
against upstream.

| File | Change |
| --- | --- |
| `c3_lora.c` | The two upchirps before the data peak one bin above the preamble. `c3l_track` aligned them to bin 0, which put every data symbol one bin off, so every tracked packet failed. |
| `rover_link.h` | Only a sync packet may start a link. A stick packet from the channel next to the sync channel got through the channel filter and started the link at the wrong hop index. |
| `rover.h` | While following, a valid sync packet that disagrees with the hop index restarts the link from that packet. |
| `rover_eyes.h`, `rover_font.h` | The animated OLED eyes of the stock Lun-E RC firmware (wake-up, blinking, looking where the stick points, falling asleep), ported from `eyes.cpp`. There is no spare time in the receive loop, so each redraw costs a packet: about 100 of 125 a second get through with the eyes on. A click of the button moves to the next expression; holding it for 1.5 s is still sleep. `EYES?` and `EYES MOOD <0-5>` over serial. |

`rover.h.diag` and `receiver.c.diag` are the diagnostic versions used to find these
(`RDBG`, `RDUMP`, `RHIST`, `RTRACE`, `RSCAN` commands). They are not built.

## Build and flash

Built with ESP-IDF v6.1 (upstream pins a later commit; v6.1 behaves the same on the bench).
In `esp-sdr-main`:

    idf.py -B build-c3 -DIDF_TARGET=esp32c3 -DSDKCONFIG=build-c3/sdkconfig -DSDKCONFIG_DEFAULTS=sdkconfig.defaults.esp32c3 build

Flash the app only, which keeps the binding and motor settings:

    python -m esptool --chip esp32c3 --port PORT write-flash 0x10000 build-c3/esp_sdr.bin

`LunE-ChiplessLRS-app-fixed.bin` is that app image, prebuilt. The same build can be flashed from the
browser at [whybit.in/flash](https://whybit.in/flash/) ("Lun-E RC × ExpressLRS"), which also has
pop-ups for the binding phrase and the motor directions. `lun-e-rc/LunE-ChiplessLRS-full.bin`
is the unmodified upstream image. See `lun-e-rc/README.md` for setup, serial commands and backup.

## Known gaps

- `lun-e-rc/tests` still model the old behaviour (reference chirps at bin 0, links started from
  stick packets) and have not been updated or rerun.
- Flashing from the browser and setting the binding there work on one rover. The motor setup
  pop-up, the falling-asleep animation, the `NO BINDING` caption and the button click have not been
  confirmed on a rover yet.
- Flashing from the browser with "erase device" ticked clears the binding and the motor settings.
- The link now waits for a sync packet, so it can take longer to start (about 15 s on the bench).
- With the radio right beside the rover the receiver clips. Keep it a metre or more away.

## License

GPL-3.0, see `LICENSE`. ChiplessLRS is a modified version of ESP-SDR by ESPARGOS; this is a
modified version of ChiplessLRS, changed in December 2026, under the same license.
