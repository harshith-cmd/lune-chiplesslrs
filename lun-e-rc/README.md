# ChiplessLRS for the Lun-E RC (ESP32-C3) - experimental

Drives a whybit Lun-E RC from an ExpressLRS 3.x radio using only the rover's own ESP32-C3. No radio
chip is added.

**Status: tested in simulation only. It has not run on a real rover yet.** The radio capture method is
the one from `esp32c3-reader`, which was used on real hardware. The decoder, link logic and motor
control are new.

## What you give up

It replaces the whole rover firmware. The eyes, headlights, Connect remote and web drive page do not
work while it is installed. Restore your backup to get them back.

## 1. Back up the rover first

Close other programs that use the port. Replace COM4 with your port.

    pip install esptool
    python -m esptool --chip esp32c3 --port COM4 read-flash 0 ALL lun-e-backup.bin

Keep `lun-e-backup.bin` safe: it holds the rover's firmware, pairing and settings. It should be 4 MB.

## 2. Set up the radio (RadioMaster T8L)

- Packet rate **250 Hz**, switch mode **Wide**. Any telemetry ratio works.
- Link mode **Normal**, Model Match **off**.
- Set a **binding phrase** of your own on the ELRS web page.
- Channel 1 must be roll (right stick left/right) and channel 2 pitch (right stick up/down), as in AETR.
- ExpressLRS 4.x is not supported.

The radio will not show a connection, because the rover never transmits.

## 3. Flash

**Put the rover on a stand with its tracks off the table.**

    python -m esptool --chip esp32c3 --port COM4 write-flash 0x0 LunE-ChiplessLRS-full.bin

If the port does not appear, short JP1 while plugging in USB, flash, then remove the short.

## 4. Set the phrase and check the motors

Open a serial terminal on the port (newline line endings), type `CAPS` and press Enter, then:

| Command | What it does |
| --- | --- |
| `ELRSPHRASE your phrase` | Store the binding phrase, exactly as on the radio |
| `MOTOR TEST` | Left track forward, pause, right track forward |
| `MOTOR SWAP 1` | Use if the right track moved first |
| `MOTOR LEFT 1`, `MOTOR RIGHT 1` | Reverse a track that ran backwards |
| `MOTOR SPEED 60` | Top speed in percent, 20 to 100. Starts at 60 |

Each answers `OK`. Settings are kept. Typing anything stops the rover for ten seconds.

## 5. Drive

Ten seconds after the last command, or half a second after power-up, it starts looking for the radio.
Usually that takes a few seconds. **Leave the right stick centred for a moment**, then drive with it.

- The motors stop 0.3 s after the signal is lost, and need the stick centred again to restart.
- Hold the rover's button for 1.5 s to sleep. Press it to wake. It also sleeps after 10 minutes
  without a radio.

## If it does not work

The terminal shows one line a second:

    SEARCH captures signals
    LINK received asked decode_us bad_bits CH steering drive

| You see | It means |
| --- | --- |
| `SEARCH` with signals staying at 0 | No 250 Hz signal heard. Check the packet rate and move closer |
| `SEARCH` with signals rising | A radio is heard but the phrase differs, or it runs ELRS 4.x |
| `LINK` about 125 or 62, motors still | Look at CH: both must read about 1500 with the stick centred |
| `LINK` well below asked | Weak signal or interference |

## Go back

    python -m esptool --chip esp32c3 --port COM4 write-flash 0x0 lun-e-backup.bin

## Build and test

With ESP-IDF at commit 25fe69f946311abdaf9ad56591f25fedbc20ac98, in `esp-sdr-main`:

    idf.py -B build-c3 -DIDF_TARGET=esp32c3 -DSDKCONFIG=build-c3/sdkconfig -DSDKCONFIG_DEFAULTS=sdkconfig.defaults.esp32c3 build

`python3 tests/test_link.py` and `python3 tests/test_decoder.py` need numpy and gcc, no hardware.

GPL-3.0, like ChiplessLRS and ESP-SDR, which it is built from. Modified December 2026.
