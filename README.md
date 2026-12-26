# GB Receiver

<div align="center">
  <img src="gb_receiver.jpg" width="30%" alt="GB Receiver board">
</div>

Firmware for the receiver side of the GB Remote system: an ESP32-C3 on the
board that takes throttle from a [GB Remote](https://github.com/georgebenett/gb_remote)
over BLE and drives a VESC over CAN, and reports VESC and JBD (Jiabaida)/Kaly
BMS telemetry back to the remote.

> **Safety:** this firmware moves a vehicle and is experimental. Test every
> build with the wheels off the ground. When the BLE link drops the failsafe
> brakes the board, unless the remote was switched off while it stood still.

## Features
- Throttle/brake from the remote, with smart reverse, reverse lockout,
  assistive push, speed limit and ride-profile current caps (set from the remote)
- Traction control and ABS, off until set from the remote. Both need fresh
  wheel speeds: a VESC whose CAN status 1 comes too slowly is asked for its
  speed instead (firmware 5.03 or newer, nothing to set). If the answers are
  slow too, both stay off, the brakes are the rider's, and the remote says so.
  ABS keeps the wheels turning; it does not make stops shorter
- VESC telemetry over CAN, JBD/Kaly BMS over UART, trip odometer
- Pairing from the remote, or over USB with the configuration tool
- Firmware updates from the remote over BLE (the remotes bundle this image)

## Pairing
1. A receiver with no remote advertises as `GS-OPEN` and lists the first remote
   that authenticates. From then on only listed remotes can connect (`GS-THUMB`).
   A listed remote can let one more in with `GB_CMD_ALLOW_PAIRING`: for 60 s,
   board standing still, up to four remotes. `GB_CMD_FORGET` takes the sender, or
   all the others, off the list. Lost the only remote? Remove it over
   USB (`CMD_UNPAIR_REMOTE`, in the configuration tool) and pair the new one.
2. The remote bonds with the passkey `CONFIG_GB_BLE_PASSKEY` (same value on
   both sides; the default is public, so set your own for builds you ship).
3. Throttle and commands are accepted only over the encrypted link.

## Build
ESP-IDF 5.5.x, target esp32c3:

```sh
idf.py build
./bundle_to_remotes.sh   # copy the image and gb_protocol.h into ../gb_remote*
```

Host tests: `for t in test/test_*.c; do cc -Wall -Wextra -Itest/stubs -Icomponents/vesc -o /tmp/t $t -lm && /tmp/t; done`

`main/gb_protocol.h` defines the remote ↔ receiver protocol; this repository
owns it and `bundle_to_remotes.sh` syncs it into the remotes.

## License
GPL-3.0-or-later (it includes GPL code from VESC); see [LICENSE](LICENSE) and
[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md). `main/gb_protocol.h` is MIT.
Report security issues as described in [SECURITY.md](SECURITY.md).
