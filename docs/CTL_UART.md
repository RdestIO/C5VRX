# Control line on D6 (RdestIO/C5VRX fork)

A one-wire UART that lets another board (first user: an ESP32-P4 air box that captures the C5's video
through Clock Pin D10) read and set the receiver's channel, video standard and channel scan. It is a change
of the **RdestIO/C5VRX** fork of [C5VRX](https://github.com/Twotoz/C5VRX) by Twotoz and the C5VRX
contributors (official website with the Discord invite: https://twotoz.github.io/C5VRX/); it is not an
official C5VRX feature. Code: `main/ctl_line.h` (protocol, host test `test/test_ctl_line.c`),
`main/ctl_uart.c` (UART task), small hooks in `main/control.c` (commands with an argument) and
`main/main.c`.

## Hardware

- **Only with EXPERIMENTAL / Clock Pin D10 ON** (and the bit-2 resistor branch moved from D6 to D3, as for
  Clock Pin D10 itself). Then D6/GPIO11 carries no DAC bit. With Clock Pin D10 OFF the line stays off
  (`CTL_UART off ...` in the boot log) and D6 keeps driving the DAC.
- One wire, both ends open drain, idle high:

| From | Part | To |
|---|---|---|
| XIAO C5 **D6** (GPIO11) | **470 ohm** in series | host GPIO (TX and RX on the same pin, open drain) |
| host GPIO | **4.7 kohm** pull-up | host 3.3 V |
| XIAO GND | | host GND |

- The series resistor matters: at every C5 reset the ESP32-C5 ROM prints its boot log on GPIO11 (UART0
  TX) with a push-pull driver at 115200. If the host pulls the line low at that moment, the resistor limits
  the current. The host simply ignores the boot log (it is not framed, see below).
- 115200 baud, 8N1.

## Protocol (version 1)

- The **host asks, the C5 answers**. The C5 never sends anything by itself (one wire: no collisions).
  Send the next request only after the reply (or a timeout).
- Lines are ASCII, NMEA style, with a checksum:
  - request `>` body `*` hh `\n`
  - reply `<` body `*` hh `\n`
  - hh = two hex digits (upper case sent, both cases accepted) = XOR of all body bytes. `\r` is ignored.
- Anything outside a framed line is skipped (ROM boot log, noise, the host's own echo). A `>` always starts
  a new request. A request with a bad checksum, no checksum or a body over 63 characters gets **no
  reply**: the host times out and sends it again.
- On one wire each side receives its own bytes back. The C5 skips its echo by the framing (a reply starts
  with `<`); the host must do the same (skip until `<`).

| Request body | Reply body | Notes |
|---|---|---|
| `id` | `id C5VRX fw=<version+commit> proto=1 clock=1 rx_bad=<n>` | rx_bad = framed lines the C5 dropped (checksum, length) |
| `chans` | `chans R1:5658 R2:5695 ... L8:5621 X1:4990 ... Y8:5613` | the channel table in index order, name:MHz (64 entries, ~520 characters; X and Y since 5.0.0-rdest-ctl.3) |
| `q` | `q ch=R1 freq=5658 video=1 std=AUTO scan=0 busy=0 up=123` | state: channel, receive MHz, video signal seen in the last 0.5 s, standard setting, channel scan running, a calibration owns the receiver, uptime in s (a smaller value = the C5 restarted) |
| `ch <name>` | `ok ch=<name> freq=<MHz>` or `err ch busy` / `err ch timeout` | retunes, saved in NVS like a menu change; same channel = `ok` without a retune |
| `freq <MHz>` | `ok freq=<MHz> ch=<name>` or `err freq busy` / `err freq timeout` | since 5.0.0-rdest-ctl.3: tunes to a frequency by hand, 4900 .. 6000, four digits, no leading zero (else `err freq bad`). A table frequency becomes that channel (the first one: 5880 = R7, not F8); any other is channel `MAN` (`q ch=MAN`). Saved in NVS (settings channel byte 64 + key `man_mhz`); same frequency = `ok` without a retune |
| `std AUTO` / `std NTSC` / `std PAL` | `ok std=<mode>` or `err std busy` / `err std timeout` | saved like the menu's VIDEO item |
| `scan` | `ok scan=1` or `err scan busy` / `err scan timeout` | answered once the scan has started; `q` shows `scan=1` until it ends, then the new `ch=` |
| anything else | `err <first word> bad` | unknown command, unknown channel name (names are case sensitive), unknown standard |

`busy`: a calibration or the channel scan owns the receiver, or the command queue is full; nothing changed,
try again later. `timeout`: the control task did not run the command within 2 s.

Timing: `id`, `chans`, `q` answer within a few ms; `ch` and `std` after the control task applied them
(normally well under 100 ms, at most 2 s); `scan` within 2 s (then the scan itself takes seconds). A host
waits ~2.5 s for set commands and ~100 ms for the others.

Changes made on the C5 itself (BOOT button, USB console keys, the menu, the end of a scan) are seen by the
next `q`; a host that wants change notices polls `q` (e.g. every 250 ms) and compares.

## Example

```
>id*0D                      (XOR of "id")
<id C5VRX fw=5.0.0-rdest-ctl.1+30f506b1abcd proto=1 clock=1 rx_bad=0*hh                 (hh depends on the fw string)
>ch R1*48
<ok ch=R1 freq=5658*62
```

## Channel table (RdestIO fork, 5.0.0-rdest-ctl.3)

48 channels of upstream (R, A, B, E, F, L) plus **X** (X1..X8 = 4990, 5020 .. 5200, step 30) and **Y** (a second
low band as some manufacturers number it: Y1..Y8 = 5333, 5373 .. 5613, step 40; L stays 5362 .. 5621). The new
bands are appended after L, so a channel index stored by an older build keeps its channel. Hand-set frequencies
(`freq`, 4900 .. 6000 MHz) and the X band lie partly outside the documented C5 range (5180 .. 5885): the
receiver tunes them with `phy_set_freq` like R8 / E6..E8; X-band reception was checked by the user on the bench
(2026-12-01). The OSD menu shows a hand-set frequency as channel `MAN`, band `?`; BAND / CHANNEL go back to R1.

**Future (noted 2026-12-01, user):** upload a new VRX channel table without reflashing the whole C5 - e.g. a
`table` command on this line (or the USB console) that writes name:MHz pairs to NVS, read at boot instead of
the built-in table (built-in = fallback; the P4 re-reads `chans`). Not designed or implemented yet.

The boot log line `CTL_UART on gpio=11 baud=115200 proto=1 ...` (USB console) shows the line is up; every
`ch` / `std` / `scan` request also prints a `CTL ...` line there.
