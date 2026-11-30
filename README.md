# CHIRP driver for the Quansheng UV-K10 Pro

**Version 0.2.1**

A [CHIRP](https://chirp.danplanet.com) loadable module that programs the
Quansheng UV-K10 Pro over its USB-C cable. Maintained by F4WAT.

The radio shows up in CHIRP as **Quansheng UV-K10 Pro (F4WAT)**.

## Install

1. Install CHIRP-next.
2. Plug the radio in and note its serial port
   (`/dev/cu.usbmodem*` on macOS, `COMx` on Windows, `/dev/ttyACM*` on Linux).
3. In CHIRP: **Help ▸ Load Module...** and pick `uvk10pro.py`.
4. **Radio ▸ Download From Radio**, choose the port.

Edit, then **Radio ▸ Upload To Radio** to write back. Save a copy of the
downloaded image (**File ▸ Save**) before your first upload.

## What it does

- **Memory channels (1–999):** frequency, offset/duplex, CTCSS/DCS (with split
  polarity), bandwidth, FM/NFM/AM/SSB/CW mode, power, name, scan skip, and
  per-channel extras (busy lockout, reverse, PTT-ID, scrambler, signaling,
  squelch, APRS beacon/RX/TX channel, scan-list membership).
  The radio has a single SSB mode: choosing **USB** or **LSB** in CHIRP both
  select it and show as **SSB** on the radio (a channel read back from the
  radio appears as USB, since the radio does not store the sideband).
- **VFOs:** the 14 A/B-per-band VFOs as CHIRP special channels.
- **Settings:** a full tree, grouped as Basic, Display, Side keys, Radio,
  DTMF, 5-Tone, APRS, Broadcast, APRS messages, DTMF contacts, 5-tone contacts
  and Scan lists. This covers the everyday radio options, the complete DTMF and
  5-tone signaling sub-system, the APRS configuration (callsign, SSID, path,
  comment, symbol, beacon timing, fixed position, TX frequencies, auto-reply),
  the broadcast receiver pages (FM / LW / MW / SW) and the 64 predefined APRS
  messages.

## Upload safety

Uploads are incremental: the driver reads the current content, writes only the
channel records and settings blocks that actually changed, and reads every
write back to verify it before rebooting the radio. It never writes the
calibration data, the CPS password or the factory/hidden parameter area.

## Current limits

- A radio with a CPS password set is not supported yet; remove the password
  with the vendor software first.
- Treat this as validated on the author's radio and firmware. Check the result
  on your own radio after the first upload.

## License

GPLv3. See the header of `uvk10pro.py`.

## Changelog

### 0.2.1
- New channels now default to squelch 1 instead of 0 (open).

### 0.2
- Power: all three radio levels (Low / Mid / High) instead of two; "High" no
  longer writes medium power.
- Add side-key function "Display time" and channel-display "Frequency + name".
- Add SSB and CW channel modes. The radio has one SSB mode: USB and LSB both
  map to it and show as SSB on the radio.
- CW pitch up to 1500 Hz; channel name capped at 10 characters.
- Time-zone field read/write corrected.

### 0.1
- Initial release: channels, VFOs, full settings tree, incremental verified upload.
