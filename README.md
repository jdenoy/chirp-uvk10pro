# CHIRP driver for the Quansheng UV-K10 Pro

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
  polarity), bandwidth, FM/NFM/AM mode, power, name, scan skip, and per-channel
  extras (busy lockout, reverse, PTT-ID, scrambler, signaling, squelch, APRS
  beacon/RX/TX channel, scan-list membership).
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
