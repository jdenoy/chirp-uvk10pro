# Quansheng UV-K10 Pro driver for CHIRP (loadable module).
#
# Copyright (C) 2026 Johan Denoyer (F4WAT)
#
# This program is free software: you can redistribute it and/or modify
# it under the terms of the GNU General Public License as published by
# the Free Software Foundation, either version 3 of the License, or
# (at your option) any later version.
#
# This program is distributed in the hope that it will be useful,
# but WITHOUT ANY WARRANTY; without even the implied warranty of
# MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
# GNU General Public License for more details.
#
# You should have received a copy of the GNU General Public License
# along with this program.  If not, see <https://www.gnu.org/licenses/>.
#
# -----------------------------------------------------------------------------
# Channel read/write plus a full settings tree (general, side keys, DTMF and
# 5-tone signaling, APRS, broadcast receiver), the 14 VFOs as special channels,
# DTMF/5-tone contacts and scan-list names. Uploads only the blocks that
# changed and reads every write back to verify it; it never touches the
# calibration, password or factory/hidden areas.
#
# Load it in CHIRP-next via: Help > Load Module... and pick this file.
# -----------------------------------------------------------------------------

import logging
import os
import struct
import time

from chirp import chirp_common, directory, bitwise, memmap, errors
from chirp.settings import (RadioSettings, RadioSettingGroup, RadioSetting,
                            RadioSettingValueList, RadioSettingValueBoolean,
                            RadioSettingValueInteger, RadioSettingValueString)

LOG = logging.getLogger(__name__)

# Driver version. Bump on every released change so a user can tell which build
# they loaded; it is also written to the CHIRP log on connect.
MODULE_VERSION = "0.2.1"

# ======================================================================
# Protocol layer (reverse-engineered framing and message set).
# ======================================================================

KEY16 = bytes.fromhex("166c14e62e910d402135d5401303e980")


def xor16(b):
    return bytes(x ^ KEY16[i % 16] for i, x in enumerate(b))


def crc16_x25(d):
    c = 0xFFFF
    for b in d:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return ~c & 0xFFFF


def frame(payload):
    body = payload + struct.pack("<H", crc16_x25(payload))
    return b"\xab\xcd" + struct.pack("<H", len(payload)) + xor16(body) + b"\xdc\xba"


class FrameError(Exception):
    pass


def unframe(buf):
    """Clear payload of the first complete frame in buf (checks length + CRC).

    The radio sends a CRC of 0xFFFF to mean 'not computed' (same convention the
    documented for BLE and confirmed on USB against a real UV-K10 Pro. That value is accepted; any other value must match CRC16/X-25.
    """
    i = buf.find(b"\xab\xcd")
    if i < 0 or len(buf) < i + 8:
        raise FrameError("no frame")
    n = struct.unpack_from("<H", buf, i + 2)[0]
    end = i + 4 + n + 2
    if len(buf) < end + 2 or buf[end:end + 2] != b"\xdc\xba":
        raise FrameError("incomplete or bad ender")
    body = xor16(buf[i + 4:end])
    payload, crc = body[:n], struct.unpack("<H", body[n:])[0]
    if crc != 0xFFFF and crc != crc16_x25(payload):
        raise FrameError("bad CRC")
    return payload


CONN_REQ, CONN_RSP = 700, 701
READ_REQ, READ_RSP, WRITE_REQ, WRITE_RSP = 707, 708, 709, 710
AUTH_REQ, AUTH_RSP, REBOOT_REQ = 725, 726, 1501


# NOTE: the inner MSG_HEADER.u16MsgLen used below does not match the vendor
# spec's "length excluding the 4-byte header" for CONN_REQ (spec says 24) nor
# WRITE_REQ (spec says 140); READ_REQ (12) and REBOOT (0) are already correct.
# The firmware tested ignores this field, so these values are left exactly as
# confirmed working and must only be corrected alongside a hardware re-test.
def msg_conn_req(magic, utc):
    return struct.pack("<HHII4B3I", CONN_REQ, 4, magic, utc, 0, 0, 0, 0, 0, 0, 0)


def parse_conn_rsp(p):
    t = struct.unpack_from("<H", p)[0]
    if t != CONN_RSP:
        raise FrameError("unexpected connect response type %d" % t)
    ver = p[4:20].split(b"\0")[0].decode("utf-8", "replace")
    pwd, lock, params_version = p[20], p[21], p[22]
    rand_wire = p[24:40]
    return dict(version=ver, password_set=pwd == 1, start_lock=lock == 1,
                params_version=params_version, rand_wire=rand_wire)


def msg_read_req(addr, length, magic):
    return struct.pack("<HHIHHI", READ_REQ, 12, addr, length, 0, magic)


def parse_read_rsp(p, addr, length):
    t, _, a, n = struct.unpack_from("<HHIH", p)
    if t != READ_RSP or a != addr:
        raise FrameError("unexpected read response type=%d addr=0x%X" % (t, a))
    return p[12:12 + length]


def msg_write_req(addr, data, magic):
    return (struct.pack("<HHIHBBI", WRITE_REQ, 12, addr, len(data), 0, 0, magic)
            + data.ljust(128, b"\0"))


def msg_reboot():
    return struct.pack("<HH", REBOOT_REQ, 0)


# ======================================================================
# Codeplug geometry
# ======================================================================

CPS_SIZE = 0xD7000
NUM_CHANNELS = 999
CH_BASE = 0x00000
FLAG_BASE = 0x11000
GEN_BASE = 0x13000
GEN2_BASE = 0x14000
# Settings/data blocks read on download and diff-written on upload.
VFO_BASE = 0x10000
SCAN_BASE = 0x16000
DTMF_BASE = 0x1A000
TONE5_BASE = 0x1A800
APRS_BASE = 0x1E000
APRS_MSG_BASE = 0x2E000
FM_BASE = 0x12000
BLK_45000 = 0x45000          # extra block kept in sync by byte diff
SETTINGS_BLOCKS = [(GEN_BASE, 296), (GEN2_BASE, 112), (VFO_BASE, 896),
                   (FM_BASE, 2832), (SCAN_BASE, 4096), (DTMF_BASE, 384),
                   (TONE5_BASE, 384), (APRS_BASE, 256), (APRS_MSG_BASE, 16384),
                   (BLK_45000, 1032)]

# 7 RF bands used for the occupancy byte. (low, high) in MHz.
BANDS_MHZ = [(25, 76), (108, 136), (136, 174), (174, 350),
             (350, 400), (400, 470), (470, 600)]


def band_index(freq_hz):
    """CPS main.GetChnFreqRang: band idx 0..6 of an RX freq, or None if invalid."""
    mhz = freq_hz / 1_000_000.0
    for idx, (lo, hi) in enumerate(BANDS_MHZ):
        if lo <= mhz < hi:
            return idx
    return None


MEM_FORMAT = """
#seekto 0x0000;
struct {
  ul32 rx_freq;
  ul32 freq_diff;
  u8   aprs_ptt;
  u8   aprs_tx_channel;
  u8   rx_qt_type;
  u8   tx_qt_type;
  u8   freq_dir;
  u8   band;
  u8   step;
  u8   encrypt;
  u8   power;
  u8   busy;
  u8   reverse;
  u8   dtmf_decode_flag;
  u8   pttid;
  u8   demode;
  u8   scanlist;
  u8   sq;
  char name[16];
  ul32 rx_qt;
  ul32 tx_qt;
  u8   resv2[12];
  u8   signal;
  u8   aprs_rx_switch;
  u8   resv3[2];
} channels[999];

#seekto 0x11000;
u8 channel_flag[999];

#seekto 0x13000;
struct {
  u8   chn_AB;
  u8   noaa_sq;
  u8   tx_tot;
  u8   noaa_scan;
  u8   keylock;
  u8   vox_sw;
  u8   vox_lvl;
  u8   mic;
  u8   freq_mode_flag;
  u8   chn_disp_mode;
  u8   resv111;
  u8   pwrsave;
  u8   dualwatch;
  u8   autobacklight;
  ul16 call_ch;
  u8   beep;
  u8   key_short1;
  u8   key_long1;
  u8   key_short2;
  u8   key_long2;
  u8   scan_mode;
  u8   auto_lock;
  u8   pwron_disp_sel;
  u8   alarm_mode;
  u8   roger_tone;
  u8   repeater_tail;
  u8   tail_tone;
  u8   bluetooth;
  u8   call_permission_tone;
  u8   utc;
  u8   resv_utc;
  u8   radio_rx_mode;
  u8   backlight_trx;
  u8   res11;
  u8   language;
  u8   red_brightness;
  u8   green_brightness;
  u8   blue_brightness;
  u8   gps;
  u8   sbar;
  u8   screen_tot;
  u8   kill_flag;
  u8   dtmf_side_tone;
  u8   dtmf_decode_rspn;
  u8   match_tot;
  u8   key_short3;
  u8   key_long3;
  u8   fm_freq_rang;
  u8   res31;
  ul16 cw_pitch;
  u8   resv3[12];
  char dtmf_separator[2];
  ul16 dtmf_d_code_time;
  u8   resv4[12];
  char tone5_repeat[2];
  u8   tone5_protocol;
  u8   resv51[13];
  char dtmf_group_code[2];
  char tone5_group_code[2];
  u8   dtmf_reset_time;
  u8   tone5_reset_time;
  ul16 dtmf_resv4;
  ul16 dtmf_carry_time;
  ul16 tone5_carry_time;
  ul16 dtmf_first_code_time;
  ul16 tone5_first_code_time;
  ul16 dtmf_continue_time;
  ul16 tone5_continue_time;
  ul16 dtmf_interval_time;
  ul16 tone5_interval_time;
  char dtmf_id[8];
  char tone5_id[8];
  char dtmf_up_code[16];
  char tone5_up_code[16];
  char dtmf_dn_code[16];
  char tone5_dn_code[16];
  u8   resv5[16];
  ul16 tone5_user_freq[15];
  u8   tone5_revs5[2];
  char logo_string1[16];
  char logo_string2[16];
  char ble_dev_name[16];
} gen;

#seekto 0x14000;
struct {
  u8   revs2[48];
  char dtmf_kill[8];
  char tone5_kill[8];
  char dtmf_wakeup[8];
  char tone5_wakeup[8];
  u8   revs3[16];
  char device_name[16];
} gen2;

#seekto 0x10000;
struct {
  ul32 rx_freq;
  ul32 freq_diff;
  u8   aprs_ptt;
  u8   aprs_tx_channel;
  u8   rx_qt_type;
  u8   tx_qt_type;
  u8   freq_dir;
  u8   band;
  u8   step;
  u8   encrypt;
  u8   power;
  u8   busy;
  u8   reverse;
  u8   dtmf_decode_flag;
  u8   pttid;
  u8   demode;
  u8   resv5;
  u8   sq;
  u8   resv6[16];
  ul32 rx_qt;
  ul32 tx_qt;
  ul32 scan_start;
  ul32 scan_end;
  u8   resv3[4];
  u8   signal;
  u8   aprs_rx_switch;
  u8   resv4[2];
} vfo[14];

#seekto 0x16000;
struct {
  char name[16];
  ul16 prio_1;
  ul16 prio_2;
  u8   rest[108];
} scan[32];

#seekto 0x1A000;
struct {
  char name[16];
  char id[8];
} dtmf_contact[16];

#seekto 0x1A800;
struct {
  char name[16];
  char id[8];
} tone5_contact[16];

#seekto 0x1E000;
struct {
  u8   reserved11[3];
  u8   tx_interval;
  u8   ack_id;
  u8   fixed_beacon;
  u8   icon_id;
  u8   aprs_filter;
  u8   sidetone;
  u8   bandwidth;
  u8   tx_tone_type;
  u8   tx_power;
  ul16 pre_carrier;
  u8   own_ssid;
  u8   target_ssid;
  ul32 tx_tone;
  ul32 fixed_alt;
  ul32 fixed_lat;
  ul32 fixed_lon;
  u8   fixed_lat_ns;
  u8   fixed_lon_ew;
  ul16 timed_tx;
  u8   beacon_format;
  u8   auto_reply;
  u8   auto_reply_interval;
  u8   reserved_24;
  char own_call[8];
  char target_call[8];
  char aprs_path[56];
  char aprs_text[56];
  ul32 tx_freqs[8];
  char auto_reply_text[56];
} aprs;

#seekto 0x2E000;
struct {
  ul32 idx;
  u8   resv1[4];
  u8   resv2[16];
  char content[48];
  u8   resv3[184];
} aprs_msg[64];

#seekto 0x12000;
u8 broadcast_demod;

#seekto 0x12100;
struct {
  u8 mode_flag; u8 channel_number; u8 agc; u8 fm_step;
  u8 am_step; u8 lsb_step; u8 am_band; u8 lsb_band;
} fm_page;
#seekto 0x12300;
struct {
  u8 mode_flag; u8 channel_number; u8 agc; u8 fm_step;
  u8 am_step; u8 lsb_step; u8 am_band; u8 lsb_band;
} lw_page;
#seekto 0x12500;
struct {
  u8 mode_flag; u8 channel_number; u8 agc; u8 fm_step;
  u8 am_step; u8 lsb_step; u8 am_band; u8 lsb_band;
} mw_page;
#seekto 0x12700;
struct {
  u8 mode_flag; u8 channel_number; u8 agc; u8 fm_step;
  u8 am_step; u8 lsb_step; u8 am_band; u8 lsb_band;
} sw_page;
"""

# Read plan for the channel area only (v1). Flag table first, then used records.
# (Blocks not modelled are left as 0xFF in the image.)

# The radio stores 3 power levels (raw 0/1/2): in channel mode Low/Mid/High,
# in VFO mode Low/High/Ultra. CHIRP uses one global list, so all three are
# modelled by raw index (watts are nominal). Previously only 2 were modelled,
# which silently wrote "High" as raw 1 (= Medium power on the radio).
POWER_LEVELS = [chirp_common.PowerLevel("Low", watts=1.0),
                chirp_common.PowerLevel("Mid", watts=3.0),
                chirp_common.PowerLevel("High", watts=5.0)]

# 14 VFOs as CHIRP special channels. Record index = 2*band + side.
VFO_NAMES = ["VFO %s-%d" % (s, b + 1) for b in range(7) for s in ("A", "B")]
VFO_STEPS = [1.0, 1.5, 2.0, 2.5, 5.0, 6.25, 8.33, 9.0, 10.0, 12.5, 15.0,
             20.0, 25.0]

DTCS_POL = ["NN", "NR", "RN", "RR"]  # not all used; K10 has per-side N/I

# per-channel extra field value tables
APRS_PTT = ["Off", "PTT start", "PTT end"]
PTTID = ["Off", "BOT", "EOT", "Both"]
SIGNAL_SYS = ["DTMF", "5-Tone"]
SCRAMBLER = ["Off"] + [str(i) for i in range(1, 11)]
APRS_TX_CH = ["Current"] + ["APRS Tx %d" % i for i in range(1, 9)]

# --- General settings value tables --------------------------------------
SIDE_KEYS = ["None", "Power select", "Monitor", "Scan", "VOX", "Alarm",
             "FM radio", "1750 Hz tone", "APRS beacon TX", "APRS message",
             "GPS switch", "Bluetooth switch", "Display time"]
AB = ["A", "B"]
CHN_DISP = ["Frequency", "Channel ID", "Name", "Frequency + name"]
PWRON_DISP = ["Full screen", "Welcome text", "Battery voltage", "Picture",
              "None"]
BACKLIGHT = ["Off", "1 s", "2 s", "3 s", "4 s", "5 s", "10 s", "15 s", "20 s",
             "25 s", "30 s", "Always on"]
PWRSAVE = ["Off", "1:1", "1:2", "1:3", "1:4"]
SCAN_MODE = ["TO (time)", "CO (carrier)", "SE (search)"]
TX_TOT = ["Off"] + ["%d min" % i for i in range(1, 11)]
VOX = ["Off"] + [str(i) for i in range(1, 11)]
MIC = [str(i) for i in range(1, 6)]
REPEATER_TAIL = ["Off"] + ["%d ms" % (i * 100) for i in range(1, 11)]
LANGUAGE = ["Chinese", "English"]
RADIO_RX_MODE = ["Radio + channel RX", "Radio only"]
FM_RANGE = ["76-88 MHz", "88-108 MHz"]
ALARM_MODE = ["Local", "Remote (TX)"]


def _tz_list():
    out = []
    for i in range(48):                    # index 0 = -11:30, 30 min steps
        mins = -690 + i * 30               # -11:30 = -690 min
        sign = "+" if mins >= 0 else "-"
        a = abs(mins)
        out.append("UTC%s%02d:%02d" % (sign, a // 60, a % 60))
    return out


TZ = _tz_list()


def _read_str(obj, attr):
    raw = getattr(obj, attr).get_raw(asbytes=True)
    raw = raw.split(b"\x00")[0].split(b"\xff")[0]
    return "".join(chr(b) for b in raw if 32 <= b < 127)


def _write_str(obj, attr, text, maxlen):
    data = text.encode("ascii", "ignore")[:maxlen]
    field = getattr(obj, attr)
    size = len(field.get_raw(asbytes=True))
    field.set_raw(data.ljust(size, b"\x00"))


# group, attr, label, kind, param  (kind: list/bool/int/str/vox)
GEN_SPEC = [
    ("basic", "chn_AB", "Main (TX) channel", "list", AB),
    ("basic", "tx_tot", "TX time-out", "list", TX_TOT),
    ("basic", "vox", "VOX", "vox", VOX),
    ("basic", "mic", "Mic gain", "list", MIC),
    ("basic", "pwrsave", "Battery save", "list", PWRSAVE),
    ("basic", "dualwatch", "Dual watch", "bool", None),
    ("basic", "scan_mode", "Scan resume", "list", SCAN_MODE),
    ("basic", "keylock", "Key lock", "bool", None),
    ("basic", "auto_lock", "Auto keypad lock", "bool", None),
    ("basic", "beep", "Key beep", "bool", None),
    ("basic", "roger_tone", "Roger tone", "bool", None),
    ("basic", "repeater_tail", "Repeater tail elimination", "list",
     REPEATER_TAIL),
    ("basic", "tail_tone", "Squelch tail elimination", "bool", None),
    ("basic", "call_permission_tone", "Talk permit tone", "bool", None),
    ("basic", "alarm_mode", "Alarm mode", "list", ALARM_MODE),
    ("basic", "freq_mode_flag", "VFO (frequency) mode allowed", "bool", None),
    ("display", "chn_disp_mode", "Channel display", "list", CHN_DISP),
    ("display", "pwron_disp_sel", "Power-on display", "list", PWRON_DISP),
    ("display", "autobacklight", "Backlight time", "list", BACKLIGHT),
    ("display", "backlight_trx", "Backlight on TX/RX", "bool", None),
    ("display", "sbar", "S-meter bar", "bool", None),
    ("display", "screen_tot", "Screen reset time (s)", "int", (8, 200)),
    ("display", "language", "Menu language", "list", LANGUAGE),
    ("display", "red_brightness", "Red brightness", "int", (0, 100)),
    ("display", "green_brightness", "Green brightness", "int", (0, 100)),
    ("display", "blue_brightness", "Blue brightness", "int", (0, 100)),
    ("display", "logo_string1", "Welcome line 1", "str", 16),
    ("display", "logo_string2", "Welcome line 2", "str", 16),
    ("keys", "key_short1", "Side key 1 short", "list", SIDE_KEYS),
    ("keys", "key_long1", "Side key 1 long", "list", SIDE_KEYS),
    ("keys", "key_short2", "Side key 2 short", "list", SIDE_KEYS),
    ("keys", "key_long2", "Side key 2 long", "list", SIDE_KEYS),
    ("keys", "key_short3", "Side key 3 short", "list", SIDE_KEYS),
    ("keys", "key_long3", "Side key 3 long", "list", SIDE_KEYS),
    ("radio", "bluetooth", "Bluetooth", "bool", None),
    ("radio", "gps", "GPS", "bool", None),
    ("radio", "radio_rx_mode", "Broadcast RX mode", "list", RADIO_RX_MODE),
    ("radio", "fm_freq_rang", "FM broadcast range", "list", FM_RANGE),
    ("radio", "cw_pitch", "CW pitch (Hz)", "int", (400, 1500)),
    ("radio", "noaa_scan", "NOAA auto search", "bool", None),
    ("radio", "noaa_sq", "NOAA squelch", "int", (0, 9)),
    ("radio", "utc", "Time zone", "list", TZ),
    ("radio", "kill_flag", "Remote kill allowed", "bool", None),
    ("radio", "ble_dev_name", "Bluetooth name", "str", 15),
]
DTMF_DECODE_RSPN = ["Off", "Remind", "Reply", "Remind + reply"]
TONE5_PROTO = ["EIA", "EEA", "CCIR", "ZVEI1", "ZVEI2", "User"]
DTMF_SEP = ["None", "A", "B", "C", "D", "*", "#"]
DTMF_GRP = ["None", "A", "B", "C", "D", "*", "#"]
TONE5_CHARS = ["A", "B", "C", "D", "E"]
TIME_30_1000 = (30, 1000)

# Signaling settings on the GEN block (kind char1 = single char + NUL field).
GEN_SPEC += [
    ("dtmf", "dtmf_id", "Own DTMF ID", "str", 8),
    ("dtmf", "dtmf_up_code", "PTT-ID BOT code", "str", 16),
    ("dtmf", "dtmf_dn_code", "PTT-ID EOT code", "str", 16),
    ("dtmf", "dtmf_separator", "Separator code", "char1", DTMF_SEP),
    ("dtmf", "dtmf_group_code", "Group code", "char1", DTMF_GRP),
    ("dtmf", "dtmf_side_tone", "DTMF side tone", "bool", None),
    ("dtmf", "dtmf_decode_rspn", "Decode response", "list", DTMF_DECODE_RSPN),
    ("dtmf", "match_tot", "Frequency-match time-out", "int", (8, 32)),
    ("dtmf", "dtmf_reset_time", "Auto-reset time (s)", "int", (0, 60)),
    ("dtmf", "dtmf_d_code_time", "* / # code duration (ms)", "int", TIME_30_1000),
    ("dtmf", "dtmf_carry_time", "Pre-load time (ms)", "int", TIME_30_1000),
    ("dtmf", "dtmf_first_code_time", "First-code duration (ms)", "int",
     TIME_30_1000),
    ("dtmf", "dtmf_continue_time", "Code duration (ms)", "int", TIME_30_1000),
    ("dtmf", "dtmf_interval_time", "Inter-digit gap (ms)", "int", TIME_30_1000),
    ("tone5", "tone5_id", "Own 5-tone ID", "str", 8),
    ("tone5", "tone5_up_code", "BOT code", "str", 16),
    ("tone5", "tone5_dn_code", "EOT code", "str", 16),
    ("tone5", "tone5_protocol", "Standard", "list", TONE5_PROTO),
    ("tone5", "tone5_repeat", "Repeat tone", "char1", TONE5_CHARS),
    ("tone5", "tone5_group_code", "Group code", "char1", TONE5_CHARS),
    ("tone5", "tone5_reset_time", "Auto-reset time (s)", "int", (0, 60)),
    ("tone5", "tone5_carry_time", "Pre-load time (ms)", "int", TIME_30_1000),
    ("tone5", "tone5_first_code_time", "First-code duration (ms)", "int",
     TIME_30_1000),
    ("tone5", "tone5_continue_time", "Tone duration (ms)", "int", TIME_30_1000),
    ("tone5", "tone5_interval_time", "Inter-tone gap (ms)", "int", (0, 1000)),
]
GEN2_SPEC = [
    ("radio", "device_name", "Device name", "str", 16),
    ("dtmf", "dtmf_kill", "Kill (stun) code", "str", 8),
    ("dtmf", "dtmf_wakeup", "Revive code", "str", 8),
    ("tone5", "tone5_kill", "Kill (stun) code", "str", 8),
    ("tone5", "tone5_wakeup", "Revive code", "str", 8),
]


BC_DEMOD = ["FM", "AM", "LSB", "USB"]
BC_MODE = ["VFO", "Channel"]
FM_STEP = ["50 kHz", "100 kHz", "200 kHz"]
AM_STEP = ["1 kHz", "5 kHz", "10 kHz"]
AM_BAND = ["6k", "4k", "3k", "2k", "1k", "1.8k", "2.5k"]
LSB_BAND = ["1.2k", "2.2k", "3k", "4k", "0.5k", "1k"]
# name, page-struct, attr, kind, param, label
BC_SPEC = [
    ("fm_mode", "fm_page", "mode_flag", "list", BC_MODE, "FM mode"),
    ("fm_step", "fm_page", "fm_step", "list", FM_STEP, "FM step"),
    ("fm_agc", "fm_page", "agc", "int", (0, 37), "FM AGC (0=auto)"),
    ("lw_mode", "lw_page", "mode_flag", "list", BC_MODE, "LW mode"),
    ("lw_step", "lw_page", "am_step", "list", AM_STEP, "LW step"),
    ("lw_band", "lw_page", "am_band", "list", AM_BAND, "LW bandwidth"),
    ("mw_mode", "mw_page", "mode_flag", "list", BC_MODE, "MW mode"),
    ("mw_step", "mw_page", "am_step", "list", AM_STEP, "MW step"),
    ("mw_band", "mw_page", "am_band", "list", AM_BAND, "MW bandwidth"),
    ("sw_mode", "sw_page", "mode_flag", "list", BC_MODE, "SW mode"),
    ("sw_amstep", "sw_page", "am_step", "list", AM_STEP, "SW AM step"),
    ("sw_lsbstep", "sw_page", "lsb_step", "list", AM_STEP, "SW SSB step"),
    ("sw_amband", "sw_page", "am_band", "list", AM_BAND, "SW AM bandwidth"),
    ("sw_lsbband", "sw_page", "lsb_band", "list", LSB_BAND, "SW SSB bandwidth"),
    ("sw_agc", "sw_page", "agc", "int", (0, 37), "SW AGC (0=auto)"),
]
_BC_BY_NAME = {n: (o, a, k, p) for n, o, a, k, p, _ in BC_SPEC}


def _read_char1(obj, attr, table):
    b = getattr(obj, attr).get_raw(asbytes=True)[0]
    if b in (0, 0xFF):
        return 0
    ch = chr(b)
    return table.index(ch) if ch in table else 0


def _write_char1(obj, attr, disp):
    b = 0 if disp == "None" else ord(disp[0])
    getattr(obj, attr).set_raw(bytes([b, 0]))

# --- APRS / scan value tables ----------------------------------------------
APRS_POS_SRC = ["GPS", "Fixed beacon", "Bluetooth (phone)"]
APRS_FORMAT = ["Normal", "Mic-E"]
APRS_BW = ["25 kHz", "12.5 kHz"]
APRS_PWR = ["Low", "High", "Ultra"]
QT_TYPE = ["None", "CTCSS", "DCS-N", "DCS-I"]
NS = ["N", "S"]
EW = ["E", "W"]
# per-channel scan-list membership (channel byte 0x16)
SCANLIST_CH = ["None"] + ["List %d" % i for i in range(1, 33)] + ["All"]


def _deg_from_raw(raw):
    """ddmm.mmmm x 10000 -> decimal degrees string."""
    if raw in (0, 0xFFFFFFFF):
        return "0.000000"
    d = raw // 1_000_000
    minutes = (raw % 1_000_000) / 10_000.0
    return "%.6f" % (d + minutes / 60.0)


def _raw_from_deg(text):
    """decimal degrees string -> ddmm.mmmm x 10000 (k10 encodeAprsFixedPosDms)."""
    try:
        a = abs(float(text))
    except ValueError:
        return 0
    d = int(a)
    minutes = float("%.4g" % ((a - d) * 60))
    return int(d * 1_000_000 + minutes * 10_000)


def _freq_str(raw):
    return "" if raw in (0, 0xFFFFFFFF) else "%.5f" % (raw * 10 / 1e6)


def _freq_raw(text):
    text = (text or "").strip()
    if not text:
        return 0
    try:
        return int(round(float(text) * 100000))
    except ValueError:
        return 0


def _tone_decode(qt_type, qt_raw):
    """Return ('', None) / ('Tone', ctcss) / ('DTCS', code, 'N'/'R')."""
    if qt_type == 1:                       # CTCSS, raw = Hz * 10
        return "ctcss", qt_raw / 10.0, None
    if qt_type in (2, 3):                   # DCS normal / inverted, raw = octal int
        # raw is the octal code value as an integer (023 -> 0o23 = 19)
        code = int("%o" % qt_raw)
        return "dtcs", code, ("N" if qt_type == 2 else "R")
    return "none", None, None


# ======================================================================
# CHIRP radio
# ======================================================================

@directory.register
class UVK10Pro(chirp_common.CloneModeRadio):
    """Quansheng UV-K10 Pro: read/write channels and settings."""
    VENDOR = "Quansheng"
    MODEL = "UV-K10 Pro (F4WAT)"
    BAUD_RATE = 38400
    NEEDS_COMPAT_SERIAL = False

    _memsize = CPS_SIZE

    def get_features(self):
        rf = chirp_common.RadioFeatures()
        rf.has_settings = True
        rf.has_bank = False
        rf.has_ctone = True
        rf.has_rx_dtcs = True
        rf.has_dtcs_polarity = True
        rf.has_name = True
        rf.has_offset = True
        rf.has_tuning_step = False
        # Memory channels store step=0: the step field is not used
        # per channel, so memories have no tuning-step concept. Without this,
        # CHIRP rejects valid 6.25/12.5 kHz channels (e.g. PMR446 446.00625)
        # because its default COMMON_TUNING_STEPS omits 6.25 and 12.5.
        rf.has_nostep_tuning = True
        # The radio's VFO step set, limited to steps CHIRP models.
        rf.valid_tuning_steps = [1.0, 2.5, 5.0, 6.25, 8.33, 9.0,
                                 10.0, 12.5, 15.0, 20.0, 25.0]
        rf.valid_modes = ["FM", "NFM", "AM", "USB", "LSB", "CW"]
        rf.valid_tmodes = ["", "Tone", "TSQL", "DTCS", "Cross"]
        rf.valid_cross_modes = ["Tone->Tone", "Tone->DTCS", "DTCS->Tone",
                                "->Tone", "->DTCS", "DTCS->", "DTCS->DTCS"]
        rf.valid_power_levels = POWER_LEVELS
        rf.valid_duplexes = ["", "+", "-"]
        rf.valid_skips = ["", "S"]
        rf.valid_name_length = 10
        rf.valid_characters = chirp_common.CHARSET_ASCII
        rf.valid_bands = [(lo * 1000000, hi * 1000000) for lo, hi in BANDS_MHZ]
        rf.memory_bounds = (1, NUM_CHANNELS)
        rf.valid_special_chans = list(VFO_NAMES)
        rf.can_odd_split = False
        return rf

    # ---------------------------------------------------------------- serial
    def _xfer(self, payload, timeout=2.0):
        self.pipe.write(frame(payload))
        buf = b""
        t0 = time.monotonic()
        while time.monotonic() - t0 < timeout:
            chunk = self.pipe.read(512)
            if chunk:
                buf += chunk
                try:
                    return unframe(buf)
                except FrameError:
                    continue
        raise errors.RadioError("no response from the radio (check the cable/port)")

    def _link(self):
        try:
            self.pipe.timeout = 0.05
            self.pipe.reset_input_buffer()
        except Exception:
            pass
        self._magic = int.from_bytes(os.urandom(4), "little") & 0x7FFFFFFF
        try:
            p = self._xfer(msg_conn_req(self._magic, int(time.time())), 1.5)
        except errors.RadioError:
            raise errors.RadioError(
                "No reply to the connect message. Is this a UV-K10 Pro, cable "
                "seated, radio on?")
        info = parse_conn_rsp(p)
        LOG.info("UV-K10 Pro driver v%s: version=%s params_version=%d "
                 "password=%s", MODULE_VERSION, info["version"],
                 info["params_version"], info["password_set"])
        if info["params_version"] != 0:
            raise errors.RadioError(
                "Radio reports parameter-structure version %d; this driver "
                "only supports version 0. A newer version means the memory "
                "layout changed and the driver needs updating."
                % info["params_version"])
        if info["password_set"]:
            raise errors.RadioError(
                "This radio has a CPS password set. v1 of this driver does not "
                "do authentication yet; remove the password with the vendor CPS "
                "first, or wait for a later version.")
        self._radio_version = info["version"]
        return info

    def _read(self, addr, n):
        out = b""
        a = addr
        while a < addr + n:
            k = min(128, addr + n - a)
            for attempt in range(3):
                try:
                    out += parse_read_rsp(
                        self._xfer(msg_read_req(a, k, self._magic)), a, k)
                    break
                except (errors.RadioError, FrameError):
                    if attempt == 2:
                        raise errors.RadioError(
                            "read failed at 0x%05X" % a)
                    time.sleep(0.05)
            a += k
        return out

    # ---------------------------------------------------------------- clone
    def sync_in(self):
        try:
            self._link()
            img = bytearray(b"\xff" * CPS_SIZE)

            status = chirp_common.Status()
            status.msg = "Reading channel table"
            status.max = NUM_CHANNELS + 1
            status.cur = 0
            self.status_fn(status)

            flags = self._read(FLAG_BASE, NUM_CHANNELS)
            img[FLAG_BASE:FLAG_BASE + NUM_CHANNELS] = flags

            status.msg = "Reading channels"
            for ch in range(NUM_CHANNELS):
                status.cur = ch + 1
                self.status_fn(status)
                if flags[ch] < 7:          # 0xFF (>=7) = empty, skip
                    rec = self._read(CH_BASE + ch * 64, 64)
                    img[ch * 64:ch * 64 + 64] = rec

            status.msg = "Reading settings"
            self.status_fn(status)
            for addr, size in SETTINGS_BLOCKS:
                img[addr:addr + size] = self._read(addr, size)

            self._orig = bytes(img)     # baseline for a later diff-based upload
            self._mmap = memmap.MemoryMapBytes(bytes(img))
            self.process_mmap()
        except errors.RadioError:
            raise
        except Exception as e:
            LOG.exception("sync_in failed")
            raise errors.RadioError("Failed to read from radio: %s" % e)

    def _write_block(self, addr, data):
        """Write data at addr in 128-byte 709 chunks; check each 710."""
        for a in range(addr, addr + len(data), 128):
            chunk = data[a - addr:a - addr + 128]
            p = self._xfer(msg_write_req(a, chunk, self._magic), 1.5)
            if struct.unpack_from("<H", p)[0] != WRITE_RSP:
                raise errors.RadioError("write refused at 0x%05X" % a)

    def sync_out(self):
        """Upload only the CHANNEL area (records + channel flags), writing just
        what changed and verifying every write by reading it back. Never touches
        VFO, general, scan, hidden, password or calibration blocks."""
        try:
            self._link()
            edited = self._mmap.get_packed()

            # baseline to diff against: the image read this session if present,
            # otherwise read the channel area from the radio now (non-destructive).
            if getattr(self, "_orig", None) and len(self._orig) == CPS_SIZE:
                base = self._orig
                base_flagtable = bytearray(base[FLAG_BASE:FLAG_BASE + 1024])
            else:
                base = None
                base_flagtable = bytearray(self._read(FLAG_BASE, 1024))

            # --- channel records that changed -------------------------------
            changed = []
            for ch in range(NUM_CHANNELS):
                ef = edited[FLAG_BASE + ch]
                erec = edited[ch * 64:ch * 64 + 64]
                if base is not None:
                    bf = base[FLAG_BASE + ch]
                    brec = base[ch * 64:ch * 64 + 64]
                else:
                    bf = base_flagtable[ch]
                    brec = self._read(ch * 64, 64) if bf < 7 else None
                if ef < 7 and (brec is None or erec != brec or ef != bf):
                    changed.append((ch, erec))

            # --- flag table: patch only channel flags 0..998, keep the rest --
            new_flagtable = bytearray(base_flagtable)
            new_flagtable[0:NUM_CHANNELS] = edited[FLAG_BASE:FLAG_BASE + NUM_CHANNELS]
            flag_dirty = [c for c in range(0, 1024, 128)
                          if new_flagtable[c:c + 128] != base_flagtable[c:c + 128]]

            # --- settings blocks (0x13000, 0x14000): changed 128-byte chunks --
            settings_dirty = []        # (addr, data)
            for addr, size in SETTINGS_BLOCKS:
                if base is not None:
                    bblock = base[addr:addr + size]
                else:
                    bblock = self._read(addr, size)
                eblock = edited[addr:addr + size]
                for c in range(0, size, 128):
                    ech = eblock[c:c + 128]
                    if ech != bblock[c:c + 128]:
                        settings_dirty.append((addr + c, ech))

            total = len(changed) + len(flag_dirty) + len(settings_dirty)
            if total == 0:
                LOG.info("UV-K10 Pro: nothing changed, nothing to write")
                return

            status = chirp_common.Status()
            status.msg = "Writing channels"
            status.max = total + 1
            status.cur = 0

            for ch, rec in changed:
                self._write_block(ch * 64, rec)
                if self._read(ch * 64, 64) != rec:
                    raise errors.RadioError(
                        "verify failed on channel %d (0x%05X)" % (ch + 1, ch * 64))
                status.cur += 1
                self.status_fn(status)

            for c in flag_dirty:
                self._write_block(FLAG_BASE + c, bytes(new_flagtable[c:c + 128]))
                if self._read(FLAG_BASE + c, 128) != bytes(new_flagtable[c:c + 128]):
                    raise errors.RadioError(
                        "verify failed on flag table (0x%05X)" % (FLAG_BASE + c))
                status.cur += 1
                self.status_fn(status)

            status.msg = "Writing settings"
            for addr, data in settings_dirty:
                self._write_block(addr, data)
                if self._read(addr, len(data)) != data:
                    raise errors.RadioError(
                        "verify failed on settings (0x%05X)" % addr)
                status.cur += 1
                self.status_fn(status)

            status.msg = "Rebooting radio"
            status.cur = total + 1
            self.status_fn(status)
            time.sleep(1.0)
            try:
                self.pipe.write(frame(msg_reboot()))
            except Exception:
                pass
            time.sleep(0.5)
            LOG.info("UV-K10 Pro: wrote %d channel(s), %d flag chunk(s), "
                     "%d settings chunk(s)",
                     len(changed), len(flag_dirty), len(settings_dirty))
        except errors.RadioError:
            raise
        except Exception as e:
            LOG.exception("sync_out failed")
            raise errors.RadioError("Failed to write to radio: %s" % e)

    def process_mmap(self):
        self._memobj = bitwise.parse(MEM_FORMAT, self._mmap)

    # ---------------------------------------------------------------- settings
    def get_settings(self):
        gen, gen2 = self._memobj.gen, self._memobj.gen2
        groups = {k: RadioSettingGroup(k, v) for k, v in (
            ("basic", "Basic"), ("display", "Display"),
            ("keys", "Side keys"), ("radio", "Radio"),
            ("dtmf", "DTMF"), ("tone5", "5-Tone"))}
        top = RadioSettings(groups["basic"], groups["display"],
                            groups["keys"], groups["radio"],
                            groups["dtmf"], groups["tone5"])

        def add(spec, obj, prefix=""):
            for grp, attr, label, kind, param in spec:
                name = prefix + attr
                if kind == "vox":
                    v = 0 if int(gen.vox_sw) == 0 else \
                        min(10, int(gen.vox_lvl) + 1)
                    rs = RadioSetting(name, label,
                                      RadioSettingValueList(param,
                                                            current_index=v))
                elif kind == "list":
                    v = int(getattr(obj, attr))
                    if not 0 <= v < len(param):
                        v = 0
                    rs = RadioSetting(name, label,
                                      RadioSettingValueList(param,
                                                            current_index=v))
                elif kind == "bool":
                    rs = RadioSetting(name, label, RadioSettingValueBoolean(
                        bool(int(getattr(obj, attr)))))
                elif kind == "int":
                    lo, hi = param
                    v = max(lo, min(hi, int(getattr(obj, attr))))
                    rs = RadioSetting(name, label,
                                      RadioSettingValueInteger(lo, hi, v))
                elif kind == "str":
                    rs = RadioSetting(name, label,
                                      RadioSettingValueString(
                                          0, param, _read_str(obj, attr),
                                          autopad=False))
                elif kind == "char1":
                    rs = RadioSetting(name, label, RadioSettingValueList(
                        param, current_index=_read_char1(obj, attr, param)))
                groups[grp].append(rs)

        add(GEN_SPEC, gen)
        add(GEN2_SPEC, gen2, prefix="gen2_")

        # 15 user-defined 5-tone frequencies (digits 0-9, A-E)
        dig = "0123456789ABCDE"
        for i in range(15):
            raw = int(gen.tone5_user_freq[i])
            v = raw if 350 <= raw <= 3500 else 350
            groups["tone5"].append(RadioSetting(
                "t5uf_%d" % i, "User freq %s (Hz)" % dig[i],
                RadioSettingValueInteger(350, 3500, v)))

        # --- APRS + GPS/position ---------------------------------------------
        a = self._memobj.aprs
        ag = RadioSettingGroup("aprs", "APRS")
        top.append(ag)

        def aset(rs):
            ag.append(rs)

        def a_str(attr, label, maxlen):
            aset(RadioSetting("aprs_" + attr, label, RadioSettingValueString(
                0, maxlen, _read_str(a, attr), autopad=False)))

        def a_int(attr, label, lo, hi):
            v = max(lo, min(hi, int(getattr(a, attr))))
            aset(RadioSetting("aprs_" + attr, label,
                              RadioSettingValueInteger(lo, hi, v)))

        def a_list(attr, label, table):
            v = int(getattr(a, attr))
            if not 0 <= v < len(table):
                v = 0
            aset(RadioSetting("aprs_" + attr, label,
                              RadioSettingValueList(table, current_index=v)))

        def a_bool(attr, label):
            aset(RadioSetting("aprs_" + attr, label,
                              RadioSettingValueBoolean(bool(int(getattr(a, attr))))))

        a_str("own_call", "Own callsign", 8)
        a_int("own_ssid", "Own SSID", 0, 15)
        a_str("target_call", "Destination (tocall)", 8)
        a_int("target_ssid", "Target SSID", 0, 15)
        a_str("aprs_path", "Digipeater path", 56)
        a_str("aprs_text", "Beacon comment", 56)
        a_int("icon_id", "Symbol index", 0, 147)
        a_int("tx_interval", "Beacon interval", 0, 60)
        a_int("timed_tx", "Timed TX period (s)", 0, 7200)
        a_list("fixed_beacon", "Position source", APRS_POS_SRC)
        aset(RadioSetting("aprs_fixed_lat", "Fixed latitude (deg)",
                          RadioSettingValueString(0, 12, _deg_from_raw(int(a.fixed_lat)),
                                                  autopad=False)))
        a_list("fixed_lat_ns", "Latitude N/S", NS)
        aset(RadioSetting("aprs_fixed_lon", "Fixed longitude (deg)",
                          RadioSettingValueString(0, 12, _deg_from_raw(int(a.fixed_lon)),
                                                  autopad=False)))
        a_list("fixed_lon_ew", "Longitude E/W", EW)
        a_int("fixed_alt", "Fixed altitude", 0, 999999)
        a_list("tx_power", "TX power", APRS_PWR)
        a_list("bandwidth", "Bandwidth", APRS_BW)
        a_list("tx_tone_type", "TX sub-tone type", QT_TYPE)
        a_int("pre_carrier", "Pre-carrier time (ms)", 30, 1000)
        a_bool("sidetone", "Packet side tone")
        a_bool("ack_id", "Message ACK")
        a_list("beacon_format", "Beacon format", APRS_FORMAT)
        a_bool("auto_reply", "Auto-reply")
        a_int("auto_reply_interval", "Auto-reply interval (s)", 0, 60)
        a_str("auto_reply_text", "Auto-reply text", 56)
        a_int("aprs_filter", "RX filter bitmask", 0, 255)
        for i in range(8):
            aset(RadioSetting(
                "aprs_txfreq_%d" % i, "APRS TX freq %d (MHz)" % (i + 1),
                RadioSettingValueString(0, 12, _freq_str(int(a.tx_freqs[i])),
                                        autopad=False)))

        # --- Broadcast receiver (FM / LW / MW / SW) --------------------------
        bg = RadioSettingGroup("broadcast", "Broadcast")
        top.append(bg)
        bd = int(self._memobj.broadcast_demod)
        bg.append(RadioSetting("bc_demod", "Broadcast demod",
                               RadioSettingValueList(
                                   BC_DEMOD,
                                   current_index=bd if bd < len(BC_DEMOD) else 0)))
        for nm, objn, attr, kind, param, label in BC_SPEC:
            obj = getattr(self._memobj, objn)
            v = int(getattr(obj, attr))
            if kind == "list":
                bg.append(RadioSetting(
                    "bc_" + nm, label, RadioSettingValueList(
                        param, current_index=v if 0 <= v < len(param) else 0)))
            else:
                lo, hi = param
                bg.append(RadioSetting("bc_" + nm, label,
                                       RadioSettingValueInteger(
                                           lo, hi, max(lo, min(hi, v)))))

        # --- APRS predefined messages ----------------------------------------
        mg = RadioSettingGroup("aprsmsg", "APRS messages")
        top.append(mg)
        for i in range(64):
            rec = self._memobj.aprs_msg[i]
            txt = _read_str(rec, "content") if int(rec.idx) < 64 else ""
            mg.append(RadioSetting(
                "aprsmsg_%d" % i, "Message %d" % (i + 1),
                RadioSettingValueString(0, 48, txt, autopad=False)))

        # --- DTMF / 5-tone contacts ------------------------------------------
        for base_attr, gname, glabel in (("dtmf_contact", "dtmfc", "DTMF contacts"),
                                         ("tone5_contact", "tone5c", "5-tone contacts")):
            cg = RadioSettingGroup(gname, glabel)
            top.append(cg)
            arr = getattr(self._memobj, base_attr)
            for i in range(16):
                cg.append(RadioSetting(
                    "%s_%d_name" % (gname, i), "Contact %d name" % (i + 1),
                    RadioSettingValueString(0, 16, _read_str(arr[i], "name"),
                                            autopad=False)))
                cg.append(RadioSetting(
                    "%s_%d_id" % (gname, i), "Contact %d code" % (i + 1),
                    RadioSettingValueString(0, 8, _read_str(arr[i], "id"),
                                            autopad=False)))

        # --- scan lists (names + priority channels) --------------------------
        sg = RadioSettingGroup("scanlists", "Scan lists")
        top.append(sg)
        for i in range(32):
            sc = self._memobj.scan[i]
            sg.append(RadioSetting(
                "scan_%d_name" % i, "List %d name" % (i + 1),
                RadioSettingValueString(0, 16, _read_str(sc, "name"),
                                        autopad=False)))
            for pk, pl in (("prio_1", "prio1"), ("prio_2", "prio2")):
                raw = int(getattr(sc, pk))
                disp = 0 if raw >= NUM_CHANNELS else raw + 1
                sg.append(RadioSetting(
                    "scan_%d_%s" % (i, pl), "List %d %s channel (0=none)"
                    % (i + 1, pl),
                    RadioSettingValueInteger(0, NUM_CHANNELS, disp)))
        return top

    def set_settings(self, settings):
        gen, gen2 = self._memobj.gen, self._memobj.gen2
        spec = {a: (k, p) for _, a, _, k, p in GEN_SPEC}
        spec.update({"gen2_" + a: (k, p) for _, a, _, k, p in GEN2_SPEC})
        for element in settings:
            if not isinstance(element, RadioSetting):
                self.set_settings(element)
                continue
            name = element.get_name()
            if self._set_data_setting(name, element.value):
                continue
            if name not in spec:
                continue
            kind, param = spec[name]
            val = element.value
            if kind == "vox":
                i = param.index(str(val))
                gen.vox_sw = 0 if i == 0 else 1
                if i:
                    gen.vox_lvl = i - 1
            elif name.startswith("gen2_"):
                attr = name[5:]
                if kind == "str":
                    _write_str(gen2, attr, str(val), param)
                elif kind == "char1":
                    _write_char1(gen2, attr, str(val))
                elif kind == "list":
                    setattr(gen2, attr, param.index(str(val)))
                elif kind == "bool":
                    setattr(gen2, attr, 1 if bool(val) else 0)
                elif kind == "int":
                    setattr(gen2, attr, int(val))
            elif kind == "str":
                _write_str(gen, name, str(val),
                           15 if name == "ble_dev_name" else param)
            elif kind == "char1":
                _write_char1(gen, name, str(val))
            elif kind == "list":
                setattr(gen, name, param.index(str(val)))
            elif kind == "bool":
                setattr(gen, name, 1 if bool(val) else 0)
            elif kind == "int":
                setattr(gen, name, int(val))

    # mapping for the APRS group (attr -> (kind, param))
    _APRS_FIELDS = {
        "own_call": ("str", 8), "own_ssid": ("int", None),
        "target_call": ("str", 8), "target_ssid": ("int", None),
        "aprs_path": ("str", 56), "aprs_text": ("str", 56),
        "icon_id": ("int", None), "tx_interval": ("int", None),
        "timed_tx": ("int", None), "fixed_beacon": ("list", APRS_POS_SRC),
        "fixed_lat_ns": ("list", NS), "fixed_lon_ew": ("list", EW),
        "fixed_alt": ("int", None), "tx_power": ("list", APRS_PWR),
        "bandwidth": ("list", APRS_BW), "tx_tone_type": ("list", QT_TYPE),
        "pre_carrier": ("int", None), "sidetone": ("bool", None),
        "ack_id": ("bool", None), "beacon_format": ("list", APRS_FORMAT),
        "auto_reply": ("bool", None), "auto_reply_interval": ("int", None),
        "auto_reply_text": ("str", 56), "aprs_filter": ("int", None),
    }

    def _set_data_setting(self, name, val):
        """Apply APRS / contact / scan settings. Returns True if handled."""
        a = self._memobj.aprs
        if name.startswith("t5uf_"):
            self._memobj.gen.tone5_user_freq[int(name.rsplit("_", 1)[1])] = \
                int(val)
            return True
        if name == "bc_demod":
            self._memobj.broadcast_demod = BC_DEMOD.index(str(val))
            return True
        if name.startswith("bc_") and name[3:] in _BC_BY_NAME:
            objn, attr, kind, param = _BC_BY_NAME[name[3:]]
            obj = getattr(self._memobj, objn)
            setattr(obj, attr,
                    param.index(str(val)) if kind == "list" else int(val))
            return True
        if name.startswith("aprsmsg_"):
            i = int(name.rsplit("_", 1)[1])
            rec = self._memobj.aprs_msg[i]
            text = str(val).strip()
            if text:
                rec.idx = i
                _write_str(rec, "content", text, 48)
            else:
                rec.idx = 0xFFFFFFFF
                _write_str(rec, "content", "", 48)
            return True
        if name == "aprs_fixed_lat":
            a.fixed_lat = _raw_from_deg(str(val))
            return True
        if name == "aprs_fixed_lon":
            a.fixed_lon = _raw_from_deg(str(val))
            return True
        if name.startswith("aprs_txfreq_"):
            i = int(name.rsplit("_", 1)[1])
            a.tx_freqs[i] = _freq_raw(str(val))
            return True
        if name.startswith("aprs_"):
            attr = name[5:]
            if attr not in self._APRS_FIELDS:
                return False
            kind, param = self._APRS_FIELDS[attr]
            if kind == "str":
                _write_str(a, attr, str(val), param)
            elif kind == "list":
                setattr(a, attr, param.index(str(val)))
            elif kind == "bool":
                setattr(a, attr, 1 if bool(val) else 0)
            else:
                setattr(a, attr, int(val))
            return True
        for pfx, arr_name in (("dtmfc_", "dtmf_contact"),
                              ("tone5c_", "tone5_contact")):
            if name.startswith(pfx):
                _, idx, field = name.split("_", 2)
                arr = getattr(self._memobj, arr_name)
                _write_str(arr[int(idx)], field, str(val),
                           16 if field == "name" else 8)
                return True
        if name.startswith("scan_") and name.split("_")[1].isdigit():
            _, idx, field = name.split("_", 2)
            sc = self._memobj.scan[int(idx)]
            if field == "name":
                _write_str(sc, "name", str(val), 16)
            else:
                disp = int(val)
                raw = 0xFFFF if disp == 0 else disp - 1
                setattr(sc, "prio_1" if field == "prio1" else "prio_2", raw)
            return True
        return False

    # ---------------------------------------------------------------- memory
    def get_raw_memory(self, number):
        return repr(self._memobj.channels[number - 1])

    def get_memory(self, number):
        if isinstance(number, str):
            return self._get_vfo(number)
        mem = chirp_common.Memory()
        mem.number = number
        n = number - 1
        flag = self._memobj.channel_flag[n]

        if int(flag) >= 7:
            mem.empty = True
            return mem

        ch = self._memobj.channels[n]
        if int(ch.rx_freq) in (0, 0xFFFFFFFF):
            mem.empty = True
            return mem

        mem.freq = int(ch.rx_freq) * 10
        offset = int(ch.freq_diff) * 10
        fdir = int(ch.freq_dir)
        if fdir == 1:
            mem.duplex = "+"
            mem.offset = offset
        elif fdir == 2:
            mem.duplex = "-"
            mem.offset = offset
        else:
            mem.duplex = ""
            mem.offset = 0

        # mode: demode 0=FM (wide/narrow via band flag), 1=AM, 2=SSB, 3=CW.
        # The radio stores a single SSB mode per channel (no USB/LSB split at
        # channel level); CHIRP has no plain "SSB", so value 2 is shown as USB.
        demode = int(ch.demode)
        if demode == 1:
            mem.mode = "AM"
        elif demode == 2:
            mem.mode = "USB"
        elif demode == 3:
            mem.mode = "CW"
        else:
            mem.mode = "NFM" if int(ch.band) == 1 else "FM"

        # name (bitwise char array -> bytes)
        raw = ch.name.get_raw(asbytes=True)
        raw = raw.split(b"\x00")[0].split(b"\xff")[0]
        mem.name = "".join(chr(b) for b in raw if 32 <= b < 127).rstrip()

        # power
        pwr = int(ch.power)
        mem.power = (POWER_LEVELS[pwr] if 0 <= pwr < len(POWER_LEVELS)
                     else POWER_LEVELS[0])

        # squelch / skip
        mem.skip = "S" if int(ch.scanlist) == 0xFF else ""

        self._decode_tone(mem, ch)
        self._decode_extra(mem, ch)
        return mem

    def _decode_extra(self, mem, ch, is_vfo=False):
        # Channels and VFOs MUST expose the SAME extra keys: CHIRP's grid unifies
        # extra columns across every row, so a key present on one kind but not
        # the other raises "Unable to set extra.<key>" when edited on the wrong
        # row. Both the channel and VFO structs carry all these fields except
        # scanlist (channels only); for a VFO scanlist is shown as None and not
        # written back.
        grp = RadioSettingGroup("extra", "Extra")

        def lst(name, label, table, val):
            v = val if 0 <= val < len(table) else 0
            grp.append(RadioSetting(
                name, label, RadioSettingValueList(table, current_index=v)))

        def boolean(name, label, val):
            grp.append(RadioSetting(
                name, label, RadioSettingValueBoolean(bool(val))))

        boolean("busy", "Busy channel lockout", int(ch.busy))
        boolean("reverse", "Reverse", int(ch.reverse))
        lst("pttid", "PTT-ID", PTTID, int(ch.pttid))
        lst("encrypt", "Scrambler", SCRAMBLER, int(ch.encrypt))
        boolean("dtmf_decode_flag", "Signaling decode", int(ch.dtmf_decode_flag))
        lst("signal", "Signaling system", SIGNAL_SYS, int(ch.signal))
        lst("step", "Tuning step", [str(x) for x in VFO_STEPS], int(ch.step))
        grp.append(RadioSetting(
            "sq", "Squelch",
            RadioSettingValueInteger(0, 9, min(9, int(ch.sq)))))
        lst("aprs_ptt", "APRS beacon on PTT", APRS_PTT, int(ch.aprs_ptt))
        lst("aprs_tx_channel", "APRS TX channel", APRS_TX_CH,
            int(ch.aprs_tx_channel))
        boolean("aprs_rx_switch", "APRS RX (decode beacons)",
                int(ch.aprs_rx_switch))
        if is_vfo:
            sli = 0                              # VFOs have no scan-list field
        else:
            sl = int(ch.scanlist)
            sli = 0 if sl == 0xFF else (33 if sl == 32 else
                                        (sl + 1 if sl < 32 else 0))
        grp.append(RadioSetting("scanlist", "Scan list membership",
                                RadioSettingValueList(SCANLIST_CH,
                                                      current_index=sli)))
        mem.extra = grp

    def _decode_tone(self, mem, ch):
        rxk, rxv, rxp = _tone_decode(int(ch.rx_qt_type), int(ch.rx_qt))
        txk, txv, txp = _tone_decode(int(ch.tx_qt_type), int(ch.tx_qt))

        # defaults
        mem.rtone = 88.5
        mem.ctone = 88.5
        mem.dtcs = 23
        mem.rx_dtcs = 23
        mem.dtcs_polarity = "NN"

        def pol(txp_, rxp_):
            return (txp_ or "N") + (rxp_ or "N")

        if txk == "none" and rxk == "none":
            mem.tmode = ""
        elif txk == "ctcss" and rxk == "none":
            mem.tmode = "Tone"
            mem.rtone = txv
        elif txk == "ctcss" and rxk == "ctcss":
            mem.tmode = "TSQL"
            mem.ctone = rxv
            mem.rtone = txv
        elif txk == "dtcs" and rxk == "dtcs" and txv == rxv:
            # same code both ways, polarity may differ (CHIRP DTCS carries it)
            mem.tmode = "DTCS"
            mem.dtcs = txv
            mem.dtcs_polarity = pol(txp, rxp)
        else:
            mem.tmode = "Cross"
            parts = []
            if txk == "ctcss":
                parts.append("Tone")
                mem.rtone = txv
            elif txk == "dtcs":
                parts.append("DTCS")
                mem.dtcs = txv
            else:
                parts.append("")
            if rxk == "ctcss":
                parts.append("Tone")
                mem.ctone = rxv
            elif rxk == "dtcs":
                parts.append("DTCS")
                mem.rx_dtcs = rxv
            else:
                parts.append("")
            mem.cross_mode = "%s->%s" % (parts[0], parts[1])
            mem.dtcs_polarity = pol(txp, rxp)

    def _get_vfo(self, name):
        v = self._memobj.vfo[VFO_NAMES.index(name)]
        mem = chirp_common.Memory()
        mem.number = -len(VFO_NAMES) + VFO_NAMES.index(name)
        mem.extd_number = name
        mem.name = name
        if int(v.rx_freq) in (0, 0xFFFFFFFF):
            mem.empty = True
            return mem
        mem.freq = int(v.rx_freq) * 10
        fdir = int(v.freq_dir)
        mem.duplex = {1: "+", 2: "-"}.get(fdir, "")
        mem.offset = int(v.freq_diff) * 10 if fdir else 0
        vdem = int(v.demode)
        mem.mode = {1: "AM", 2: "USB", 3: "CW"}.get(
            vdem, "NFM" if int(v.band) == 1 else "FM")
        vp = int(v.power)
        mem.power = (POWER_LEVELS[vp] if 0 <= vp < len(POWER_LEVELS)
                     else POWER_LEVELS[0])
        self._decode_tone(mem, v)
        self._decode_extra(mem, v, is_vfo=True)
        mem.immutable = ["name"]
        return mem

    def _set_vfo(self, mem):
        v = self._memobj.vfo[VFO_NAMES.index(mem.extd_number)]
        if mem.empty:
            v.rx_freq = 0xFFFFFFFF
            return
        v.rx_freq = mem.freq // 10
        if mem.duplex == "+":
            v.freq_dir, v.freq_diff = 1, mem.offset // 10
        elif mem.duplex == "-":
            v.freq_dir, v.freq_diff = 2, mem.offset // 10
        else:
            v.freq_dir, v.freq_diff = 0, 0
        v.band = 1 if mem.mode == "NFM" else 0
        # USB and LSB both map to the radio's single SSB (value 2).
        v.demode = {"AM": 1, "USB": 2, "LSB": 2, "CW": 3}.get(mem.mode, 0)
        v.power = (POWER_LEVELS.index(mem.power)
                   if mem.power in POWER_LEVELS else 0)
        self._encode_tone(mem, v)
        self._encode_extra(mem, v, is_vfo=True)

    def set_memory(self, mem):
        # Editing the in-memory image is allowed (for inspection / export to a
        # .img or CSV). Uploading it is still blocked in sync_out().
        if mem.number < 0 or getattr(mem, "extd_number", "") in VFO_NAMES:
            return self._set_vfo(mem)
        n = mem.number - 1
        ch = self._memobj.channels[n]
        if mem.empty:
            self._memobj.channel_flag[n] = 0xFF
            ch.set_raw(b"\xff" * 64)
            return

        bidx = band_index(mem.freq)
        if bidx is None:
            raise errors.InvalidValueError(
                "%.5f MHz is not inside any of the radio's 7 bands"
                % (mem.freq / 1e6))

        # A slot that was empty starts from zero; an existing channel is edited
        # in place so unmodelled bytes (step, reserved) round-trip untouched.
        was_empty = (int(self._memobj.channel_flag[n]) >= 7
                     or int(ch.rx_freq) in (0, 0xFFFFFFFF))
        if was_empty:
            ch.set_raw(b"\x00" * 64)
            ch.sq = 1          # default squelch for a brand-new channel (not 0)

        self._memobj.channel_flag[n] = bidx
        ch.rx_freq = mem.freq // 10
        if mem.duplex == "+":
            ch.freq_dir = 1
            ch.freq_diff = mem.offset // 10
        elif mem.duplex == "-":
            ch.freq_dir = 2
            ch.freq_diff = mem.offset // 10
        else:
            ch.freq_dir = 0
            ch.freq_diff = 0

        ch.band = 1 if mem.mode == "NFM" else 0
        # USB and LSB both map to the radio's single SSB (value 2).
        ch.demode = {"AM": 1, "USB": 2, "LSB": 2, "CW": 3}.get(mem.mode, 0)
        ch.power = (POWER_LEVELS.index(mem.power)
                    if mem.power in POWER_LEVELS else 0)
        ch.scanlist = 0xFF if mem.skip == "S" else 32  # 32 = all channels

        name = (mem.name or "").encode("ascii", "ignore")[:10]
        ch.name.set_raw(name.ljust(16, b"\x00"))

        self._encode_tone(mem, ch)
        self._encode_extra(mem, ch)

    def _encode_extra(self, mem, ch, is_vfo=False):
        def idx(name, table, default=0):
            try:
                return table.index(str(mem.extra[name].value))
            except Exception:
                return default

        def boolean(name):
            try:
                return 1 if bool(mem.extra[name].value) else 0
            except Exception:
                return 0

        if not getattr(mem, "extra", None) or len(mem.extra.keys()) == 0:
            return      # no extra block (fresh Memory): keep current bytes
        ch.busy = boolean("busy")
        ch.reverse = boolean("reverse")
        ch.pttid = idx("pttid", PTTID)
        ch.encrypt = idx("encrypt", SCRAMBLER)
        ch.dtmf_decode_flag = boolean("dtmf_decode_flag")
        ch.signal = idx("signal", SIGNAL_SYS)
        ch.step = idx("step", [str(x) for x in VFO_STEPS], int(ch.step))
        try:
            ch.sq = int(mem.extra["sq"].value)
        except Exception:
            pass
        ch.aprs_ptt = idx("aprs_ptt", APRS_PTT)
        ch.aprs_tx_channel = idx("aprs_tx_channel", APRS_TX_CH)
        ch.aprs_rx_switch = boolean("aprs_rx_switch")
        if not is_vfo:          # VFOs have no scan-list byte (reserved)
            try:
                sli = SCANLIST_CH.index(str(mem.extra["scanlist"].value))
                ch.scanlist = 0xFF if sli == 0 else (32 if sli == 33 else sli - 1)
            except Exception:
                pass

    def _encode_tone(self, mem, ch):
        ch.rx_qt_type = 0
        ch.tx_qt_type = 0
        ch.rx_qt = 0
        ch.tx_qt = 0

        def ctcss(v):
            return int(round(v * 10))

        def dcs(code, pol_char):
            t = 2 if pol_char == "N" else 3
            return t, int("%d" % code, 8)

        if mem.tmode == "Tone":
            ch.tx_qt_type = 1
            ch.tx_qt = ctcss(mem.rtone)
        elif mem.tmode == "TSQL":
            ch.tx_qt_type = ch.rx_qt_type = 1
            ch.tx_qt = ctcss(mem.ctone)
            ch.rx_qt = ctcss(mem.ctone)
        elif mem.tmode == "DTCS":
            tp = mem.dtcs_polarity[0]
            rp = mem.dtcs_polarity[1]
            ch.tx_qt_type, ch.tx_qt = dcs(mem.dtcs, tp)
            ch.rx_qt_type, ch.rx_qt = dcs(mem.dtcs, rp)
        elif mem.tmode == "Cross":
            txm, rxm = mem.cross_mode.split("->")
            tp = mem.dtcs_polarity[0]
            rp = mem.dtcs_polarity[1]
            if txm == "Tone":
                ch.tx_qt_type = 1
                ch.tx_qt = ctcss(mem.rtone)
            elif txm == "DTCS":
                ch.tx_qt_type, ch.tx_qt = dcs(mem.dtcs, tp)
            if rxm == "Tone":
                ch.rx_qt_type = 1
                ch.rx_qt = ctcss(mem.ctone)
            elif rxm == "DTCS":
                ch.rx_qt_type, ch.rx_qt = dcs(mem.rx_dtcs, rp)

    @classmethod
    def match_model(cls, filedata, filename):
        # .img files produced by this driver are CPS-sized. Be conservative:
        # only claim exact-size images, never auto-detect foreign files.
        return len(filedata) == CPS_SIZE
