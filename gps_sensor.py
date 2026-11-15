#!/usr/bin/env python3
"""The RTK GPS as one object: serial port, NMEA parsing, NTRIP corrections and the local east/north frame.

    gps = GpsSensor("COM5", approx=(40.4237, -86.9212))
    gps.start()
    for fix in gps.poll():      # never blocks; returns [] when nothing new has arrived
        print(fix.xy, fix.quality)
    gps.stop()
"""
import time
from dataclasses import dataclass

import serial

from gps_to_xy import GPS_to_xy
from read_gps import FIX_QUALITY, NTRIP_PASSWORD, NTRIP_URL, NTRIP_USER, RTK_FIXED, GpsState, NtripClient, StreamParser

STALE_AFTER_S = 2.0


@dataclass(frozen=True)
class GpsFix:
    xy: tuple[float, float]  # east, north meters from the first fix
    lat: float
    lon: float
    quality: int  # GGA fix quality, see FIX_QUALITY

    @property
    def is_rtk_fixed(self):
        return self.quality == RTK_FIXED


def _age(t, now):
    return f"{now - t:.1f} s" if t else "never"


class GpsSensor:
    """Opens the port on construction; start() begins fetching corrections and stop() closes everything."""

    kind = "gps"

    def __init__(self, port, baud=460800, gps_baud=230400, use_ntrip=True, ntrip_url=NTRIP_URL,
                 ntrip_user=NTRIP_USER, ntrip_password=NTRIP_PASSWORD, approx=None, name="GPS"):
        self.name = name
        self.ser = serial.Serial(port, baud, timeout=0.1)
        self.ser.reset_input_buffer()
        self.parser, self.state = StreamParser(), GpsState()
        self.frame = None  # created on the first fix of any quality, which becomes the origin
        self.ntrip = None
        if use_ntrip:
            self.ntrip = NtripClient(ntrip_url, ntrip_user, ntrip_password, self.ser, self.state,
                                     approx=approx, gps_baud=gps_baud, verbose=True)

    def start(self):
        if self.ntrip:
            self.ntrip.start()

    def stop(self):
        if self.ntrip and self.ntrip.is_alive():
            self.ntrip.stop_event.set()
            self.ntrip.join(timeout=2)
        self.ser.close()

    # returns an arrap of GpsFix from reading the gps
    # normally would return 1 or 0 readings
    # returns more than one when a big delay betweens calls happens
    def poll(self):
        waiting = self.ser.in_waiting
        if not waiting:
            return []
        fixes = []
        for kind, frame in self.parser.feed(self.ser.read(waiting)):
            if kind == "nmea":
                prev_gga = self.state.last_gga_sentence
                self.state.handle_nmea(frame)
                if self.state.last_gga_sentence is not prev_gga:
                    fix = self._make_fix()
                    if fix:
                        fixes.append(fix)
            elif kind == "rtcm":
                self.state.handle_rtcm(frame)
        return fixes

    def _make_fix(self):
        st = self.state
        if st.quality == 0 or st.lat is None or st.lon is None:
            return None
        if self.frame is None:
            self.frame = GPS_to_xy(st.lat, st.lon)
        return GpsFix(self.frame.to_xy(st.lat, st.lon), st.lat, st.lon, st.quality)

    def status_lines(self):
        st = self.state
        now_wall, now_mono = time.time(), time.monotonic()
        mode = FIX_QUALITY.get(st.quality, str(st.quality))
        if self.ntrip:
            rtk_age = _age(self.ntrip.last_rx, now_mono)
            ntrip_status = self.ntrip.status
        else:
            rtk_age, ntrip_status = "n/a", "disabled (--no-ntrip)"
        return [
            f"Mode        {mode}   (GGA quality {st.quality}, {st.sats_used} sats, "
            f"HDOP {st.hdop if st.hdop is not None else '--'})",
            f"Lat / Lon   {st.lat:.8f}, {st.lon:.8f}" if st.lat is not None and st.lon is not None else "Lat / Lon   --",
            f"Since GPS   {_age(st.last_gga, now_wall)}",
            f"Since RTK   {rtk_age}   (receiver diff age {st.diff_age or '--'} s)",
            f"NTRIP       {ntrip_status}",
        ]

    def is_stale(self):
        return self.state.last_gga == 0 or time.time() - self.state.last_gga > STALE_AFTER_S
