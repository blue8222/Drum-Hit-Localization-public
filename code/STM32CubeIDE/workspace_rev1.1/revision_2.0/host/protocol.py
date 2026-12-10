"""Wire protocol for the drum-hit USB CDC stream.

Mirrors Core/Inc/usb_stream.h and Core/Inc/buf.h:

  'DH' hit event    version 3: 54-byte solver fix + 5-channel debug waveform
  'DH' hit event    version 2: 48-byte solver fix + 4-channel debug waveform
  'DH' hit frame    version 1: 40-byte header + 4 * n u16 samples, channel major
  'DW' wave frame   version 1: 16-byte header + 4 * n u16 samples
  'DS' status frame 28 bytes of u32 counters, sent once per second
  'DP' params frame version 1: 16-byte runtime mapping / MIDI snapshot
  'DT' tuning frame 50 bytes: speed, offsets, gains, sensor geometry, mapping

All multi-byte fields are little endian.  The parser tolerates arbitrary
read sizes and starting in the middle of a frame.  Version 3 reports all five
captured channels; the first four are the TDOA sensors and the fifth is the
ADC1 auxiliary input.  Version 2, version 1 hit and version 1 wave frames are
still decoded so archived `--record` sessions remain readable.  Version 3
stores the centre channel's first half-wave width (1/8 sample units) at offset
22, exposed as :attr:`HitFrame.half_wave_q8`; earlier layouts left that field
reserved.

A `DT` tuning frame is emitted once per `GET TUNING` request.  It carries the
values the firmware is actually using, which is how `calibrate_grid.py
--apply-live` verifies that a `SET` was accepted rather than silently clamped
or ignored.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

VID = 0x1209
PID = 0x0001
PRODUCT = "Drum Hit Localizer"

FS_HZ = 100_000
MID = 2048
VREF = 3.3
ADC_FULL_SCALE = 4096

CHANNELS = 5           # captured channels (4 TDOA + 1 aux)
TDOA_CHANNELS = 4      # channels that feed the solver
LEGACY_CHANNELS = 4    # v1/v2 frames always carried four channels
WINDOW = 1024
VERSION = 3
V2_VERSION = 2
LEGACY_VERSION = 1

HIT_EVENT_LEN = 54
HIT_EVENT_V2_LEN = 48
HIT_HDR = 40
WAVE_HDR = 16
STATUS_LEN = 28
PARAMS_LEN = 16
PARAMS_VERSION = 1
TUNING_LEN = 50
TUNING_VERSION = 1
DETECTOR_LEN = 24
DETECTOR_VERSION = 2
DETECTOR_LEGACY_VERSION = 1
DIRECTION_LEN = 20
DIRECTION_VERSION = 1
LATENCY_LEN = 37
LATENCY_VERSION = 3
ZONE_RADII_LEN = 72
ZONE_RADII_VERSION = 1

# flag bits in a DT tuning frame
TUNING_RECORD_LOADED = 1 << 0   # calibration record was loaded this boot
TUNING_RAM_DIRTY = 1 << 1       # RAM values differ from the saved record

GAIN_UNITY_Q8 = 256             # Q8 gain, 256 = unity

# flag bits in a v3 hit event
CLIP_FLAGS = 0x1F
INVALID_FLAG = 1 << 5
WAVE_FLAG = 1 << 6
LOW_CONF_FLAG = 1 << 7

# flag bits in a DX detector frame
DETECTOR_HALFWAVE_OFF = 1 << 2
DETECTOR_CENTRE_OFF = 1 << 3

# flag bits in a v2 hit event
V2_CLIP_FLAGS = 0x0F
V2_INVALID_FLAG = 1 << 4
V2_WAVE_FLAG = 1 << 5

VALID_DECIM = (1, 2, 4, 8)
VALID_N = tuple(WINDOW // decim for decim in VALID_DECIM)

MAGIC_HIT = b"DH"
MAGIC_WAVE = b"DW"
MAGIC_STATUS = b"DS"
MAGIC_PARAMS = b"DP"
MAGIC_TUNING = b"DT"
MAGIC_DETECTOR = b"DX"
MAGIC_DIRECTION = b"DY"
MAGIC_LATENCY = b"DL"
MAGIC_ZONE_RADII = b"DZ"

# flag bits in a DP params frame
PARAMS_MIDI_ON = 1 << 0
PARAMS_LINEAR = 1 << 1
PARAMS_SLICES = 1 << 2

_EVENT = struct.Struct("<2sBBIIBBHhhHH5H5H5h")
_EVENT_V2 = struct.Struct("<2sBBIIBBHhhHH4H4H4h")
_HIT_HDR = struct.Struct("<2sBBIIHH")
_STATS = struct.Struct("<12H")
_STATUS = struct.Struct("<2sBB6I")
_PARAMS = struct.Struct("<2sBBBBBBHH4x")
# DT: 8 + 10 + 10 + 8 + 8 + 5 + 1 == 50 bytes
_TUNING = struct.Struct("<2sBBI5h5H4h4h5BB")
# DX: 4 + 4 + 4 + 2 + 2 + 4 + 2 + 2 == 24 bytes
_DETECTOR = struct.Struct("<2sBBIIHHIHH")
# DY: 4 header bytes + 8 * u16 Q8 scales == 20 bytes
_DIRECTION = struct.Struct("<2sBB8H")
# DL: 4 header bytes + seven u32 fields + note/velocity/zone/channel/perim == 37 bytes
_LATENCY = struct.Struct("<2sBBIIIIIIIBBBBB")
# DZ: 4 header + divisions/count + 2 reserved + 32 u16 (0.1 mm) == 72 bytes
_ZONE_RADII = struct.Struct("<2sBBBB2x32H")

# Compass sectors in the firmware's halfwave_model.h order.
DIRECTION_SECTORS = ("E", "NE", "N", "NW", "W", "SW", "S", "SE")


@dataclass(frozen=True)
class HitFrame:
    """One latched window: a v2 solver event or a legacy v1 waveform frame."""

    seq: int
    start: int
    flags: int
    n: int
    decim: int
    peak: tuple[int, ...]
    clip_n: tuple[int, ...]
    clip_first: tuple[int, ...]
    samples: tuple[tuple[int, ...], ...] | None = None
    start_unwrapped: int = 0
    zone: int = 0
    iterations: int = 0
    residual_mm: int = 0
    x_mm: int = 0
    y_mm: int = 0
    radius_mm: int = 0
    onset: tuple[int | None, ...] = ()
    tdoa: tuple[int, ...] = ()
    reserved: int = 0          # v3: centre half-wave width, 1/8 samples
    version: int = LEGACY_VERSION

    @property
    def time_s(self) -> float:
        """Absolute capture time of sample 0, unwrapped across the u32 wrap."""
        return self.start_unwrapped / FS_HZ

    @property
    def duration_s(self) -> float:
        return self.n * self.decim / FS_HZ

    @property
    def clipped_channels(self) -> tuple[int, ...]:
        if self.version >= VERSION:
            mask = CLIP_FLAGS
            count = CHANNELS
        elif self.version == V2_VERSION:
            mask = V2_CLIP_FLAGS
            count = LEGACY_CHANNELS
        else:
            count = LEGACY_CHANNELS
            return tuple(ch for ch in range(count) if self.flags & (1 << ch))
        return tuple(ch for ch in range(count) if self.flags & (mask & (1 << ch)))

    @property
    def solver_invalid(self) -> bool:
        bit = V2_INVALID_FLAG if self.version == V2_VERSION else INVALID_FLAG
        return bool(self.flags & bit)

    @property
    def low_confidence(self) -> bool:
        """v3: the position is a guess (clamped or fallback), not a clean solve."""
        return self.version >= VERSION and bool(self.flags & LOW_CONF_FLAG)

    @property
    def half_wave_q8(self) -> int:
        """Centre channel's first half-wave width, 1/8 sample units.

        The firmware reports it in the formerly reserved offset-22 field of a
        version 3 hit event; 0 means not measured (no centre onset, clipped, or
        no crossing).  Earlier versions read as 0.
        """
        return self.reserved if self.version >= VERSION else 0

    def sample_times_ms(self) -> list[float]:
        step = self.decim * 1000.0 / FS_HZ
        return [i * step for i in range(self.n)]

    def volts(self, ch: int) -> list[float]:
        if self.samples is None:
            raise ValueError("this hit event carries no waveform")
        scale = VREF / ADC_FULL_SCALE
        return [(raw - MID) * scale for raw in self.samples[ch]]


@dataclass(frozen=True)
class WaveFrame:
    """One live block of box-averaged samples."""

    seq: int
    start: int
    n: int
    decim: int
    samples: tuple[tuple[int, ...], ...]
    start_unwrapped: int = 0

    @property
    def time_s(self) -> float:
        return self.start_unwrapped / FS_HZ

    @property
    def duration_s(self) -> float:
        return self.n * self.decim / FS_HZ

    def sample_times_s(self) -> list[float]:
        step = self.decim / FS_HZ
        return [i * step for i in range(self.n)]

    def volts(self, ch: int) -> list[float]:
        scale = VREF / ADC_FULL_SCALE
        return [(raw - MID) * scale for raw in self.samples[ch]]


@dataclass(frozen=True)
class StatusFrame:
    """1 Hz health counters."""

    written: int
    dropped: int
    adc_errors: int
    missed: int
    sent: int
    frames_dropped: int

    @property
    def time_s(self) -> float:
        return self.written / FS_HZ


@dataclass(frozen=True)
class DeviceParams:
    """Runtime zone mapping and MIDI configuration reported by ``GET PARAMS``.

    ``head_radius_mm`` and ``zone_width_mm`` are decoded from the device's
    fixed-point units (0.1 mm and 0.01 mm) so callers never have to rescale.
    The reserved byte at offset 7 is preserved in :attr:`reserved`; the four
    reserved bytes at offsets 12..15 are ignored, as the layout requires.
    """

    divisions: int = 12
    note_base: int = 0
    channel: int = 1
    midi_enabled: bool = False
    linear: bool = False
    slices: bool = False
    head_radius_mm: float = 165.0
    zone_width_mm: float = 12.0
    version: int = PARAMS_VERSION
    reserved: int = 0

    @property
    def mapping(self) -> str:
        if self.slices:
            return "SLICES"
        return "LINEAR" if self.linear else "RADIAL"

    def flags(self) -> int:
        flags = PARAMS_MIDI_ON if self.midi_enabled else 0
        if self.linear:
            flags |= PARAMS_LINEAR
        if self.slices:
            flags |= PARAMS_SLICES
        return flags


@dataclass(frozen=True)
class ParamsFrame:
    """One ``DP`` params snapshot from the firmware."""

    params: DeviceParams
    version: int = PARAMS_VERSION

    # convenience passthroughs so callers can read the frame directly
    @property
    def divisions(self) -> int:
        return self.params.divisions

    @property
    def note_base(self) -> int:
        return self.params.note_base

    @property
    def channel(self) -> int:
        return self.params.channel

    @property
    def midi_enabled(self) -> bool:
        return self.params.midi_enabled

    @property
    def linear(self) -> bool:
        return self.params.linear

    @property
    def slices(self) -> bool:
        return self.params.slices

    @property
    def mapping(self) -> str:
        return self.params.mapping

    @property
    def head_radius_mm(self) -> float:
        return self.params.head_radius_mm

    @property
    def zone_width_mm(self) -> float:
        return self.params.zone_width_mm


@dataclass(frozen=True)
class TuningFrame:
    """One ``DT`` tuning snapshot: the values the firmware is running with.

    Fixed-point fields are decoded into natural units so callers never rescale:
    speed is mm/s, offsets are full-rate samples, sensor positions are mm.  The
    gains are kept both as raw Q8 (what the firmware compares against) and as a
    float factor (``q8 / 256``); the factor is what ``SET GAIN`` takes.
    """

    version: int = TUNING_VERSION
    flags: int = 0
    speed_mm_s: float = 0.0
    onset_offsets: tuple[float, ...] = (0.0,) * CHANNELS
    gains_q8: tuple[int, ...] = (GAIN_UNITY_Q8,) * CHANNELS
    sensor_x_mm: tuple[float, ...] = (0.0,) * TDOA_CHANNELS
    sensor_y_mm: tuple[float, ...] = (0.0,) * TDOA_CHANNELS
    map: int = 0
    divisions: int = 12
    note_base: int = 0
    midi_channel: int = 1
    midi_enable: bool = False
    reserved: int = 0

    @property
    def record_loaded(self) -> bool:
        """True when the firmware loaded its saved calibration record this boot."""
        return bool(self.flags & TUNING_RECORD_LOADED)

    @property
    def ram_dirty(self) -> bool:
        """True when the RAM values have not been saved to internal flash."""
        return bool(self.flags & TUNING_RAM_DIRTY)

    @property
    def gain_factors(self) -> tuple[float, ...]:
        return tuple(value / float(GAIN_UNITY_Q8) for value in self.gains_q8)

    @classmethod
    def parse(cls, payload: bytes) -> "TuningFrame | None":
        """Decode a 50-byte DT frame, or None when `payload` is short/invalid."""
        if len(payload) < TUNING_LEN:
            return None

        (
            magic,
            version,
            flags,
            speed_x10,
            off0,
            off1,
            off2,
            off3,
            off4,
            gain0,
            gain1,
            gain2,
            gain3,
            gain4,
            x0,
            x1,
            x2,
            x3,
            y0,
            y1,
            y2,
            y3,
            map_mode,
            divisions,
            note_base,
            midi_channel,
            midi_enable,
            reserved,
        ) = _TUNING.unpack_from(payload)

        if magic != MAGIC_TUNING:
            return None

        return cls(
            version=version,
            flags=flags,
            speed_mm_s=speed_x10 / 10.0,
            onset_offsets=tuple(
                value / 10.0 for value in (off0, off1, off2, off3, off4)
            ),
            gains_q8=(gain0, gain1, gain2, gain3, gain4),
            sensor_x_mm=tuple(value / 10.0 for value in (x0, x1, x2, x3)),
            sensor_y_mm=tuple(value / 10.0 for value in (y0, y1, y2, y3)),
            map=map_mode,
            divisions=divisions,
            note_base=note_base,
            midi_channel=midi_channel,
            midi_enable=bool(midi_enable),
            reserved=reserved,
        )


@dataclass(frozen=True)
class DetectorFrame:
    """One ``DX`` detector snapshot: the live onset/threshold parameters.

    Fixed-point wire fields are decoded into natural units: sigma and floor are
    already floats, trig margins are ADC codes/sample, onset_edge and holdoff
    are full-rate samples.
    """

    version: int = DETECTOR_VERSION
    flags: int = 0
    noise_sigma: float = 0.0
    noise_floor_min: float = 0.0
    trig_margin: int = 0
    min_amp: int = 24
    min_peak: int = 0
    onset_edge: int = 0
    holdoff_samples: int = 0

    @property
    def record_loaded(self) -> bool:
        return bool(self.flags & TUNING_RECORD_LOADED)

    @property
    def ram_dirty(self) -> bool:
        return bool(self.flags & TUNING_RAM_DIRTY)

    @property
    def halfwave_off(self) -> bool:
        return bool(self.flags & DETECTOR_HALFWAVE_OFF)

    @property
    def centre_off(self) -> bool:
        return bool(self.flags & DETECTOR_CENTRE_OFF)

    @classmethod
    def parse(cls, payload: bytes) -> "DetectorFrame | None":
        if len(payload) < DETECTOR_LEN:
            return None
        (magic, version, flags, sigma_q1000, floor_q100,
         trig_margin, onset_edge, holdoff_samples,
         min_amp, min_peak) = _DETECTOR.unpack_from(payload)
        if magic != MAGIC_DETECTOR:
            return None
        return cls(
            version=version,
            flags=flags,
            noise_sigma=sigma_q1000 / 1000.0,
            noise_floor_min=floor_q100 / 100.0,
            trig_margin=trig_margin,
            min_amp=min_amp,
            min_peak=min_peak,
            onset_edge=onset_edge,
            holdoff_samples=holdoff_samples,
        )


@dataclass(frozen=True)
class DirectionFrame:
    """One ``DY`` direction-scale snapshot (Q8, 256 = unchanged)."""

    version: int = DIRECTION_VERSION
    flags: int = 0
    scales_q8: tuple[int, ...] = (256,) * len(DIRECTION_SECTORS)

    @property
    def record_loaded(self) -> bool:
        return bool(self.flags & TUNING_RECORD_LOADED)

    @property
    def ram_dirty(self) -> bool:
        return bool(self.flags & TUNING_RAM_DIRTY)

    def scale(self, direction: str) -> float:
        """Scale for one compass name (E, NE, N, NW, W, SW, S, SE)."""
        return self.scales_q8[DIRECTION_SECTORS.index(direction.upper())] / 256.0

    @classmethod
    def parse(cls, payload: bytes) -> "DirectionFrame | None":
        if len(payload) < DIRECTION_LEN:
            return None
        (magic, version, flags, *scales_q8) = _DIRECTION.unpack_from(payload)
        if magic != MAGIC_DIRECTION:
            return None
        return cls(version=version, flags=flags,
                   scales_q8=tuple(int(value) for value in scales_q8))


@dataclass(frozen=True)
class LatencyFrame:
    """One ``DL`` detector -> MIDI Note On latency measurement."""

    version: int = LATENCY_VERSION
    flags: int = 0
    start: int = 0
    trigger_sample: int = 0
    trigger_us: int = 0
    note_us: int = 0
    latency_us: int = 0
    note_sample: int = 0
    midi_us: int = 0
    note: int = 0
    velocity: int = 0
    zone: int = 0
    channel: int = 0
    perim_count: int = 0

    @property
    def low_confidence(self) -> bool:
        return bool(self.flags & 0x01)

    @property
    def latency_ms(self) -> float:
        return self.latency_us / 1000.0

    @property
    def sample_latency_us(self) -> int:
        """Latency in the 100 kHz audio sample domain."""
        return ((self.note_sample - self.trigger_sample) & 0xFFFFFFFF) * 10

    @property
    def sample_latency_ms(self) -> float:
        return self.sample_latency_us / 1000.0

    @property
    def midi_ms(self) -> float:
        return self.midi_us / 1000.0

    @property
    def sensors_3plus(self) -> bool:
        return self.perim_count >= 3

    @property
    def total_latency_us(self) -> int:
        """Sample-domain path plus the time spent inside midi_hit()."""
        return self.sample_latency_us + self.midi_us

    @property
    def total_latency_ms(self) -> float:
        return self.total_latency_us / 1000.0

    @classmethod
    def parse(cls, payload: bytes) -> "LatencyFrame | None":
        if len(payload) < LATENCY_LEN:
            return None
        (magic, version, flags, start, trigger_sample, trigger_us,
         note_us, latency_us, note_sample, midi_us, note, velocity, zone,
         channel, perim_count) = _LATENCY.unpack_from(payload)
        if magic != MAGIC_LATENCY:
            return None
        return cls(version=version, flags=flags, start=start,
                   trigger_sample=trigger_sample, trigger_us=trigger_us,
                   note_us=note_us, latency_us=latency_us,
                   note_sample=note_sample, midi_us=midi_us, note=note,
                   velocity=velocity, zone=zone, channel=channel,
                   perim_count=perim_count)


@dataclass(frozen=True)
class ZoneRadiiFrame:
    """One ``DZ`` custom radial-boundary snapshot (0.1 mm units on the wire)."""

    version: int = ZONE_RADII_VERSION
    flags: int = 0
    divisions: int = 12
    count: int = 0
    radii_mm10: tuple[int, ...] = (0,) * 32

    @property
    def valid(self) -> bool:
        return bool(self.flags & 0x01)

    @property
    def radii_mm(self) -> tuple[float, ...]:
        return tuple(value / 10.0 for value in self.radii_mm10[:self.count])

    @classmethod
    def parse(cls, payload: bytes) -> "ZoneRadiiFrame | None":
        if len(payload) < ZONE_RADII_LEN:
            return None
        (magic, version, flags, divisions, count,
         *radii_mm10) = _ZONE_RADII.unpack_from(payload)
        if magic != MAGIC_ZONE_RADII:
            return None
        return cls(version=version, flags=flags, divisions=divisions,
                   count=count, radii_mm10=tuple(int(v) for v in radii_mm10))


class FrameParser:
    """Incremental byte stream decoder with resynchronisation."""

    def __init__(self) -> None:
        self._buf = bytearray()
        self.resync_bytes = 0
        self._last_raw_start: int | None = None
        self._last_unwrapped_start = 0
        self._last_seq: int | None = None
        self._last_wave_raw: int | None = None
        self._last_wave_unwrapped = 0
        self._last_wave_seq: int | None = None

    def reset(self) -> None:
        self._buf.clear()
        self.resync_bytes = 0
        self._last_raw_start = None
        self._last_unwrapped_start = 0
        self._last_seq = None
        self._last_wave_raw = None
        self._last_wave_unwrapped = 0
        self._last_wave_seq = None

    def feed(self, data: bytes) -> list[HitFrame | WaveFrame | StatusFrame | ParamsFrame | TuningFrame | DetectorFrame | DirectionFrame | LatencyFrame | ZoneRadiiFrame]:
        self._buf.extend(data)
        frames: list[HitFrame | WaveFrame | StatusFrame | ParamsFrame | TuningFrame | DetectorFrame | DirectionFrame | LatencyFrame | ZoneRadiiFrame] = []
        while True:
            frame = self._next()
            if frame is None:
                return frames
            frames.append(frame)

    def _discard(self, count: int) -> None:
        del self._buf[:count]
        self.resync_bytes += count

    def _next(self) -> HitFrame | WaveFrame | StatusFrame | ParamsFrame | TuningFrame | DetectorFrame | DirectionFrame | LatencyFrame | ZoneRadiiFrame | None:
        buf = self._buf
        while True:
            if len(buf) < 4:
                return None
            if (
                buf[0] != 0x44
                or buf[1] not in (0x48, 0x4C, 0x50, 0x53, 0x54, 0x57, 0x58, 0x59, 0x5A)
                or buf[2] not in (LEGACY_VERSION, V2_VERSION, VERSION)
            ):
                self._discard(1)
                continue

            version = buf[2]

            if buf[0:2] == MAGIC_TUNING:
                if version != TUNING_VERSION:
                    self._discard(1)
                    continue
                # Never consume a partial DT: the firmware may interleave one
                # with a hit, so wait for the rest instead of resynchronising.
                if len(buf) < TUNING_LEN:
                    return None
                frame = TuningFrame.parse(bytes(buf[:TUNING_LEN]))
                if frame is None:
                    self._discard(1)
                    continue
                del buf[:TUNING_LEN]
                return frame

            if buf[0:2] == MAGIC_DETECTOR:
                if version not in (DETECTOR_LEGACY_VERSION, DETECTOR_VERSION):
                    self._discard(1)
                    continue
                if len(buf) < DETECTOR_LEN:
                    return None
                frame = DetectorFrame.parse(bytes(buf[:DETECTOR_LEN]))
                if frame is None:
                    self._discard(1)
                    continue
                del buf[:DETECTOR_LEN]
                return frame

            if buf[0:2] == MAGIC_DIRECTION:
                if version != DIRECTION_VERSION:
                    self._discard(1)
                    continue
                if len(buf) < DIRECTION_LEN:
                    return None
                frame = DirectionFrame.parse(bytes(buf[:DIRECTION_LEN]))
                if frame is None:
                    self._discard(1)
                    continue
                del buf[:DIRECTION_LEN]
                return frame

            if buf[0:2] == MAGIC_LATENCY:
                if version != LATENCY_VERSION:
                    self._discard(1)
                    continue
                if len(buf) < LATENCY_LEN:
                    return None
                frame = LatencyFrame.parse(bytes(buf[:LATENCY_LEN]))
                if frame is None:
                    self._discard(1)
                    continue
                del buf[:LATENCY_LEN]
                return frame

            if buf[0:2] == MAGIC_ZONE_RADII:
                if version != ZONE_RADII_VERSION:
                    self._discard(1)
                    continue
                if len(buf) < ZONE_RADII_LEN:
                    return None
                frame = ZoneRadiiFrame.parse(bytes(buf[:ZONE_RADII_LEN]))
                if frame is None:
                    self._discard(1)
                    continue
                del buf[:ZONE_RADII_LEN]
                return frame

            if buf[0:2] == MAGIC_PARAMS:
                if len(buf) < PARAMS_LEN:
                    return None
                (
                    _,
                    version,
                    flags,
                    divisions,
                    note_base,
                    channel,
                    reserved,
                    radius_tenths,
                    width_hundredths,
                ) = _PARAMS.unpack_from(buf)
                del buf[:PARAMS_LEN]
                return ParamsFrame(
                    params=DeviceParams(
                        divisions=divisions,
                        note_base=note_base,
                        channel=channel,
                        midi_enabled=bool(flags & PARAMS_MIDI_ON),
                        linear=bool(flags & PARAMS_LINEAR),
                        slices=bool(flags & PARAMS_SLICES),
                        head_radius_mm=radius_tenths / 10.0,
                        zone_width_mm=width_hundredths / 100.0,
                        version=version,
                        reserved=reserved,
                    ),
                    version=version,
                )

            if buf[0:2] == MAGIC_STATUS:
                if len(buf) < STATUS_LEN:
                    return None
                _, _, _, written, dropped, adc_errors, missed, sent, dropped_frames = (
                    _STATUS.unpack_from(buf)
                )
                del buf[:STATUS_LEN]
                return StatusFrame(
                    written=written,
                    dropped=dropped,
                    adc_errors=adc_errors,
                    missed=missed,
                    sent=sent,
                    frames_dropped=dropped_frames,
                )

            if buf[0:2] == MAGIC_WAVE:
                # v1 is the legacy 4-channel live block; v2 is the rev2
                # 5-channel continuous stream (STREAM ON).
                if version == LEGACY_VERSION:
                    channels = LEGACY_CHANNELS
                elif version == 2:
                    channels = CHANNELS
                else:
                    self._discard(1)
                    continue
                if len(buf) < WAVE_HDR:
                    return None
                _, _, _, seq, start, n, decim = _HIT_HDR.unpack_from(buf)
                if n == 0 or decim == 0 or n > 1024 or decim > 256 or n * decim > 65536:
                    self._discard(1)
                    continue

                length = WAVE_HDR + channels * n * 2
                if len(buf) < length:
                    return None

                flat = struct.unpack_from(f"<{channels * n}H", buf, WAVE_HDR)
                samples = tuple(
                    tuple(flat[ch * n : (ch + 1) * n])
                    for ch in range(channels)
                )
                del buf[:length]
                return WaveFrame(
                    seq=seq,
                    start=start,
                    n=n,
                    decim=decim,
                    samples=samples,
                    start_unwrapped=self._unwrap_wave(seq, start),
                )

            if version in (VERSION, V2_VERSION):
                if version == VERSION:
                    event_len = HIT_EVENT_LEN
                    event_struct = _EVENT
                    channels = CHANNELS
                    clip_mask = CLIP_FLAGS
                    wave_bit = WAVE_FLAG
                else:
                    event_len = HIT_EVENT_V2_LEN
                    event_struct = _EVENT_V2
                    channels = LEGACY_CHANNELS
                    clip_mask = V2_CLIP_FLAGS
                    wave_bit = V2_WAVE_FLAG

                if len(buf) < event_len:
                    return None

                flags = buf[3]
                has_wave = bool(flags & wave_bit)
                n = 0
                decim = 0
                need = event_len
                if has_wave:
                    if len(buf) < event_len + 2:
                        return None
                    decim = struct.unpack_from("<H", buf, event_len)[0]
                    if decim not in VALID_DECIM:
                        self._discard(1)
                        continue
                    n = WINDOW // decim
                    need = event_len + 2 + channels * n * 2
                    if len(buf) < need:
                        return None

                fields = event_struct.unpack_from(buf)
                (
                    _,
                    _,
                    flags,
                    seq,
                    start,
                    zone,
                    iterations,
                    residual_mm,
                    x_mm,
                    y_mm,
                    radius_mm,
                    reserved,
                ) = fields[:12]
                base = 12
                peak = tuple(fields[base : base + channels])
                onset_raw = fields[base + channels : base + 2 * channels]
                tdoa = tuple(fields[base + 2 * channels : base + 3 * channels])

                samples = None
                if has_wave:
                    flat = struct.unpack_from(
                        f"<{channels * n}H", buf, event_len + 2
                    )
                    samples = tuple(
                        tuple(flat[ch * n : (ch + 1) * n])
                        for ch in range(channels)
                    )

                del buf[:need]
                onset = tuple(
                    None if value == 0xFFFF else value for value in onset_raw
                )
                return HitFrame(
                    seq=seq,
                    start=start,
                    flags=flags,
                    n=n,
                    decim=decim,
                    peak=peak,
                    clip_n=tuple(
                        1 if flags & (clip_mask & (1 << ch)) else 0
                        for ch in range(channels)
                    ),
                    clip_first=tuple(0xFFFF for _ in range(channels)),
                    samples=samples,
                    start_unwrapped=self._unwrap(seq, start),
                    zone=zone,
                    iterations=iterations,
                    residual_mm=residual_mm,
                    x_mm=x_mm,
                    y_mm=y_mm,
                    radius_mm=radius_mm,
                    onset=onset,
                    tdoa=tdoa,
                    reserved=reserved,
                    version=version,
                )

            # Legacy version 1 hit frame: 40-byte header + waveform payload.
            if len(buf) < HIT_HDR:
                return None
            _, _, flags, seq, start, n, decim = _HIT_HDR.unpack_from(buf)
            if n not in VALID_N or decim not in VALID_DECIM or n * decim != WINDOW:
                self._discard(1)
                continue

            length = HIT_HDR + LEGACY_CHANNELS * n * 2
            if len(buf) < length:
                return None

            flat = struct.unpack_from(f"<{LEGACY_CHANNELS * n}H", buf, HIT_HDR)
            samples = tuple(
                tuple(flat[ch * n : (ch + 1) * n])
                for ch in range(LEGACY_CHANNELS)
            )
            stats = _STATS.unpack_from(buf, 16)
            del buf[:length]
            return HitFrame(
                seq=seq,
                start=start,
                flags=flags,
                n=n,
                decim=decim,
                peak=stats[0::3],
                clip_n=stats[1::3],
                clip_first=stats[2::3],
                samples=samples,
                start_unwrapped=self._unwrap(seq, start),
            )

    def _unwrap(self, seq: int, raw_start: int) -> int:
        if self._last_raw_start is None or (
            self._last_seq is not None and seq < self._last_seq
        ):
            unwrapped = raw_start
        else:
            delta = (raw_start - self._last_raw_start) & 0xFFFFFFFF
            unwrapped = self._last_unwrapped_start + delta
        self._last_raw_start = raw_start
        self._last_unwrapped_start = unwrapped
        self._last_seq = seq
        return unwrapped

    def _unwrap_wave(self, seq: int, raw_start: int) -> int:
        if self._last_wave_raw is None or (
            self._last_wave_seq is not None and seq < self._last_wave_seq
        ):
            unwrapped = raw_start
        else:
            delta = (raw_start - self._last_wave_raw) & 0xFFFFFFFF
            unwrapped = self._last_wave_unwrapped + delta
        self._last_wave_raw = raw_start
        self._last_wave_unwrapped = unwrapped
        self._last_wave_seq = seq
        return unwrapped


def encode_hit(
    samples,
    *,
    seq: int = 0,
    start: int = 0,
    flags: int = 0,
    decim: int = 2,
    peak=None,
    clip_n=None,
    clip_first=None,
) -> bytes:
    """Build a hit frame.  `samples` is 4 sequences of n post-decimation codes.

    Emits a legacy version 1 frame; v3 uses :func:`encode_event`.
    """
    if len(samples) != LEGACY_CHANNELS:
        raise ValueError(f"need {LEGACY_CHANNELS} channels")
    n = len(samples[0])
    if any(len(ch) != n for ch in samples):
        raise ValueError("channels must have equal length")
    if n not in VALID_N:
        raise ValueError(f"n must be one of {VALID_N}")
    if decim not in VALID_DECIM or n * decim != WINDOW:
        raise ValueError(f"n * decim must equal {WINDOW}")

    if peak is None:
        peak = tuple(max(abs(v - MID) for v in ch) for ch in samples)
    if clip_n is None:
        clip_n = tuple(sum(1 for v in ch if v >= 4092 or v <= 3) for ch in samples)
    if clip_first is None:
        clip_first = tuple(0xFFFF for _ in range(LEGACY_CHANNELS))

    header = _HIT_HDR.pack(MAGIC_HIT, LEGACY_VERSION, flags, seq, start, n, decim)
    stats = b"".join(
        struct.pack("<3H", peak[ch], clip_n[ch], clip_first[ch])
        for ch in range(LEGACY_CHANNELS)
    )
    payload = struct.pack(
        f"<{LEGACY_CHANNELS * n}H", *(value for ch in samples for value in ch)
    )
    return header + stats + payload


def encode_event(
    *,
    seq: int = 0,
    start: int = 0,
    flags: int = 0,
    zone: int = 0xFF,
    iterations: int = 0,
    residual_mm: int = 0xFFFF,
    x_mm: int = 0,
    y_mm: int = 0,
    radius_mm: int = 0,
    peak: tuple[int, ...] = (0, 0, 0, 0, 0),
    onset: tuple[int | None, ...] = (0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF),
    tdoa: tuple[int, ...] = (0, 0, 0, 0, 0),
    reserved: int = 0,
    samples=None,
    decim: int = 2,
) -> bytes:
    """Build a version 3 54-byte hit event.

    `onset` may contain ``0xFFFF`` or ``None`` for a channel that never
    crossed.  `peak`, `onset` and `tdoa` must each have one entry per captured
    channel (five).  `reserved` carries the centre channel's half-wave width in
    1/8 sample units (0 = not measured).  Pass `samples` to append the optional
    debug waveform tail.
    """
    for name, values in (("peak", peak), ("onset", onset), ("tdoa", tdoa)):
        if len(values) != CHANNELS:
            raise ValueError(f"{name} needs {CHANNELS} entries")
    if not -0x8000 <= x_mm <= 0x7FFF or not -0x8000 <= y_mm <= 0x7FFF:
        raise ValueError("x_mm/y_mm must fit in int16")
    if not all(-0x8000 <= value <= 0x7FFF for value in tdoa):
        raise ValueError("tdoa values must fit in int16")

    n = 0
    if samples is not None:
        if len(samples) != CHANNELS:
            raise ValueError(f"need {CHANNELS} channels")
        n = len(samples[0])
        if any(len(ch) != n for ch in samples):
            raise ValueError("channels must have equal length")
        if decim not in VALID_DECIM or n * decim != WINDOW:
            raise ValueError(f"n * decim must equal {WINDOW}")
        flags |= WAVE_FLAG

    onset_raw = tuple(0xFFFF if value is None else value for value in onset)
    event = _EVENT.pack(
        MAGIC_HIT,
        VERSION,
        flags,
        seq,
        start,
        zone,
        iterations,
        residual_mm,
        x_mm,
        y_mm,
        radius_mm,
        reserved,
        *peak,
        *onset_raw,
        *tdoa,
    )
    if samples is None:
        return event

    payload = struct.pack(
        f"<{CHANNELS * n}H", *(value for ch in samples for value in ch)
    )
    return event + struct.pack("<H", decim) + payload


def encode_params(params: DeviceParams) -> bytes:
    """Build a ``DP`` version 1 params frame from a :class:`DeviceParams`."""
    if not 1 <= params.divisions <= 32:
        raise ValueError("divisions must be 1..32")
    if not 0 <= params.note_base <= 127:
        raise ValueError("note base must be 0..127")
    if not 1 <= params.channel <= 16:
        raise ValueError("channel must be 1..16")
    if params.head_radius_mm < 0 or params.zone_width_mm < 0:
        raise ValueError("geometry must be non-negative")

    return _PARAMS.pack(
        MAGIC_PARAMS,
        PARAMS_VERSION,
        params.flags(),
        params.divisions,
        params.note_base,
        params.channel,
        params.reserved & 0xFF,
        int(round(params.head_radius_mm * 10.0)),
        int(round(params.zone_width_mm * 100.0)),
    )


def encode_tuning(frame: TuningFrame) -> bytes:
    """Build a ``DT`` version 1 tuning frame from a :class:`TuningFrame`.

    Mostly a test/loopback helper: fixed-point fields are quantised exactly as
    the firmware does (mm/s, samples and mm to 0.1; gains are raw Q8).
    """
    if len(frame.onset_offsets) != CHANNELS:
        raise ValueError(f"onset_offsets needs {CHANNELS} entries")
    if len(frame.gains_q8) != CHANNELS:
        raise ValueError(f"gains_q8 needs {CHANNELS} entries")
    if len(frame.sensor_x_mm) != TDOA_CHANNELS or len(frame.sensor_y_mm) != TDOA_CHANNELS:
        raise ValueError(f"sensor_x_mm/sensor_y_mm need {TDOA_CHANNELS} entries")

    def tenths(value: float) -> int:
        return int(round(float(value) * 10.0))

    return _TUNING.pack(
        MAGIC_TUNING,
        frame.version,
        frame.flags,
        int(round(float(frame.speed_mm_s) * 10.0)) & 0xFFFFFFFF,
        *(tenths(value) for value in frame.onset_offsets),
        *(int(value) for value in frame.gains_q8),
        *(tenths(value) for value in frame.sensor_x_mm),
        *(tenths(value) for value in frame.sensor_y_mm),
        frame.map & 0xFF,
        frame.divisions & 0xFF,
        frame.note_base & 0xFF,
        frame.midi_channel & 0xFF,
        int(bool(frame.midi_enable)),
        frame.reserved & 0xFF,
    )


def encode_status(
    *,
    written: int = 0,
    dropped: int = 0,
    adc_errors: int = 0,
    missed: int = 0,
    sent: int = 0,
    frames_dropped: int = 0,
) -> bytes:
    return _STATUS.pack(
        MAGIC_STATUS,
        VERSION,
        0,
        written,
        dropped,
        adc_errors,
        missed,
        sent,
        frames_dropped,
    )


def encode_wave(
    samples,
    *,
    seq: int = 0,
    start: int = 0,
    decim: int = 32,
) -> bytes:
    """Build a live wave frame.  `samples` is 4 sequences of n codes.

    Emits a legacy version 1 frame, the only wave layout on the wire.
    """
    if len(samples) != LEGACY_CHANNELS:
        raise ValueError(f"need {LEGACY_CHANNELS} channels")
    n = len(samples[0])
    if any(len(ch) != n for ch in samples):
        raise ValueError("channels must have equal length")
    if not 1 <= n <= 1024:
        raise ValueError("n out of range")
    if not 1 <= decim <= 256:
        raise ValueError("decim out of range")

    header = _HIT_HDR.pack(MAGIC_WAVE, LEGACY_VERSION, 0, seq, start, n, decim)
    payload = struct.pack(
        f"<{LEGACY_CHANNELS * n}H", *(value for ch in samples for value in ch)
    )
    return header + payload


def encode_stream(
    samples,
    *,
    seq: int = 0,
    start: int = 0,
    decim: int = 64,
) -> bytes:
    """Build a DW version 2 streaming frame; `samples` is 5 sequences of n."""
    if len(samples) != CHANNELS:
        raise ValueError(f"need {CHANNELS} channels")
    n = len(samples[0])
    if any(len(ch) != n for ch in samples):
        raise ValueError("channels must have equal length")
    if not 1 <= n <= 1024:
        raise ValueError("n out of range")
    if not 1 <= decim <= 256:
        raise ValueError("decim out of range")

    header = _HIT_HDR.pack(MAGIC_WAVE, 2, 0, seq, start, n, decim)
    payload = struct.pack(
        f"<{CHANNELS * n}H", *(value for ch in samples for value in ch)
    )
    return header + payload


# --------------------------------------------------------------------------
# CDC command formatting
#
# The firmware drains newline-terminated ASCII commands from the CDC OUT
# endpoint.  These helpers are the single place that spells them, so the UI and
# the tests cannot drift from the parser's expectations.


def encode_command(command: str) -> bytes:
    """Encode one ASCII command as a newline-terminated ASCII byte string."""
    text = command.strip()
    if not text or "\n" in text or "\r" in text:
        raise ValueError("command must be a single non-empty line")
    return (text + "\n").encode("ascii")


def cmd_get_params() -> bytes:
    return encode_command("GET PARAMS")


def cmd_stream_on(decim: int = 100) -> bytes:
    """Start the low-rate debug feed (DW version 2)."""
    if not 50 <= decim <= 255:
        raise ValueError("stream decimation must be 50..255")
    return encode_command(f"STREAM ON {decim}")


def cmd_stream_off() -> bytes:
    return encode_command("STREAM OFF")


def encode_get_tuning() -> bytes:
    """Command that makes the firmware emit one ``DT`` tuning frame."""
    return encode_command("GET TUNING")


def cmd_get_tuning() -> bytes:
    return encode_get_tuning()


def encode_detector(frame: DetectorFrame) -> bytes:
    """Build a ``DX`` version 2 detector frame (test/loopback helper)."""
    return _DETECTOR.pack(
        MAGIC_DETECTOR,
        frame.version,
        frame.flags,
        int(round(float(frame.noise_sigma) * 1000.0)) & 0xFFFFFFFF,
        int(round(float(frame.noise_floor_min) * 100.0)) & 0xFFFFFFFF,
        frame.trig_margin & 0xFFFF,
        frame.onset_edge & 0xFFFF,
        frame.holdoff_samples & 0xFFFFFFFF,
        frame.min_amp & 0xFFFF,
        frame.min_peak & 0xFFFF,
    )


def encode_get_detector() -> bytes:
    """Command that makes the firmware emit one ``DX`` detector frame."""
    return encode_command("GET DETECTOR")


def cmd_get_detector() -> bytes:
    return encode_get_detector()


def encode_direction(frame: DirectionFrame) -> bytes:
    """Build a ``DY`` version 1 direction-scale frame (test/loopback helper)."""
    scales = tuple(int(value) for value in frame.scales_q8)
    if len(scales) != len(DIRECTION_SECTORS):
        raise ValueError(f"scales_q8 needs {len(DIRECTION_SECTORS)} entries")
    return _DIRECTION.pack(
        MAGIC_DIRECTION,
        frame.version,
        frame.flags,
        *(value & 0xFFFF for value in scales),
    )


def encode_latency(frame: LatencyFrame) -> bytes:
    """Build a ``DL`` version 3 latency frame (test/loopback helper)."""
    return _LATENCY.pack(
        MAGIC_LATENCY,
        frame.version,
        frame.flags,
        frame.start & 0xFFFFFFFF,
        frame.trigger_sample & 0xFFFFFFFF,
        frame.trigger_us & 0xFFFFFFFF,
        frame.note_us & 0xFFFFFFFF,
        frame.latency_us & 0xFFFFFFFF,
        frame.note_sample & 0xFFFFFFFF,
        frame.midi_us & 0xFFFFFFFF,
        frame.note & 0xFF,
        frame.velocity & 0xFF,
        frame.zone & 0xFF,
        frame.channel & 0xFF,
        frame.perim_count & 0xFF,
    )


def encode_zone_radii(frame: ZoneRadiiFrame) -> bytes:
    """Build a ``DZ`` version 1 custom-radial-boundary frame (test helper)."""
    values = tuple(int(value) for value in frame.radii_mm10)
    if len(values) != 32:
        raise ValueError("radii_mm10 needs 32 entries")
    return _ZONE_RADII.pack(
        MAGIC_ZONE_RADII,
        frame.version,
        frame.flags,
        frame.divisions & 0xFF,
        frame.count & 0xFF,
        *(value & 0xFFFF for value in values),
    )


def encode_get_direction() -> bytes:
    """Command that makes the firmware emit one ``DY`` direction frame."""
    return encode_command("GET DIRSCALE")


def cmd_get_zone_radii() -> bytes:
    return encode_command("GET ZRADII")


def cmd_set_zone_radii(radii_mm) -> bytes:
    """Set custom radial boundaries; the last zone extends to the rim."""
    values = [float(value) for value in radii_mm]
    if not 1 <= len(values) <= 31:
        raise ValueError("need 1..31 radial boundaries")
    if any(value <= 0.0 for value in values):
        raise ValueError("radii must be positive")
    if any(b <= a for a, b in zip(values, values[1:])):
        raise ValueError("radii must be strictly increasing")
    fields = " ".join(f"{value:.1f}" for value in values)
    return encode_command(f"SET ZRADII {fields}")


def cmd_get_direction() -> bytes:
    return encode_get_direction()


def cmd_set_direction_scale(direction: str, factor: float) -> bytes:
    name = direction.strip().upper()
    if name not in DIRECTION_SECTORS:
        raise ValueError("direction must be E, NE, N, NW, W, SW, S, or SE")
    value = float(factor)
    if not 0.25 <= value <= 4.0:
        raise ValueError("direction scale must be 0.25..4.0")
    return encode_command(f"SET DIRSCALE {name} {value:.6f}")


def cmd_set_map(mode: str) -> bytes:
    mode = mode.strip().upper()
    if mode not in ("RADIAL", "LINEAR", "SLICES"):
        raise ValueError("mapping must be RADIAL, LINEAR, or SLICES")
    return encode_command(f"SET MAP {mode}")


def cmd_set_divisions(divisions: int) -> bytes:
    if not 1 <= int(divisions) <= 32:
        raise ValueError("divisions must be 1..32")
    return encode_command(f"SET DIV {int(divisions)}")


def cmd_set_note(note: int) -> bytes:
    if not 0 <= int(note) <= 127:
        raise ValueError("note base must be 0..127")
    return encode_command(f"SET NOTE {int(note)}")


def cmd_set_channel(channel: int) -> bytes:
    if not 1 <= int(channel) <= 16:
        raise ValueError("channel must be 1..16")
    return encode_command(f"SET CHAN {int(channel)}")


def cmd_set_midi(enabled: bool) -> bytes:
    return encode_command("SET MIDI " + ("ON" if enabled else "OFF"))

