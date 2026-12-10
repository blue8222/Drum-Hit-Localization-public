"""Wire protocol for the drum-hit USB CDC stream.

Mirrors Core/Inc/usb_stream.h and Core/Inc/buf.h:

  'DH' hit event    version 2: fixed 48-byte solver fix, optionally followed by
                    a waveform tail when flag bit 5 (WAVE_FLAG) is set:
                      off 48: u16 decim
                      off 50: 4 * n u16 samples, channel major (n = WINDOW/decim)
  'DH' hit frame    version 1: 40-byte header + 4 * n u16 samples, channel major
  'DW' wave frame   version 1: 16-byte header + 4 * n u16 samples
  'DS' status frame 28 bytes of u32 counters, sent once per second

All multi-byte fields are little endian.  The parser tolerates arbitrary
read sizes and starting in the middle of a frame.  Version 1 hit and wave
frames are still decoded so archived `--record` sessions remain readable.
"""

from __future__ import annotations

import struct
from dataclasses import dataclass

VID = 0x0483
PID = 0x5740
PRODUCT = "STM32 Virtual ComPort"

FS_HZ = 100_000
MID = 2048
VREF = 3.3
ADC_FULL_SCALE = 4096

CHANNELS = 4
WINDOW = 1024
VERSION = 2
LEGACY_VERSION = 1

HIT_EVENT_LEN = 48
HIT_HDR = 40
WAVE_HDR = 16
STATUS_LEN = 28

# flag bits in a v2 hit event
CLIP_FLAGS = 0x0F
INVALID_FLAG = 1 << 4
WAVE_FLAG = 1 << 5

VALID_DECIM = (1, 2, 4, 8)
VALID_N = tuple(WINDOW // decim for decim in VALID_DECIM)

MAGIC_HIT = b"DH"
MAGIC_WAVE = b"DW"
MAGIC_STATUS = b"DS"

_EVENT = struct.Struct("<2sBBIIBBHhhHH4H4H4h")
_HIT_HDR = struct.Struct("<2sBBIIHH")
_STATS = struct.Struct("<12H")
_STATUS = struct.Struct("<2sBB6I")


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
    reserved: int = 0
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
        return tuple(ch for ch in range(CHANNELS) if self.flags & (1 << ch))

    @property
    def solver_invalid(self) -> bool:
        return bool(self.flags & INVALID_FLAG)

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

    def feed(self, data: bytes) -> list[HitFrame | WaveFrame | StatusFrame]:
        self._buf.extend(data)
        frames: list[HitFrame | WaveFrame | StatusFrame] = []
        while True:
            frame = self._next()
            if frame is None:
                return frames
            frames.append(frame)

    def _discard(self, count: int) -> None:
        del self._buf[:count]
        self.resync_bytes += count

    def _next(self) -> HitFrame | WaveFrame | StatusFrame | None:
        buf = self._buf
        while True:
            if len(buf) < 4:
                return None
            if (
                buf[0] != 0x44
                or buf[1] not in (0x48, 0x53, 0x57)
                or buf[2] not in (LEGACY_VERSION, VERSION)
            ):
                self._discard(1)
                continue

            version = buf[2]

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
                # Nothing emits a v2 wave frame; only the legacy layout exists.
                if version != LEGACY_VERSION:
                    self._discard(1)
                    continue
                if len(buf) < WAVE_HDR:
                    return None
                _, _, _, seq, start, n, decim = _HIT_HDR.unpack_from(buf)
                if n == 0 or decim == 0 or n > 1024 or decim > 256 or n * decim > 65536:
                    self._discard(1)
                    continue

                length = WAVE_HDR + CHANNELS * n * 2
                if len(buf) < length:
                    return None

                flat = struct.unpack_from(f"<{CHANNELS * n}H", buf, WAVE_HDR)
                samples = tuple(
                    tuple(flat[ch * n : (ch + 1) * n]) for ch in range(CHANNELS)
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

            if version == VERSION:
                if len(buf) < HIT_EVENT_LEN:
                    return None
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
                    p0,
                    p1,
                    p2,
                    p3,
                    o0,
                    o1,
                    o2,
                    o3,
                    t0,
                    t1,
                    t2,
                    t3,
                ) = _EVENT.unpack_from(buf)
                onset = tuple(
                    None if value == 0xFFFF else value
                    for value in (o0, o1, o2, o3)
                )

                samples = None
                n = 0
                decim = 0
                length = HIT_EVENT_LEN
                if flags & WAVE_FLAG:
                    # Optional waveform tail: u16 decim then channel-major data.
                    if len(buf) < HIT_EVENT_LEN + 2:
                        return None
                    (decim,) = struct.unpack_from("<H", buf, HIT_EVENT_LEN)
                    if decim < 1 or decim > 256 or WINDOW % decim != 0:
                        self._discard(1)
                        continue
                    n = WINDOW // decim
                    length = HIT_EVENT_LEN + 2 + CHANNELS * n * 2
                    if len(buf) < length:
                        return None
                    flat = struct.unpack_from(
                        f"<{CHANNELS * n}H", buf, HIT_EVENT_LEN + 2
                    )
                    samples = tuple(
                        tuple(flat[ch * n : (ch + 1) * n])
                        for ch in range(CHANNELS)
                    )

                del buf[:length]
                return HitFrame(
                    seq=seq,
                    start=start,
                    flags=flags,
                    n=n,
                    decim=decim,
                    peak=(p0, p1, p2, p3),
                    clip_n=tuple(
                        1 if flags & (1 << ch) else 0 for ch in range(CHANNELS)
                    ),
                    clip_first=tuple(0xFFFF for _ in range(CHANNELS)),
                    samples=samples,
                    start_unwrapped=self._unwrap(seq, start),
                    zone=zone,
                    iterations=iterations,
                    residual_mm=residual_mm,
                    x_mm=x_mm,
                    y_mm=y_mm,
                    radius_mm=radius_mm,
                    onset=onset,
                    tdoa=(t0, t1, t2, t3),
                    reserved=reserved,
                    version=VERSION,
                )

            # Legacy version 1 hit frame: 40-byte header + waveform payload.
            if len(buf) < HIT_HDR:
                return None
            _, _, flags, seq, start, n, decim = _HIT_HDR.unpack_from(buf)
            if n not in VALID_N or decim not in VALID_DECIM or n * decim != WINDOW:
                self._discard(1)
                continue

            length = HIT_HDR + CHANNELS * n * 2
            if len(buf) < length:
                return None

            flat = struct.unpack_from(f"<{CHANNELS * n}H", buf, HIT_HDR)
            samples = tuple(
                tuple(flat[ch * n : (ch + 1) * n]) for ch in range(CHANNELS)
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

    Emits a legacy version 1 frame; v2 uses :func:`encode_event`.
    """
    if len(samples) != CHANNELS:
        raise ValueError(f"need {CHANNELS} channels")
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
        clip_first = tuple(0xFFFF for _ in range(CHANNELS))

    header = _HIT_HDR.pack(MAGIC_HIT, LEGACY_VERSION, flags, seq, start, n, decim)
    stats = b"".join(
        struct.pack("<3H", peak[ch], clip_n[ch], clip_first[ch])
        for ch in range(CHANNELS)
    )
    payload = struct.pack(
        f"<{CHANNELS * n}H", *(value for ch in samples for value in ch)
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
    peak: tuple[int, ...] = (0, 0, 0, 0),
    onset: tuple[int | None, ...] = (0xFFFF, 0xFFFF, 0xFFFF, 0xFFFF),
    tdoa: tuple[int, ...] = (0, 0, 0, 0),
    reserved: int = 0,
    wave=None,
    decim: int = 4,
) -> bytes:
    """Build a version 2 48-byte hit event, optionally with a waveform tail.

    `onset` may contain ``0xFFFF`` or ``None`` for a channel that never
    crossed.  `peak`, `onset` and `tdoa` must each have one entry per channel.
    When `wave` is given it must be `CHANNELS` equal-length sequences with
    ``len(wave[0]) * decim == WINDOW``; the event then carries a channel-major
    sample tail and sets :data:`WAVE_FLAG` automatically.
    """
    for name, values in (("peak", peak), ("onset", onset), ("tdoa", tdoa)):
        if len(values) != CHANNELS:
            raise ValueError(f"{name} needs {CHANNELS} entries")
    if not -0x8000 <= x_mm <= 0x7FFF or not -0x8000 <= y_mm <= 0x7FFF:
        raise ValueError("x_mm/y_mm must fit in int16")
    if not all(-0x8000 <= value <= 0x7FFF for value in tdoa):
        raise ValueError("tdoa values must fit in int16")

    n = 0
    if wave is not None:
        if len(wave) != CHANNELS:
            raise ValueError(f"wave needs {CHANNELS} channels")
        n = len(wave[0])
        if any(len(ch) != n for ch in wave):
            raise ValueError("wave channels must have equal length")
        if not 1 <= decim <= 256:
            raise ValueError("decim out of range")
        if n * decim != WINDOW:
            raise ValueError(f"n * decim must equal {WINDOW}")
        flags |= WAVE_FLAG

    onset_raw = tuple(0xFFFF if value is None else value for value in onset)
    blob = _EVENT.pack(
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
    if wave is None:
        return blob

    payload = struct.pack(
        f"<{CHANNELS * n}H", *(value for ch in wave for value in ch)
    )
    return blob + struct.pack("<H", decim) + payload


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
    if len(samples) != CHANNELS:
        raise ValueError(f"need {CHANNELS} channels")
    n = len(samples[0])
    if any(len(ch) != n for ch in samples):
        raise ValueError("channels must have equal length")
    if not 1 <= n <= 1024:
        raise ValueError("n out of range")
    if not 1 <= decim <= 256:
        raise ValueError("decim out of range")

    header = _HIT_HDR.pack(MAGIC_WAVE, LEGACY_VERSION, 0, seq, start, n, decim)
    payload = struct.pack(
        f"<{CHANNELS * n}H", *(value for ch in samples for value in ch)
    )
    return header + payload
