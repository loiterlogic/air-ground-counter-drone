"""Sequential ROS 2 MCAP reading, including unindexed bags and real send time on Jazzy."""
from __future__ import annotations

import ctypes
from ctypes.util import find_library
from dataclasses import dataclass
from functools import lru_cache
from io import BytesIO
from pathlib import Path
import re
import struct
from typing import Any, BinaryIO, Iterable, Iterator
import zlib

import yaml

_WALL_EPOCH_MIN_NS = 1_000_000_000_000_000_000
_MAGIC = b'\x89MCAP0\r\n'
_MAX_RECORD_BYTES = 128 * 1024 * 1024


class DecodeUnavailable(RuntimeError):
    """No reliable ROS MCAP sequence can be decoded."""


@dataclass(frozen=True, slots=True)
class RawMessage:
    topic: str
    type_name: str
    data: bytes
    log_time_ns: int
    publish_time_ns: int | None


@dataclass(frozen=True, slots=True)
class DecodedMessage(RawMessage):
    msg: Any


def mcap_paths(bag: str | Path) -> list[Path]:
    """Follow metadata split order, with numeric file-order fallback for bare directories."""
    root = Path(bag).resolve()
    if root.is_file() and root.suffix == '.mcap':
        return [root]
    if not root.is_dir():
        raise DecodeUnavailable(f'no MCAP bag at {root}')
    meta = root / 'metadata.yaml'
    if meta.is_file():
        try:
            info = yaml.safe_load(meta.read_text(encoding='utf-8'))['rosbag2_bagfile_information']
            names = info['relative_file_paths']
            if not isinstance(names, list):
                raise ValueError('relative_file_paths is not a list')
            if info.get('storage_identifier') not in ('mcap', None):
                raise ValueError('not an MCAP bag')
            if info.get('compression_mode') not in (None, '', 'none'):
                raise ValueError('external rosbag2 compression is not MCAP chunk compression')
            files = [(root / name).resolve() for name in names]
            if len(set(files)) != len(files) or any(
                not p.is_relative_to(root) or p.suffix != '.mcap' or not p.is_file() for p in files
            ):
                raise ValueError('metadata points to invalid or missing MCAP segments')
        except (OSError, LookupError, TypeError, AttributeError, ValueError, yaml.YAMLError) as exc:
            raise DecodeUnavailable(f'invalid MCAP metadata at {meta}: {exc}') from exc
    else:
        def order(path: Path) -> tuple[int, str]:
            number = re.search(r'_(\d+)$', path.stem)
            return (int(number[1]) if number else -1, path.name)
        files = sorted(root.glob('*.mcap'), key=order)
    if not files:
        raise DecodeUnavailable(f'no MCAP segments at {root}')
    return files


class _ShortRead(ValueError):
    pass


def _exact(stream: BinaryIO, n: int) -> bytes:
    if not 0 <= n <= _MAX_RECORD_BYTES:
        raise ValueError('MCAP record or chunk exceeds analysis limit')
    value = stream.read(n)
    if len(value) != n:
        raise _ShortRead('truncated MCAP record')
    return value


def _string(stream: BinaryIO) -> str:
    length, = struct.unpack('<I', _exact(stream, 4))
    return _exact(stream, length).decode('utf-8')


@lru_cache(maxsize=1)
def _zstd():
    lib = ctypes.CDLL(find_library('zstd') or 'libzstd.so.1')
    lib.ZSTD_decompress.argtypes = [ctypes.c_void_p, ctypes.c_size_t, ctypes.c_char_p, ctypes.c_size_t]
    lib.ZSTD_decompress.restype = ctypes.c_size_t
    lib.ZSTD_isError.argtypes = [ctypes.c_size_t]
    lib.ZSTD_isError.restype = ctypes.c_uint
    return lib


def _decompress(kind: str, data: bytes, size: int) -> bytes:
    if not 0 <= size <= _MAX_RECORD_BYTES:
        raise ValueError('MCAP chunk exceeds analysis limit')
    if kind == 'zstd':
        lib = _zstd()
        buf = ctypes.create_string_buffer(size)
        actual = lib.ZSTD_decompress(buf, size, data, len(data))
        if lib.ZSTD_isError(actual) or actual != size:
            raise ValueError('invalid MCAP zstd chunk')
        return buf.raw
    if kind == 'lz4':
        from lz4.frame import LZ4FrameDecompressor
        decoder = LZ4FrameDecompressor()
        data = decoder.decompress(data, max_length=size + 1)
        if not decoder.eof or decoder.unused_data:
            raise ValueError('invalid MCAP lz4 chunk')
    elif kind:
        raise ValueError(f'unsupported MCAP chunk compression {kind}')
    if len(data) != size:
        raise ValueError('invalid MCAP chunk length')
    return data


def _mcap_rows(path: Path, topics: set[str] | None, *, recover_tail: bool,
               include_publish_time: bool) -> Iterator[RawMessage]:
    """Walk complete records in file order; only physical EOF in the final segment is recoverable."""
    schemas: dict[int, str] = {}
    channels: dict[int, tuple[str, str, int]] = {}

    def remember(table, key, value, name):
        if key in table and table[key] != value:
            raise ValueError(f'conflicting MCAP {name} id {key}')
        table[key] = value

    def rows(opcode: int, body: bytes, *, chunk: bool = False):
        if opcode == 3:  # Schema
            schema_id, = struct.unpack_from('<H', body)
            fields = BytesIO(body[2:])
            name, _encoding = _string(fields), _string(fields)
            data_length, = struct.unpack('<I', _exact(fields, 4))
            if fields.tell() + data_length != len(body) - 2 or schema_id == 0:
                raise ValueError('invalid MCAP schema')
            remember(schemas, schema_id, name, 'schema')
        elif opcode == 4:  # Channel
            channel_id, schema_id = struct.unpack_from('<HH', body)
            fields = BytesIO(body[4:])
            topic, encoding = _string(fields), _string(fields)
            metadata_len, = struct.unpack('<I', _exact(fields, 4))
            if fields.tell() + metadata_len != len(body) - 4 or (schema_id and schema_id not in schemas):
                raise ValueError('invalid MCAP channel metadata or schema reference')
            metadata_end = fields.tell() + metadata_len
            while fields.tell() < metadata_end:
                _string(fields)
                _string(fields)
            remember(channels, channel_id, (topic, encoding, schema_id), 'channel')
        elif opcode == 5:  # Message
            channel_id, _sequence, log_ns, send_ns = struct.unpack_from('<HIQQ', body)
            topic, encoding, schema_id = channels[channel_id]
            if topics is None or topic in topics:
                if encoding != 'cdr' or not schema_id:
                    raise ValueError(f'{topic}: no ROS CDR schema')
                yield RawMessage(topic, schemas[schema_id], body[22:], log_ns,
                                 _trusted_send_ns(send_ns, log_ns) if include_publish_time else None)
        elif opcode == 6 and not chunk:
            _first, _last, size, crc = struct.unpack_from('<QQQI', body)
            packed = BytesIO(body[28:])
            kind = _string(packed)
            packed_size, = struct.unpack('<Q', _exact(packed, 8))
            if packed_size != len(body) - 28 - packed.tell():
                raise ValueError('invalid MCAP chunk size')
            data = _decompress(kind, _exact(packed, packed_size), size)
            if crc and zlib.crc32(data) != crc:
                raise ValueError('MCAP chunk CRC mismatch')
            inner = BytesIO(data)
            while inner.tell() < len(data):
                try:
                    sub_opcode, size = struct.unpack('<BQ', _exact(inner, 9))
                    if sub_opcode not in (3, 4, 5):
                        raise ValueError(f'invalid MCAP chunk opcode {sub_opcode}')
                    yield from rows(sub_opcode, _exact(inner, size), chunk=True)
                except _ShortRead as exc:
                    raise ValueError('truncated record inside chunk') from exc

    with path.open('rb') as stream:
        magic = _exact(stream, len(_MAGIC))
        if magic != _MAGIC:
            raise ValueError('invalid MCAP magic')
        # A recognizable intact footer rules out tail recovery when an earlier bad
        # length consumes the rest of the file. Only read fixed framing, not an index.
        size = stream.seek(0, 2)
        footer_size = 29 + len(_MAGIC)
        if size >= len(_MAGIC) + footer_size:
            stream.seek(-footer_size, 2)
            footer = stream.read(footer_size)
            if footer[:9] == struct.pack('<BQ', 2, 20) and footer[-len(_MAGIC):] == _MAGIC:
                recover_tail = False
        stream.seek(len(_MAGIC))
        data_crc, summary_crc = zlib.crc32(magic), 0
        data_end = None
        first = True
        while True:
            offset = stream.tell()
            try:
                record_header = _exact(stream, 9)
                opcode, length = struct.unpack('<BQ', record_header)
                if first and opcode != 1:
                    raise ValueError('MCAP Header must be first')
                if opcode == 0 or (not first and opcode == 1):
                    raise ValueError(f'invalid MCAP opcode {opcode}')
                if opcode in (2, 15) and length != {2: 20, 15: 4}[opcode]:
                    raise ValueError('invalid MCAP Footer or DataEnd length')
                if ((data_end is None and opcode in (2, 8, 10, 11, 13, 14))
                        or (data_end is not None and opcode in (1, 5, 6, 7, 9, 12, 15))):
                    raise ValueError(f'MCAP opcode {opcode} in wrong section')
                body = _exact(stream, length)
            except _ShortRead:
                if recover_tail and not first:
                    return
                raise ValueError('incomplete MCAP Header' if first else 'incomplete non-final or finalized MCAP segment')
            if first:
                fields = BytesIO(body)
                _string(fields), _string(fields)  # profile, library
                if fields.tell() != len(body):
                    raise ValueError('invalid MCAP Header length')
                first = False
            if opcode == 15:
                crc, = struct.unpack('<I', body)
                if crc and data_crc != crc:
                    raise ValueError('MCAP data section CRC mismatch')
                data_end = stream.tell()
            elif opcode == 2:
                summary_start, offsets_start, crc = struct.unpack('<QQI', body)
                if summary_start != (data_end if data_end != offset else 0) or (
                    offsets_start and not data_end <= offsets_start < offset
                ):
                    raise ValueError('invalid MCAP summary offsets')
                if crc and zlib.crc32(body[:16], zlib.crc32(record_header, summary_crc)) != crc:
                    raise ValueError('MCAP summary CRC mismatch')
                trailer = stream.read(len(_MAGIC))
                if trailer != _MAGIC and not (recover_tail and _MAGIC.startswith(trailer)):
                    raise ValueError('invalid or incomplete MCAP trailing magic')
                if stream.read(1):
                    raise ValueError('unexpected bytes after MCAP footer')
                return
            elif data_end is None:
                data_crc = zlib.crc32(body, zlib.crc32(record_header, data_crc))
                yield from rows(opcode, body)
            else:
                summary_crc = zlib.crc32(body, zlib.crc32(record_header, summary_crc))


def _trusted_send_ns(send_ns: int, log_ns: int) -> int | None:
    # Zero, simulation-relative times and storage's receive-time fallback are not wall send evidence.
    if type(send_ns) is not int or send_ns < _WALL_EPOCH_MIN_NS or send_ns == log_ns:
        return None
    if log_ns >= _WALL_EPOCH_MIN_NS and send_ns > log_ns:
        return None
    return send_ns


def iter_raw_messages(bag: str | Path, topics: Iterable[str] | None = None, *,
                      start_ns: int | None = None, end_ns: int | None = None,
                      include_publish_time: bool = True) -> Iterator[RawMessage]:
    """Yield CDR in segment/file order, with an optional inclusive log-time window.

    `log_time_ns` is the recorder's clock, not necessarily wall time. `publish_time_ns`
    is optional RMW wall-clock evidence, never synthesized from `log_time_ns`.
    """
    paths = mcap_paths(bag)
    requested = None if topics is None else set(topics)
    if requested == set():
        return
    for path in paths:
        try:
            for row in _mcap_rows(path, requested, recover_tail=path == paths[-1],
                                  include_publish_time=include_publish_time):
                if ((start_ns is None or start_ns <= row.log_time_ns)
                        and (end_ns is None or row.log_time_ns <= end_ns)):
                    yield row
        except (RuntimeError, KeyError, ValueError, OSError, ImportError, struct.error) as exc:
            raise DecodeUnavailable(f'cannot read MCAP segment {path}: {exc}') from exc


def iter_decoded_messages(bag: str | Path, topics: Iterable[str] | None = None, *,
                          start_ns: int | None = None, end_ns: int | None = None,
                          include_publish_time: bool = True,
                          unavailable_topics: dict[str, str] | None = None) -> Iterator[DecodedMessage]:
    """As `iter_raw_messages`, with `.msg` deserialized using installed ROS types.

    By default a decode failure aborts the sequence. Optional `unavailable_topics`
    isolates and reports topics whose ROS type is unavailable; malformed payloads
    are still a hard failure rather than silently dropping evidence.
    """
    try:
        from rclpy.serialization import deserialize_message
        from rosidl_runtime_py.utilities import get_message
    except (ImportError, OSError) as exc:
        raise DecodeUnavailable(f'ROS message decoding unavailable: {exc}') from exc
    types: dict[str, Any] = {}
    missing_types: dict[str, str] = {}
    for row in iter_raw_messages(bag, topics, start_ns=start_ns, end_ns=end_ns,
                                 include_publish_time=include_publish_time):
        if row.type_name not in types and row.type_name not in missing_types:
            try:
                types[row.type_name] = get_message(row.type_name)
            except Exception as exc:
                if unavailable_topics is None:
                    raise DecodeUnavailable(f'cannot load {row.topic} ({row.type_name}): {exc}') from exc
                missing_types[row.type_name] = f'{row.type_name} unavailable: {exc}'
        if row.type_name in missing_types:
            unavailable_topics[row.topic] = missing_types[row.type_name]
            continue
        try:
            msg = deserialize_message(row.data, types[row.type_name])
        except Exception as exc:
            raise DecodeUnavailable(f'cannot deserialize {row.topic} ({row.type_name}): {exc}') from exc
        yield DecodedMessage(row.topic, row.type_name, row.data, row.log_time_ns, row.publish_time_ns, msg)
