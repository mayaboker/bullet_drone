"""JPEG-over-ZMQ image transport — no shared memory required."""
from io import BytesIO
import json
import re
import struct
import time
from uuid import uuid4

from .shm import topic_prefix, _layout, ENCODINGS, MAX_METADATA_BYTES, MAX_TOPIC_BYTES

MAX_JPEG_MESSAGE_BYTES = 512 * 1024
JPEG_DEFAULT_QUALITY = 80

_JPEG_BASE = {'version', 'session', 'width', 'height', 'encoding',
              'step', 'bytes', 'sequence', 'capture_ns', 'transport', 'jpeg_bytes'}
_JPEG_POSE_EXTRA = {'header', 'drone_id'}
_JPEG_HOST_EXTRA = {'header', 'drone_id', 'host_capture_ns'}


def _reject_constant(value):
    raise ValueError(f'invalid JSON constant: {value}')


def validate_jpeg_descriptor(metadata):
    if not isinstance(metadata, dict):
        raise ValueError('invalid JPEG descriptor')
    extra = set(metadata) - _JPEG_BASE
    if extra and extra != _JPEG_POSE_EXTRA and extra != _JPEG_HOST_EXTRA:
        raise ValueError('invalid JPEG descriptor fields')
    for key in ('version', 'width', 'height', 'step', 'bytes', 'sequence', 'capture_ns', 'jpeg_bytes'):
        if type(metadata[key]) is not int:
            raise ValueError(f'{key} must be an integer')
    if metadata['version'] != 4:
        raise ValueError('JPEG transport requires descriptor version 4')
    if metadata.get('transport') != 'jpeg':
        raise ValueError('JPEG transport field must be "jpeg"')
    if not isinstance(metadata['session'], str) or not re.fullmatch('[0-9a-f]{32}', metadata['session']):
        raise ValueError('invalid publisher session')
    _layout(metadata['width'], metadata['height'], metadata['encoding'], metadata['step'])
    if metadata['bytes'] != metadata['step'] * metadata['height']:
        raise ValueError('invalid descriptor byte count')
    if not 1 <= metadata['sequence'] < 2**64 or not 0 <= metadata['capture_ns'] < 2**64:
        raise ValueError('invalid frame sequence or capture timestamp')
    if not 1 <= metadata['jpeg_bytes'] <= MAX_JPEG_MESSAGE_BYTES:
        raise ValueError('invalid JPEG payload size')
    if extra:
        from bullet_simulation_protocol.pose import PoseHeader
        PoseHeader.from_dict(metadata['header'])
        if not isinstance(metadata['drone_id'], str) or not metadata['drone_id'].strip() or len(metadata['drone_id']) > 128:
            raise ValueError('invalid image drone ID')
        if 'host_capture_ns' in metadata and (type(metadata['host_capture_ns']) is not int or metadata['host_capture_ns'] <= 0):
            raise ValueError('invalid host capture timestamp')
    return metadata


def encode_jpeg_message(topic, metadata, jpeg_data):
    """Encode a JPEG image message: descriptor JSON followed by raw JPEG bytes."""
    validate_jpeg_descriptor(metadata)
    raw = json.dumps(metadata, separators=(',', ':'), allow_nan=False).encode()
    if len(raw) > MAX_METADATA_BYTES:
        raise ValueError('descriptor exceeds 1024 bytes')
    return topic_prefix(topic) + struct.pack('<I', len(raw)) + raw + jpeg_data


def decode_jpeg_message(topic, message):
    """Decode a JPEG image message.  Returns (metadata, jpeg_payload)."""
    prefix = topic_prefix(topic)
    max_size = MAX_JPEG_MESSAGE_BYTES + len(prefix) + 4 + MAX_METADATA_BYTES
    if len(message) > max_size or not message.startswith(prefix) or len(message) < len(prefix) + 4:
        raise ValueError('invalid JPEG message topic or length')
    length = struct.unpack_from('<I', message, len(prefix))[0]
    start = len(prefix) + 4
    if not 1 <= length <= MAX_METADATA_BYTES:
        raise ValueError('invalid descriptor length')
    json_end = start + length
    if json_end > len(message):
        raise ValueError('descriptor length exceeds message')
    metadata = validate_jpeg_descriptor(
        json.loads(message[start:json_end].decode('utf-8'), parse_constant=_reject_constant))
    payload = message[json_end:]
    if len(payload) != metadata['jpeg_bytes']:
        raise ValueError('JPEG payload size does not match descriptor')
    return metadata, payload


def jpeg_encode(pixels, width, height, encoding, quality):
    from PIL import Image
    if encoding == 'bgr8':
        pixels = bytearray(pixels)
        for i in range(0, len(pixels), 3):
            pixels[i], pixels[i + 2] = pixels[i + 2], pixels[i]
    img = Image.frombytes('RGB', (width, height), bytes(pixels))
    buf = BytesIO()
    img.save(buf, format='JPEG', quality=quality)
    return buf.getvalue()


def jpeg_decode(payload, width, height, encoding):
    from PIL import Image
    img = Image.open(BytesIO(payload))
    if img.size != (width, height):
        raise ValueError('JPEG image dimensions do not match descriptor')
    pixels = img.tobytes()
    if encoding == 'bgr8':
        pixels = bytearray(pixels)
        for i in range(0, len(pixels), 3):
            pixels[i], pixels[i + 2] = pixels[i + 2], pixels[i]
        pixels = bytes(pixels)
    return pixels


class JpegFrameWriter:
    """Writes JPEG-compressed image frames over ZMQ (no SHM)."""
    def __init__(self, width, height, encoding='rgb8', step=None, jpeg_quality=JPEG_DEFAULT_QUALITY):
        step = width * 3 if step is None else step
        _layout(width, height, encoding, step)
        self.layout = dict(width=width, height=height, encoding=encoding, step=step, bytes=step * height)
        self.session = uuid4().hex
        self.sequence = 0
        self.jpeg_quality = jpeg_quality

    def write(self, topic, pixels, capture_ns=None, *, header=None, drone_id=None, host_capture_ns=None):
        if len(pixels) != self.layout['bytes']:
            raise ValueError('image byte count differs from layout')
        self.sequence += 1
        capture_ns = time.monotonic_ns() if capture_ns is None else capture_ns
        jpeg_data = jpeg_encode(pixels, self.layout['width'], self.layout['height'],
                                self.layout['encoding'], self.jpeg_quality)
        metadata = dict(version=4, session=self.session, transport='jpeg',
                        jpeg_bytes=len(jpeg_data), sequence=self.sequence,
                        capture_ns=capture_ns, **self.layout)
        if header is not None or drone_id is not None:
            metadata['header'] = header
            metadata['drone_id'] = drone_id
            if host_capture_ns is not None:
                metadata['host_capture_ns'] = host_capture_ns
        return encode_jpeg_message(topic, metadata, jpeg_data)

    def close(self):
        pass

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


class JpegFrameReader:
    """Reads JPEG-compressed image frames from ZMQ messages."""
    def __init__(self, topic):
        topic_prefix(topic)
        self.topic = topic
        self.session = None
        self.sequence = 0
        self.skipped = 0

    def read(self, message):
        metadata, payload = decode_jpeg_message(self.topic, message)
        if metadata['session'] != self.session:
            self.session = metadata['session']
            self.sequence = 0
        if metadata['sequence'] <= self.sequence:
            self.skipped += 1
            return None
        pixels = jpeg_decode(payload, metadata['width'], metadata['height'], metadata['encoding'])
        self.sequence = metadata['sequence']
        return metadata, pixels

    def close(self):
        pass
