"""Unified image transport — delegates to SHM or JPEG based on configuration."""
import json
import struct

from .shm import (
    FrameWriter as ShmFrameWriter,
    FrameReader as ShmFrameReader,
    topic_prefix,
    MAX_MESSAGE_BYTES as SHM_MAX_MESSAGE_BYTES,
    MAX_METADATA_BYTES,
)
from .jpeg import (
    JpegFrameWriter,
    JpegFrameReader,
    MAX_JPEG_MESSAGE_BYTES,
)

MAX_FRAME_MESSAGE_BYTES = MAX_JPEG_MESSAGE_BYTES + MAX_METADATA_BYTES + 4 + 4097


def _peek_transport(topic, message):
    """Extract only the transport field from a message without full validation."""
    prefix = topic_prefix(topic)
    if not message.startswith(prefix) or len(message) < len(prefix) + 4:
        raise ValueError('invalid message topic or length')
    length = struct.unpack_from('<I', message, len(prefix))[0]
    if not 1 <= length <= MAX_METADATA_BYTES:
        raise ValueError('invalid descriptor length')
    start = len(prefix) + 4
    if start + length > len(message):
        raise ValueError('descriptor length exceeds message')
    metadata = json.loads(message[start:start + length].decode('utf-8'))
    return metadata.get('transport')


class FrameWriter:
    """Unified writer — delegates to SHM or JPEG backend."""
    def __init__(self, width, height, encoding='rgb8', step=None, *, transport='shm', **kwargs):
        if transport == 'jpeg':
            self._impl = JpegFrameWriter(width, height, encoding, step, **kwargs)
        elif transport == 'shm':
            self._impl = ShmFrameWriter(width, height, encoding, step)
        else:
            raise ValueError(f'unknown image transport: {transport!r}')
        self.transport = transport

    def write(self, topic, pixels, capture_ns=None, **kwargs):
        return self._impl.write(topic, pixels, capture_ns, **kwargs)

    @property
    def session(self):
        return self._impl.session

    @property
    def sequence(self):
        return self._impl.sequence

    @property
    def layout(self):
        return self._impl.layout

    @property
    def slots(self):
        return self._impl.slots if hasattr(self._impl, 'slots') else []

    def close(self):
        self._impl.close()

    def __enter__(self):
        return self

    def __exit__(self, *args):
        self.close()


class FrameReader:
    """Unified reader — auto-detects SHM or JPEG from each message."""
    def __init__(self, topic):
        self._shm = ShmFrameReader(topic)
        self._jpeg = JpegFrameReader(topic)
        self.topic = topic

    def read(self, message):
        if _peek_transport(self.topic, message) == 'jpeg':
            return self._jpeg.read(message)
        return self._shm.read(message)

    @property
    def skipped(self):
        return self._shm.skipped + self._jpeg.skipped

    @property
    def session(self):
        return self._jpeg.session or self._shm.session

    @property
    def mappings(self):
        return self._shm.mappings

    def close(self):
        self._shm.close()
        self._jpeg.close()
