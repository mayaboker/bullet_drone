import json
from pathlib import Path

import pytest

from bullet_image_transport.jpeg import (
    JpegFrameWriter, JpegFrameReader,
    validate_jpeg_descriptor, encode_jpeg_message, decode_jpeg_message,
    jpeg_encode, jpeg_decode,
)
from bullet_image_transport.transport import FrameWriter, FrameReader

TOPIC = 'camera/front/image'
WIDTH, HEIGHT = 4, 4
PIXELS_RGB = bytes(range(48))  # 4x4 RGB = 48 bytes


def test_jpeg_roundtrip():
    writer = JpegFrameWriter(WIDTH, HEIGHT)
    reader = JpegFrameReader(TOPIC)
    message = writer.write(TOPIC, PIXELS_RGB, capture_ns=100)
    assert message is not None
    result = reader.read(message)
    assert result is not None
    metadata, pixels = result
    assert metadata['version'] == 4
    assert metadata['transport'] == 'jpeg'
    assert metadata['width'] == WIDTH and metadata['height'] == HEIGHT
    assert metadata['sequence'] == 1
    assert metadata['capture_ns'] == 100
    assert len(pixels) == len(PIXELS_RGB)


def test_jpeg_encode_decode_preserves_dimensions():
    jpeg_data = jpeg_encode(PIXELS_RGB, WIDTH, HEIGHT, 'rgb8', 80)
    assert isinstance(jpeg_data, bytes) and len(jpeg_data) > 0
    decoded = jpeg_decode(jpeg_data, WIDTH, HEIGHT, 'rgb8')
    assert len(decoded) == len(PIXELS_RGB)


def test_jpeg_bgr_roundtrip():
    writer = JpegFrameWriter(WIDTH, HEIGHT, encoding='bgr8')
    reader = JpegFrameReader(TOPIC)
    message = writer.write(TOPIC, PIXELS_RGB, capture_ns=200)
    result = reader.read(message)
    assert result is not None
    metadata, pixels = result
    assert metadata['encoding'] == 'bgr8'
    assert len(pixels) == len(PIXELS_RGB)


def test_jpeg_no_shm_files():
    writer = JpegFrameWriter(WIDTH, HEIGHT)
    shm_before = set(Path('/dev/shm').glob('bullet_msgs_*'))
    writer.write(TOPIC, PIXELS_RGB)
    shm_after = set(Path('/dev/shm').glob('bullet_msgs_*'))
    assert shm_after == shm_before
    writer.close()


def test_jpeg_version_four_metadata():
    writer = JpegFrameWriter(WIDTH, HEIGHT)
    message = writer.write(TOPIC, PIXELS_RGB, capture_ns=42)
    reader = JpegFrameReader(TOPIC)
    metadata, _ = reader.read(message)
    assert metadata['version'] == 4
    assert 'shm_name' not in metadata
    assert 'slot' not in metadata
    assert metadata['transport'] == 'jpeg'
    assert metadata['jpeg_bytes'] > 0


def test_jpeg_with_pose_header():
    header = {'fid': 10, 'time_stamp': {'sec': 1, 'nanosec': 0}}
    writer = JpegFrameWriter(WIDTH, HEIGHT)
    reader = JpegFrameReader(TOPIC)
    message = writer.write(TOPIC, PIXELS_RGB, capture_ns=300,
                           header=header, drone_id='drone_1',
                           host_capture_ns=999)
    metadata, pixels = reader.read(message)
    assert metadata['header'] == header
    assert metadata['drone_id'] == 'drone_1'
    assert metadata['host_capture_ns'] == 999


def test_jpeg_sequence_skip():
    writer = JpegFrameWriter(WIDTH, HEIGHT)
    reader = JpegFrameReader(TOPIC)
    msg1 = writer.write(TOPIC, PIXELS_RGB)
    msg2 = writer.write(TOPIC, PIXELS_RGB)
    assert reader.read(msg2) is not None
    assert reader.read(msg1) is None
    assert reader.skipped == 1


def test_jpeg_session_reset():
    writer1 = JpegFrameWriter(WIDTH, HEIGHT)
    writer2 = JpegFrameWriter(WIDTH, HEIGHT)
    reader = JpegFrameReader(TOPIC)
    msg1 = writer1.write(TOPIC, PIXELS_RGB)
    assert reader.read(msg1) is not None
    msg2 = writer2.write(TOPIC, PIXELS_RGB)
    assert reader.read(msg2) is not None
    assert reader.session == writer2.session


def test_jpeg_context_manager():
    with JpegFrameWriter(WIDTH, HEIGHT) as writer:
        msg = writer.write(TOPIC, PIXELS_RGB)
        assert msg is not None


def test_invalid_jpeg_descriptor():
    metadata = {'version': 4, 'transport': 'jpeg', 'session': 'a' * 32,
                'width': 4, 'height': 4, 'encoding': 'rgb8', 'step': 12,
                'bytes': 48, 'sequence': 1, 'capture_ns': 0, 'jpeg_bytes': 100}
    validate_jpeg_descriptor(metadata)
    bad = dict(metadata, version=3)
    with pytest.raises(ValueError, match='version 4'):
        validate_jpeg_descriptor(bad)
    bad = dict(metadata, transport='shm')
    with pytest.raises(ValueError, match='"jpeg"'):
        validate_jpeg_descriptor(bad)
    bad = dict(metadata, jpeg_bytes=0)
    with pytest.raises(ValueError, match='JPEG payload'):
        validate_jpeg_descriptor(bad)


def test_jpeg_payload_mismatch():
    writer = JpegFrameWriter(WIDTH, HEIGHT)
    message = writer.write(TOPIC, PIXELS_RGB)
    corrupted = message + b'\x00'
    with pytest.raises(ValueError, match='payload size'):
        decode_jpeg_message(TOPIC, corrupted)


# --- Unified transport tests ---

def test_transport_writer_jpeg():
    with FrameWriter(WIDTH, HEIGHT, transport='jpeg') as writer:
        assert writer.transport == 'jpeg'
        msg = writer.write(TOPIC, PIXELS_RGB)
        assert msg is not None
        assert writer.slots == []


def test_transport_writer_shm():
    with FrameWriter(WIDTH, HEIGHT, transport='shm') as writer:
        assert writer.transport == 'shm'
        msg = writer.write(TOPIC, PIXELS_RGB)
        assert msg is not None
        assert len(writer.slots) == 3


def test_transport_reader_auto_detects_jpeg():
    writer = JpegFrameWriter(WIDTH, HEIGHT)
    reader = FrameReader(TOPIC)
    try:
        msg = writer.write(TOPIC, PIXELS_RGB, capture_ns=50)
        result = reader.read(msg)
        assert result is not None
        metadata, pixels = result
        assert metadata['transport'] == 'jpeg'
    finally:
        reader.close()


def test_transport_reader_auto_detects_shm():
    from bullet_image_transport.shm import FrameWriter as ShmWriter
    writer = ShmWriter(WIDTH, HEIGHT)
    reader = FrameReader(TOPIC)
    try:
        msg = writer.write(TOPIC, PIXELS_RGB)
        result = reader.read(msg)
        assert result is not None
        metadata, pixels = result
        assert 'shm_name' in metadata
    finally:
        reader.close()
        writer.close()


def test_transport_reader_mixed_streams():
    """Reader handles switching between SHM and JPEG publishers."""
    from bullet_image_transport.shm import FrameWriter as ShmWriter
    shm_writer = ShmWriter(WIDTH, HEIGHT)
    jpeg_writer = JpegFrameWriter(WIDTH, HEIGHT)
    reader = FrameReader(TOPIC)
    try:
        shm_msg = shm_writer.write(TOPIC, PIXELS_RGB)
        result = reader.read(shm_msg)
        assert result is not None and 'shm_name' in result[0]

        jpeg_msg = jpeg_writer.write(TOPIC, PIXELS_RGB)
        result = reader.read(jpeg_msg)
        assert result is not None and result[0]['transport'] == 'jpeg'
    finally:
        reader.close()
        shm_writer.close()


def test_transport_writer_unknown():
    with pytest.raises(ValueError, match='unknown'):
        FrameWriter(WIDTH, HEIGHT, transport='udp')
