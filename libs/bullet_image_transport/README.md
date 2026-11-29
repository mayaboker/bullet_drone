# Bullet image transport

`bullet-image-transport` provides camera image descriptors, POSIX shared-memory
slots and frame readers/writers. Import its helpers from
`bullet_image_transport.shm`. Pixels stay in local shared memory; ZeroMQ carries
only the notification describing where to read them.

## Topics and messages

| Topic / resource | Message / purpose | Direction | Default TCP port | Contract |
| --- | --- | --- | --- | --- |
| `camera/front/image` | Image descriptor: dimensions, encoding, sample identity and SHM slot reference | Godot renderer → Python readers/viewers | 5556 | [image.json](src/bullet_image_transport/schemas/image.json) |
| `/bullet_msgs_<session>_s<slot>` | Binary header followed by image pixel bytes | Renderer/writer → local SHM readers | None, local SHM | [shm.py](src/bullet_image_transport/shm.py), `HEADER` and slot helpers |

The renderer binds `tcp://127.0.0.1:5556` by default. Readers connect and subscribe
using `topic_prefix('camera/front/image')`. The endpoint is configurable through
`image_endpoint` in the transport profile. The library supports exact topics;
`camera/front/image` is the current renderer's camera topic.

## Descriptor fields

| Field | Meaning / units |
| --- | --- |
| `version` | Descriptor version 1 or 2; version 2 requires `source`. |
| `session` | Publisher session identity, 32 lowercase hexadecimal characters. |
| `slot` | Shared-memory slot index, 0–2. |
| `shm_name` | Slot name matching the session and index. |
| `width`, `height` | Positive image dimensions in pixels. |
| `encoding` | `rgb8` or `bgr8`, three 8-bit channels per pixel. |
| `step` | Bytes per row, including padding; at least `width * 3`. |
| `bytes` | Pixel buffer size: `step * height`, at most 64 MiB. |
| `sequence` | Positive frame sequence used to reject duplicate or overwritten frames. |
| `capture_ns` | Capture timestamp in nanoseconds. For version 2, equals `source.measurement_us * 1000`. |
| `source` | Version-2 sample identity: physics/episode/stream IDs, step, simulation time and monotonic measurement time. |

The image notification is **one ZeroMQ frame**, unlike the simulation protocol's
two-frame topic/JSON messages. Its layout is:

```text
UTF-8 topic + NUL + uint32 little-endian JSON length + UTF-8 JSON descriptor
```

Descriptor JSON is limited to 1024 bytes. The wire field is named `version`, not
`schema_version`. Version 1 has no source stamp; version 2 validates source identity
using the simulation protocol library.

## Shared-memory layout and ownership

Three slots hold a 128-byte little-endian header (`<8s6I4Q64s`) followed by pixels.
The header contains magic `BMSHM01\0`, binary version 1, slot index, width, height,
encoding code, row stride, pixel byte count, sequence, capture timestamp,
completion marker and session identity. Descriptor version 2 keeps this binary
header unchanged. The historical `bullet_msgs_` slot prefix is retained for native
renderer compatibility; it does not require the Python bullet_msgs package.

`FrameReader.read(notification)` returns `(metadata, owned_pixel_bytes)` or `None`
for normal skips such as duplicate, busy, missing or overwritten slots. Malformed
metadata and invalid slot identity/layout raise errors. Readers check file type,
owner, permissions and size, and use nonblocking advisory locks while copying.

Call `FrameReader.close()` to release mappings and file descriptors. Readers do
not unlink slots. `FrameWriter.close()` removes its own slots; the renderer adapter
also cleans up slots owned by its Godot child when that child exits.

## JPEG transport (version 4)

An alternative transport encodes pixels as JPEG and embeds them directly
in the ZMQ message, removing the shared-memory requirement. This enables
cross-machine rendering: the writer compresses on the GPU host, and any
networked subscriber decodes the frame.

### Architecture

```
shm.py        — SHM read/write, unchanged
jpeg.py       — JPEG encode/decode, version-4 descriptors (Pillow)
transport.py  — unified facade, auto-detection
```

`shm.py` is never modified. `jpeg.py` handles JPEG encoding via Pillow
(lazy-imported). `transport.py` provides `FrameWriter` and `FrameReader`
that delegate to SHM or JPEG internally.

**Writer decides the transport** via `FrameWriter(transport='shm'|'jpeg')`.
**Reader auto-detects** by peeking at the `transport` field in the JSON
descriptor — no configuration needed on the reader side.

### Message format

```text
SHM (v1–v3):  topic\0 | uint32 json_len | json_descriptor
JPEG (v4):    topic\0 | uint32 json_len | json_descriptor | jpeg_bytes
```

The reader knows the JSON length from the 4-byte field. If
`metadata["transport"] == "jpeg"`, trailing bytes are the JPEG payload.

### Version-4 descriptor fields

| Field | Meaning |
| --- | --- |
| `version` | Always `4`. |
| `transport` | Always `"jpeg"`. |
| `jpeg_bytes` | Length of the trailing JPEG payload (1–512 KB). |
| `session`, `sequence`, `capture_ns` | Same as SHM versions. |
| `width`, `height`, `encoding`, `step`, `bytes` | Original image layout. |
| `header`, `drone_id`, `host_capture_ns` | Optional pose fields (same as v3). |

No `shm_name` or `slot` fields. No `/dev/shm` files are created.

### Usage

```python
from bullet_image_transport.transport import FrameWriter, FrameReader

# Writer (renderer side) — choose transport mode
writer = FrameWriter(640, 480, transport='jpeg')  # or 'shm'
message = writer.write('camera/front/image', pixels)

# Reader (viewer side) — auto-detects SHM or JPEG
reader = FrameReader('camera/front/image')
metadata, pixels = reader.read(message)
```

### Dependencies

JPEG mode requires `Pillow>=10`. Install via the optional extra:
`pip install bullet-image-transport[jpeg]`

Pillow is lazy-imported — SHM-only usage has no additional dependencies.

## Imports and schema access

```python
from bullet_image_transport import schema_bytes
from bullet_image_transport.shm import FrameReader, topic_prefix

reader = FrameReader('camera/front/image')
try:
    # Subscribe with topic_prefix(...), receive one notification, then:
    # frame = reader.read(notification)
    pass
finally:
    reader.close()
```

The [separate camera-viewer example](../../examples/takeoff_image_viewer/README.md)
shows a complete subscriber and image window. Simulation pose, wind and lifecycle
messages belong to [bullet-simulation-protocol](../bullet_simulation_protocol/README.md).

Minimal camera pose now contains only header (fid = simulation step, time_stamp = simulation sec/nanosec), drone_id, position_m and orientation_xyzw. Pose schemas and old source/velocity fields are removed. Version-3 image descriptors copy header and drone_id unchanged, preserving separate monotonic capture_ns and SHM binary layout. Legacy descriptor versions 1/2 remain supported. Pose-based collision reporting is removed. Rebuild the renderer for the new format.
