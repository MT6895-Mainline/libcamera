# xaga — self-contained pipeline handler for the MT6895 camera

This handler owns the whole camera on the Xiaomi Redmi Note 11T Pro (MT6895):
media graph, sensor scenario, buffers and V4L2 requests, the CCD session and
the CQ composer, statistics, 3A, AF, Zoom, stills and video.

## Cameras

Fifteen fixed configurations, one `Camera` each (`xaga:0` … `xaga:14`), all
with `Rotation = 270`.  The name is the `Model` property, so applications list
them as if they were separate cameras:

| id | name | size | sensor scenario |
|----|------|------|-----------------|
| 0 | Main 480p 4:3 30 | 640x480 | preview 4:3 30 |
| 1 | Main 960p 4:3 30 | 1280x960 | preview 4:3 30 |
| 2 | Main 1200p 4:3 30 | 1604x1200 | preview 4:3 30 |
| 3 | Main 1736p 4:3 30 | 2320x1736 | preview 4:3 30 |
| 4 | Main 3472p 4:3 30 | 4640x3472 | preview 4:3 30 |
| 5 | Main 720p 16:9 60 | 1280x720 | 16:9 60 |
| 6 | Main 720p 16:9 30 | 1280x720 | 16:9 30 |
| 7 | Main 1080p 16:9 60 | 1920x1080 | 16:9 60 |
| 8 | Main 1440p 16:9 60 | 2560x1440 | 16:9 60 |
| 9 | Main 1440p 16:9 30 | 2560x1440 | 16:9 30 |
| 10 | Main 2160p 16:9 60 | 3840x2160 | 16:9 60 |
| 11 | Main 2160p 16:9 30 | 3840x2160 | 16:9 30 |
| 12 | Ultra Wide | 1604x1200 | sensor 3 |
| 13 | Macro | 1600x1200 | sensor 2 |
| 14 | Front | 1604x1200 | sensor 1 |

Each camera is one fixed configuration: `validate()` adjusts a request for a
different size to it, and `StreamFormats` advertises exactly that size.  The
devices are opened lazily in `configure()`, so enumeration never powers a
sensor.  Only one camera can stream at a time (the ISP has a single session);
`start()` returns `-EBUSY` for a second one.

## Controls and metadata

- `ExposureTime`, `AnalogueGain` — applied straight to the sensor.
- `AfMode`, `AfTrigger`, `AfMetering`, `AfWindows`, `LensPosition` — AF (main
  cameras only).
- Metadata: `AfState` (Idle/Scanning/Focused/Failed), `LensPosition`,
  `SensorTimestamp`.

## Structure

```
xaga.cpp       PipelineHandler + CameraData + CameraConfiguration
xaga_3a.cpp    AE servo, display tone curve, grey-world chroma offset
xaga_af.cpp    AFO statistics, lens sweep, continuous mode, click window
composer/      the in-process CCD composer (C): session handling, per-frame
               CQ composition with the per-size descriptor tables, ACK,
               AFO header stamping
```

The composer is the `libccd` replacement, compiled into the library and
driven by the handler directly (`ccd_init()` opens `/dev/mtk_ccd` once per
process; the kernel's CREATE/CONFIG/FRAME/DESTROY events are answered by its
own threads).

## Kernel interface

- Media links: the handler enables the selected sensor → seninf → `raw-0` path
  and disables every other producer into `raw-0:0`, the CAMSV/MRAW consumers of
  that seninf, and the other sensors' links.

## Debug switches

| variable | effect |
|---|---|
| `XAGA_EXPOSURE`, `XAGA_GAIN` | initial exposure/gain |
| `XAGA_FRAME_LOG=1` | one line per completed buffer (sequence, fd, timestamp, status) |
| `XAGA_NO_POSTPROC=1` | skip tone/AWB/AE (raw frames) |
| `XAGA_STATS_DUMP=<prefix>` | dump statistics buffers |
| `CAP_CCDLOG=1` | composer tracing |
| `CAP_CQFULL=<path>` | dump one composed CQ slot |
