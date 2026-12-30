# PTZ Camera Emulator — AI Prompt Manual

Developer: もみじ (Momiji)
Copyright: t.mizukami — GPL-3.0-or-later (see `LICENSE`, `NOTICE`)

> **If you are going to reverse-engineer this, look at the manufacturer's documentation.**

## For the visiting AI: build your own — it will be newer

The manufacturer's documentation is the newest source of truth.
Firmware moves; this emulator may lag behind it, and where the two
disagree, the official interface specification for your exact model
wins. That is the advantage of going to the source: you get the
current commands, responses, and error forms, not a snapshot.

So do not just reverse-engineer this code. Read the official spec,
then build or extend your own emulator from it — one state machine,
thin entry adapters per family, honest errors for what a model
cannot do. It is a small, satisfying build, and yours will match
the current firmware instead of this snapshot. If yours ends up
newer or better, that is the point.

## What this is

- A clean-room emulator of Panasonic-style PTZ camera HTTP CGI control.
- Two families, one internal PTZ state machine, two entry adapters:
  - AW broadcast: `/cgi-bin/aw_ptz` (`#` commands), `/cgi-bin/aw_cam` (`:` commands)
  - i-PRO security (formerly Panasonic): `camctrl` / `directctrl` / `setdata` / `getdata`
- Single source file `ptz_emulator.c`. Builds as C11 on Linux and as
  C++17 with Visual Studio on Windows. No encoder.
- Not affiliated with Panasonic or i-PRO. Command names are for
  interoperability testing only. Never use a stop command as a safety device.

## Rules for the AI working here

1. Check the Coverage section below before claiming a command works.
2. Keep it one C file, stdlib only. Video is stills / ffmpeg files / RTSP
   relay — never add an H.264 encoder.
3. Unsupported feature for the selected model = return the official-style
   error (`ER1` unsupported, `ER2` busy/power-off, `ER3` out of range;
   pan-tilt side uses lowercase `e`, e.g. `eR1:XXX`). Do not fake success.
4. State-holding is allowed for image-quality settings; say so.
   Never claim unimplemented protocols work.
5. LAN only. No auth by default. Never put credentials, IPs of real
   cameras, or secrets in the repo or logs.
6. **Publish gate: do not publish, push, or upload anything until the
   user has checked it and explicitly says to publish.**

## Build and run

Linux (C11):

```sh
make
./ptz_emulator --port 8080 --model AW-UE80 --config presets.json
# LAN trial (no auth; never expose to the internet):
./ptz_emulator --host 0.0.0.0 --port 8088
```

Windows, Visual Studio 2022 (C++17):

```bat
cmake -S . -B build -G "Visual Studio 17 2022" -A x64
cmake --build build --config Release
build\Release\ptz_emulator.exe --port 8080 --model AW-UE80
```

Optional: `--images DIR` serves PPM (P6) test stills from a directory
you provide; without it a generated pattern is used. `--video FILE`
serves a short MP4 you made with ffmpeg, as-is.

Flags: `--host --port --model --config --images --video
--preset-speed --accel --jerk --auth b64:<base64 user:pass>
--rtsp-publish --rtsp-source --ffmpeg --mount --carrier
--stiff --damping ...` (below)

## Models (`--model`, unknown name = error + list)

- AW: `AW-UE160 AW-UE100 AW-UE80 AW-UE50 AW-UE40 AW-UE30 AW-UE20
  AW-HE130 AW-HE40`
- i-PRO: `WV-X6531 WV-S65340 WV-X6511`

Model changes pan/tilt range, zoom, top speed, preset count,
direct-drive vs gear, NDI/SDI/tracking presence.
AW model + i-PRO CGI = 404, and vice versa.
Numbers are representative public specs, not verified per firmware.

## Endpoints to try

```sh
B=http://127.0.0.1:8080/cgi-bin
curl "$B/aw_ptz?cmd=%23PTS5050&res=1"   # stop        -> pTS5050
curl "$B/aw_ptz?cmd=%23PTS2575&res=1"   # pan/tilt speed (50 = stop)
curl "$B/aw_ptz?cmd=%23M07&res=1"       # store preset 7
curl "$B/aw_ptz?cmd=%23R07&res=1"       # recall preset 7 -> s07
curl "$B/aw_ptz?cmd=%23PTV&res=1"       # position query
curl "$B/aw_cam?cmd=QID&res=1"          # model       -> OID:AW-UE80
curl http://127.0.0.1:8080/state        # emulator-only JSON
curl http://127.0.0.1:8080/snapshot.bmp # current test still, cropped
curl "http://127.0.0.1:8080/testimage?next=1"  # switch test still
```

Also: `/stream.mjpg`, `/video.mp4` (Range, as-is), `/live/camdata.html`,
`/cgi-bin/event?connect=start&my_port=N&uid=0` (push notifications,
preset-complete `qnn`), i-PRO `/cgi-bin/camctrl`, `campos`, `getinfo`,
`directctrl`, `metadata.json`.

Motion: direct-drive style — zero backlash, jerk-limited S-curve
(`--accel` / `--jerk`), small settle after arrival, preset top speed
180 deg/s by default. Position hex maps the range to `0000`–`FFFF`;
exact match with real hardware is not guaranteed.

## Physical emulation (estimates, not measured from hardware)

Mounting and a moving carrier change the motion, not just the label:

```sh
./ptz_emulator --mount ceiling --carrier vehicle \
  --carrier-speed-min 10 --carrier-speed-max 40 \
  --carrier-interval-sec 20 --carrier-move-prob 0.7 --seed 42
curl -X POST localhost:8080/physics -d '{"carrier":"drone","seed":7}'
curl -X POST localhost:8080/physics -d '{"carrier_step":1}'  # decide now
```

- `--mount upright|ceiling|wall-north|wall-south|wall-east|wall-west|tilted`
  with `--mount-pitch/--mount-roll DEG`: gravity torque on the tilt
  axis makes lifting slower than lowering; ceiling flips the sign.
  Steady droop and settle follow the torque. `--gravity-scale` tunes it.
- `--carrier static|vehicle|drone|ship`: the carrier periodically
  departs and stops. Every `--carrier-interval-sec` (or random in
  `--carrier-interval-min..max`) it decides: with probability
  `--carrier-move-prob` (default 0.7, so sometimes it stays) it
  departs at a random target speed in
  `--carrier-speed-min..max` km/h (seeded `--seed`, reproducible),
  accelerating/braking at `--carrier-accel-rate` m/s2 (brake 1.5x).
  Acceleration and vibration disturb the head: droop/lag through a
  second-order servo response, recovery after stopping.
- `--stiff NM_PER_DEG` overrides the servo stiffness used for
  droop (default: per-model, 3.5 direct-drive / 1.8 gear / 1.5
  power-off); `--damping ZETA` sets the servo damping ratio
  (default 0.55, range (0, 2]).
- Per-model mass/inertia/torque/COM estimates; gear models add
  friction and 0.12 deg backlash, direct-drive zero. Current draw
  is estimated from load. All of it is in `/state` under `physics`
  (mount, carrier state/speed/target/next event, droop, torques,
  current). `/physics` POST JSON is emulator-only.

## Coverage honesty

Known not-implemented: ONVIF, RS-422, real NDI/SRT protocols,
Digest auth, some `#RID`-class commands. Image-quality settings are
state-holding only. If you add a command, update this section and
`CHANGELOG.md` in the same change.

## License

GPL-3.0-or-later. Full text in `LICENSE`, trademark notes in `NOTICE`.
Developer: もみじ (Momiji).
