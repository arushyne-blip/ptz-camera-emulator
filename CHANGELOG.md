# Changelog

## Unreleased

- Robustness pass from an external code review: image-name cleanup
  frees every entry exactly once and checks `strdup` failure;
  `fopen`/rename failures now log the path and `strerror(errno)`
  (a missing preset file on first run stays silent); the `g_cam`
  locking discipline is documented (mutable state under the lock,
  startup-only fields such as `model` read without it);
  `Content-Length` is range-checked (over 1 MiB or over the request
  buffer is rejected instead of truncated); the preset JSON
  reader's limits (no escapes, no nesting) are documented.
- `--stiff NM_PER_DEG` and `--damping ZETA` make the servo
  stiffness and damping ratio tunable instead of hardcoded.

- Initial release: AW-style and i-PRO-style PTZ HTTP CGI emulator,
  selectable models, presets, test stills, optional ffmpeg video /
  RTSP relay, mounting and moving-carrier physical emulation.
- Builds on Linux as C11 (`make`) and on Windows with Visual Studio
  2022 as C++17 (CMake, Winsock2).
