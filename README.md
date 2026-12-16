# syncro-apps

Device-side apps for Syncro, including `xferd` HID file transfer and utility protocol.


### Cogbox Shifter
  * Reads an FFB joystick (via evdev) and SimHub telemetry over vendor HID
  * Simulates shifter geometry including an h-pattern gate
  * Applies force feedback to a FFB XY joystick base
  * reports gears as HID buttons to the host PC.

## Crates

| crate | what | std | deps |
|-------|------|-----|------|
| `cogbox-sim` | pure h-pattern gate sim: `(stick, telemetry, config) -> (FFB, gear)`. Unit-tested. | std | syncro-protocol |
| `cogboxd` | thin I/O shell: evdev + `/run/syncro/hid/{buttons,vendor}` | std | cogbox-sim, syncro-protocol, evdev, libc |
| `xferd` (package `syncro-xferd`) | XFER file mover on `/run/syncro/hid/xfer` (usage page `0xFF01`). | std | syncro-protocol, libc |

Shared HID wire protocol in [`syncro-protocol`](https://github.com/deadbandlabs/syncro-protocol)

## Build

**Standalone (nix):** cross to ARM using the Buildroot SDK as the linker
Use `nix develop` then `cargo build --release`, or `nix build`

**App bundle (debug):** `nix run .#app-cogbox-debug -- --out DIR` writes `cogbox.raucb`, signed with
the dbl-buildroot public insecure test key. Installs only on debug Syncro-OS builds (`rauc install`).

**Release bundles:** `nix run .#app-cogbox` with the release keys (see `mkApp` in `flake.nix`).
`.#app` / `.#app-debug` are cogbox aliases.

**Rootfs:** syncro-os consumes `lib.mkOsOverlay { pkgs; sdk; app = "cogbox"; }` (flake input),
built against its image SDK: `xferd` + the active built-in app, enabled at `multi-user.target`

Bundled apps install its unit as `syncro-app.service`, so an app sysext shadows the rootfs's built-in app.
Per-app files live under `apps/<name>/`.
Each app's `gadget-functions` hook (installed at `/usr/lib/syncro/gadget-functions`) sets VID/PID and
product string and creates its `hid.<role>` functions. Syncro-os links each to `/run/syncro/hid/<role>`.

Tests run on host: `cargo test --workspace --target x86_64-unknown-linux-gnu`
