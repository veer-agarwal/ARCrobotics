# Plan: Windows support

Status: **plan only.** This is for a later branch; nothing here is implemented
on `macos-compatability`.

## Where Windows is today

ArcSim already runs on Windows, in a Linux distribution under WSL2:

- `hostgpu.host_kind()` detects WSL from `/proc/version`. `docker/gpu-wsl.yaml`
  passes `/dev/dxg`, uses Mesa's D3D12 driver for OpenGL and WSLg for windows.
- `bridge_relay` covers Docker Desktop's WSL2 networking, where the bridge
  port on 127.0.0.1 is refused.
- `docs/PERFORMANCE.md` was measured on a Windows PC (Ryzen 7 9700X, RTX 2070
  SUPER, Docker Desktop 29, WSL2 Ubuntu 22.04). MR !4 was verified there.

What is missing is a **supported, documented path**. Today it works for the
person who set it up. A new team member on Windows has no setup script, no
guide, and a few traps that are not written down.

## Decision: WSL2 only, no native Windows `./arc`

Run `./arc` inside the WSL2 Ubuntu distribution, not from PowerShell or cmd.

- The launcher uses POSIX process groups (`os.setpgrp`, `os.killpg`), a
  pseudo-terminal (`arc_sim/ptyrun.py`), `sudo`, `xhost` and bash. A native
  Windows port would need a second implementation of each, for no gain: the
  simulator is a Linux container either way.
- WSLg already gives Gazebo and RViz windows with GPU acceleration, which is
  better than macOS gets.

A thin PowerShell wrapper (`arc.ps1`) that runs `wsl -d Ubuntu-22.04 --cd
<repo> ./arc @args` is optional convenience. It is not part of the first
version.

## Work items

1. **`scripts/setup_windows.ps1` (host checks, PowerShell).** Read-only, like
   `setup_macos.sh`:
   - Windows 11 or Windows 10 21H2+, WSL2 with an `Ubuntu-22.04` distribution
     (`wsl -l -v`), WSL version that includes WSLg.
   - Docker Desktop with the WSL2 backend and **WSL integration enabled for
     that distribution**.
   - NVIDIA driver on Windows (not inside WSL). Print the driver version.
   - `.wslconfig` memory and processor limits. Recommend at least 8 GB.
   - Print the exact next commands to run inside WSL.
2. **`scripts/setup_wsl.sh` (inside the distribution).** Checks `/dev/dxg`,
   `python3-yaml`, git, the SSH key, `docker info`, and warns when the
   repository is under `/mnt/c`. Can share code with `setup_macos.sh`.
3. **Checkout location.** The repository must be in the WSL filesystem
   (`~/arc-sim`), not under `/mnt/c`. Bind mounts from `/mnt/c` are slow
   (9P), lose Unix permissions and break the uid/gid mapping that keeps
   `workspace/` and `runs/` owned by the user. `./arc` should refuse to start
   from `/mnt/*` with a clear message, unless `ARC_ALLOW_WINDOWS_FS=1` is set.
4. **Line endings.** Add `.gitattributes` rules so `*.sh`, `arc` and
   `docker/entry.sh` are always LF. A clone made with Windows git and
   `core.autocrlf=true` breaks the shebangs (`/usr/bin/env: 'bash\r'`).
5. **Docker access.** Docker Desktop's WSL integration needs no sudo, which
   `docker.usable_without_sudo()` already handles. Native Docker Engine inside
   WSL (no Docker Desktop) keeps the Linux sudo path. Test both.
6. **GPU overlay checks.** `gpu-wsl.yaml` pins `MESA_D3D12_DEFAULT_ADAPTER_NAME:
   NVIDIA`. Laptops with an Intel or AMD iGPU next to the NVIDIA GPU need to
   pick the right adapter, and AMD-only PCs need a different value. Make it an
   overridable variable and document it.
7. **Opening folders.** `launcher.open_folder` uses `xdg-open`. Under WSL,
   use `explorer.exe "$(wslpath -w <dir>)"` so **Open Run Folder** opens
   Windows Explorer.
8. **Browser.** `webbrowser.open` inside WSL may find no browser. Fall back
   to `cmd.exe /c start <url>` or `wslview` (wslu) when the host kind is WSL.
9. **Docs.** `docs/WINDOWS.md`, written like `docs/MACOS.md`: setup,
   expected RTF (point at docs/PERFORMANCE.md), troubleshooting table
   (`/dev/dxg` missing, WSL integration off, CRLF, `/mnt/c`, wrong D3D12
   adapter).
10. **Tests.** Unit tests with `ARC_HOST_KIND=wsl` for: the `/mnt/*` refusal,
    the open-folder and browser commands, the adapter override, and the
    `.gitattributes` rules. Same pattern as `tests/unit/test_macos.py`.

## Acceptance

On a clean Windows 11 PC with an NVIDIA GPU, following only `docs/WINDOWS.md`:

- `./arc bootstrap` finishes inside WSL2.
- `./arc check --autonomy` passes.
- Sentry vs opponent in Visual mode opens Gazebo and RViz through WSLg.
- RTF is within 10 % of the numbers in `docs/PERFORMANCE.md` for the same
  hardware class.
- Open Run Folder opens Explorer.

## Open questions

- Is Docker Desktop required, or should native Docker Engine inside WSL be the
  recommended setup? Native Engine avoids Docker Desktop licensing and its VM
  networking (no relay needed), but needs the NVIDIA Container Toolkit inside
  WSL.
- Which Windows PCs should be the reference machines: the lab PCs, or team
  members' laptops?
