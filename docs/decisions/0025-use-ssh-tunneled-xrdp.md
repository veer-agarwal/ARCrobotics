# 0025: Use SSH-Tunneled XRDP for Remote Desktop

- Status: accepted
- Date: 2026-08-16

## Context

Team members need a repeatable remote desktop on headless Jetsons. The
physical NVIDIA GNOME desktop includes a Bash-based `~/.xsessionrc`. Ubuntu's
default XRDP X session sources that file with POSIX `sh` and exits on its Bash
syntax.

An RDP listener on the robot Wi-Fi network would add an unnecessary login
surface. Team Jetsons can also use different shared account names and network
addresses.

## Decision

Install XRDP, Xorg support for XRDP, and a small separate XFCE desktop. Use a
project-owned XRDP launcher. Do not change NVIDIA desktop files or any user's
`~/.xsessionrc`.

Bind XRDP only to Jetson `127.0.0.1:3389`. Connect from Windows App through a
local SSH forward. Supply the Jetson account and address in the SSH command;
do not put a team account or password in the repository.

Keep this remote desktop separate from ROS data transport. Continue to use
local RViz for the accepted visualization workflow. ADR 0006 still governs
Foxglove.

## Alternatives

- Patch NVIDIA's `~/.xsessionrc`. Rejected because it changes vendor-managed
  login behavior and must be repeated for each user.
- Expose XRDP on the Wi-Fi interface. Rejected because SSH already supplies
  authentication and encryption.
- Start a second GNOME session. Rejected because GNOME and the physical
  NVIDIA session can compete for per-user services.
- Restore Foxglove. Rejected for this decision because Foxglove displays ROS
  data and does not provide a general desktop.

## Effects

- One installer configures a Jetson without an embedded account name.
- Each valid Jetson user gets a separate XFCE remote session.
- The physical NVIDIA GNOME desktop remains unchanged.
- RDP traffic is encrypted inside SSH and is not reachable directly on Wi-Fi.
- The remote virtual display can use software rendering. CUDA computation
  still runs on the Jetson, but GPU-heavy GUI tools can be slower than on the
  physical desktop.

## Open risks

- The router can change a Jetson's address. Team deployment should add stable
  hostnames or DHCP reservations.
- Shared Linux accounts prevent individual audit and revocation. Individual
  accounts and SSH keys are preferred when team operations permit them.
- XRDP, XFCE, or Ubuntu package updates can require a new compatibility test.
