# Update Odin1 Firmware

A firmware update is a hardware maintenance task. It is not part of normal
mapping setup.

The original project Odin1 works with SoC firmware `0.13.1`. **Do not update
this module again only because an update file is available.**

For a different Odin1, first run:

```bash
./scripts/preflight.sh --probe-odin
```

A new module does not always need an update. Update it only if its firmware is
not compatible with the pinned `0.13.0` ROS driver. Use the current Manifold
[firmware instructions][manifold-firmware]. Ask Manifold support if the update
path is not clear.

## Team update files

The team Google Drive has these official files:

- `odin1_firmware_update_pack_0.11.9_20260522.zip`
- `odin1_firmware_update_pack_0.13.1_20260709_release.zip`

Manifold support supplied the `0.11.9` file. It is not public. Ask Safal
Ghimire or Manifold support for it. Use it only when Manifold confirms that an
old module needs the intermediate update.

Put update files in `runtime/firmware/`. Git ignores this directory. Do not
commit update files, extracted files, tools, or update logs.

Preflight checks the team files with these hashes:

| File | SHA-256 |
| --- | --- |
| `odin1_firmware_update_pack_0.11.9_20260522.zip` | `4c41caeba7291f7ab55fae05a05eb577d9f705abbcdc596575051613680718f1` |
| `odin1_firmware_update_pack_0.13.1_20260709_release.zip` | `fa14250093d169b112b225fdd2a73dd401c5126d79597f0c3694df7fa6ff6d9a` |

These are team-recorded hashes. Manifold does not publish them as release
hashes.

## Select the update tool

Use the aarch64 tool in the applicable update file. For firmware `0.13.1`,
Manifold gives this rule:

| Current Odin1 firmware | Tool version |
| --- | --- |
| `0.12.4` or older | `0.4.9` |
| `0.13.0` or newer | `0.5.0` |

The original project module needed a special sequence. A direct update from
`0.8.0` to `0.13.1` failed two times during file transfer. Manifold supplied
firmware `0.11.9` and tool `0.4.7`. After that update, tool `0.4.9` installed
firmware `0.13.1`.

Do not use this special sequence on another module without Manifold approval.

## Update procedure

Use this procedure only after Manifold approves the update path:

1. Stop all Odin1 drivers and containers.
2. Connect stable Odin1 power.
3. Connect a good USB 3 cable.
4. Read the PDF in the selected update file.
5. Run `./scripts/preflight.sh` without `--probe-odin`.
6. Use only the package-matched aarch64 tool and payload.
7. Keep power and USB connected until the tool reports success.
8. Keep the complete tool output outside Git.
9. Let the Odin1 restart. Then do a full power cycle.

After the power cycle, run:

```bash
./scripts/preflight.sh --probe-odin
```

This project expects this result:

```text
ROS driver: 0.14.0
SoC:        0.13.1
Daemon:     0.6.1
SLAM:       0.12.1
Kernel:     5.10.209
MCU:        1.5.2
```

## Stop conditions

Stop the update and contact Manifold support for these conditions:

- You do not know the current firmware version.
- The tool rejects the version combination.
- A file transfer or commit fails.
- The tool does not report final success.
- The Odin1 does not reconnect after its restart.

Send support the current and target versions, tool version, host architecture,
USB speed, and complete tool output. Remove the serial number before you send
logs outside the support channel.

Manifold reports slight point-cloud noise and inaccurate NTP time in firmware
`0.13.1`. This project has not measured these conditions.

[manifold-firmware]: https://manifoldtechltd.github.io/wiki/odin_series/odin1/9.%20Firmware%20Upgrade.html
