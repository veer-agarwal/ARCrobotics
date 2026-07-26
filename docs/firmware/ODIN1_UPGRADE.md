# Odin1 Firmware Recovery and Upgrade

Firmware updates are recovery operations, not part of normal mapping setup.
The connected Odin1 has already been upgraded successfully and verified at
SoC firmware `0.13.1`; do not flash it again merely because the archives are
available.

## Local archive policy

The official archives are staged locally under:

```text
runtime/firmware/
├── odin1_firmware_update_pack_0.11.9_20260522.zip
└── odin1_firmware_update_pack_0.13.1_20260709_release.zip
```

`runtime/` is ignored by Git. Firmware, updater executables, extracted
payloads, and updater logs must never be committed. On a new checkout, copy
officially obtained archives into this directory and run
`./scripts/preflight.sh` to verify their checksums.

| Archive | SHA-256 |
| --- | --- |
| `odin1_firmware_update_pack_0.11.9_20260522.zip` | `4c41caeba7291f7ab55fae05a05eb577d9f705abbcdc596575051613680718f1` |
| `odin1_firmware_update_pack_0.13.1_20260709_release.zip` | `fa14250093d169b112b225fdd2a73dd401c5126d79597f0c3694df7fa6ff6d9a` |

These hashes identify the locally received files; they are not a substitute
for obtaining firmware from Manifold or confirming an upgrade path with
Manifold support.

## Tool compatibility

Use only the updater bundled with the same official firmware package.

| Device firmware before the update | Tool rule |
| --- | --- |
| Older firmware requiring the support-provided intermediate path | Use the package-matched 0.4.x tool and follow support guidance |
| `0.12.4` or older when installing `0.13.1` | Use updater `0.4.9` |
| `0.13.0` or newer | Use updater `0.5.0` |

The `0.5.0` updater is not the correct tool for older firmware. This project’s
original device could not jump directly from `0.8.0` to `0.13.1`; Manifold
support directed an intermediate upgrade to `0.11.9` first.

## Mandatory pre-upgrade checklist

1. Obtain the exact sequence from Manifold support when the installed version
   is old or uncertain.
2. Stop every ROS driver and container that could open the Odin.
3. Use stable Odin power and a known-good USB 3 cable and port.
4. Run `./scripts/preflight.sh` and require the Odin USB, speed, permission,
   and archive checksum checks to pass.
5. Preserve the complete updater output outside Git for support diagnostics.
6. Never disconnect power or USB while an updater is transferring, committing,
   flashing, or waiting for the device to reboot.

The preflight script never flashes firmware. `--probe-odin` opens the normal
ROS driver briefly and must not be used while performing an update.

## Support-provided recovery sequence used by this project

The following records the sequence that succeeded for the original old
device. It is not blanket permission to apply the same sequence to a different
firmware state.

Extract each archive into its own ignored directory:

```bash
sudo apt install -y unzip
cd ~/Documents/Controls_Odin1_Nav/runtime/firmware
unzip odin1_firmware_update_pack_0.11.9_20260522.zip -d 0.11.9
unzip odin1_firmware_update_pack_0.13.1_20260709_release.zip -d 0.13.1
```

For the support-directed intermediate step, the ARM64 package contains updater
`0.4.7`:

```bash
cd ~/Documents/Controls_Odin1_Nav/runtime/firmware/0.11.9
chmod +x odin1_firmware_update_tool_0.4.7_aarch64
./odin1_firmware_update_tool_0.4.7_aarch64 \
  odin1_firmware_update_0.11.9.tar.gz
```

Wait for the updater’s explicit success message and final version output, then
fully power-cycle the Odin. Do not continue if the intermediate upgrade did
not finish successfully.

From `0.11.9`, the final archive is installed with updater `0.4.9` because the
starting firmware is older than `0.12.5`:

```bash
cd ~/Documents/Controls_Odin1_Nav/runtime/firmware/0.13.1
chmod +x odin1_firmware_update_tool_0.4.9_aarch64
./odin1_firmware_update_tool_0.4.9_aarch64 \
  odin1_firmware_update_0.13.1.tar.gz
```

Again, wait for explicit success and final version output, then fully
power-cycle the Odin. The verified resulting stack for this repository is:

```text
ROS driver: 0.13.0
SoC:        0.13.1
Daemon:     0.6.1
SLAM:       0.12.1
Kernel:     5.10.209
MCU:        1.5.2
```

## Stop and contact support when

- the starting firmware is not known;
- the proposed path differs from the table or support guidance;
- an updater refuses the current firmware/tool combination;
- module or extra-file transfer fails;
- the tool does not print its final success and version report; or
- the Odin does not reconnect after the documented reboot window.

Do not bypass version checks, edit a firmware package, or retry with a random
updater version. Provide Manifold support with the starting version, target
version, updater version, host architecture, USB link information, and the
complete updater log, with device serial numbers redacted from shared reports.
