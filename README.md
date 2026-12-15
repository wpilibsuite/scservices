# SC Services

This repository holds open source services for SystemCore. These are ingested into the SystemCore OS build.

Currently, allwpilib is a submodule for all builds. However eventually we plan on having the ingested build use the systemcore allwpilib, once we change the name.

## Building

Both presets use Ninja. On a fresh clone, run `git submodule update --init --recursive` to check out allwpilib.

Build RadioDaemon for the host in `build/bin` with the default preset.

```sh
cmake --preset default
cmake --build --preset default --parallel
```

To build all three daemons for SystemCore in `buildmrc/bin`, pass the toolchain file when configuring the `mrc` preset. This example uses the 2027 Gradle toolchain on macOS. CI uses `/usr/local/toolchain-config.cmake`.

```sh
cmake --preset mrc -DCMAKE_TOOLCHAIN_FILE="$HOME/.gradle/toolchains/first/2027/systemcore/toolchain-config.cmake"
cmake --build --preset mrc --parallel
```

## Services

With `MRC_BUILD=ON` and the install prefix set to `/usr`, CMake installs the three daemons in `/usr/bin` and their systemd units in `/usr/lib/systemd/system`. The `80-scservices.preset` file in `/usr/lib/systemd/system-preset` enables all three when the image build runs `systemctl preset-all`.

### ExpansionHub

This service controls motors and servos on USB-connected Expansion Hubs and publishes their status to NetworkTables.

### PowerDistribution

This service reads the Power Distribution can data, and sends that data to the DS service. That service then sends the data to the DS allowing integrated logging.

### Radio

This service reads the status from the Vivid Hosting radio, and sends that to the system service.
