# SC Services

This repository holds open source services for SystemCore. These are ingested into the SystemCore OS build.

Currently, allwpilib is a submodule for all builds. However eventually we plan on having the ingested build use the systemcore allwpilib, once we change the name.

## Services

With `MRC_BUILD=ON` and the install prefix set to `/usr`, CMake installs the three daemons in `/usr/bin` and their systemd units in `/usr/lib/systemd/system`. The `80-scservices.preset` file in `/usr/lib/systemd/system-preset` enables all three when the image build runs `systemctl preset-all`.

### ExpansionHub

This service controls motors and servos on USB-connected Expansion Hubs and publishes their status to NetworkTables.

### PowerDistribution

This service reads the Power Distribution can data, and sends that data to the DS service. That service then sends the data to the DS allowing integrated logging.

### Radio

This service reads the status from the Vivid Hosting radio, and sends that to the system service.
