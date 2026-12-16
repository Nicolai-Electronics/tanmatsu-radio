# Tanmatsu radio firmware

Firmware for the ESP32-C6 radio module on the Tanmatsu.

## Source

Built on [esp-hosted-mcu](https://github.com/espressif/esp-hosted-mcu/) 3.x, which is included as a git submodule in `components/esp_hosted`. The Tanmatsu protocol servers (LoRa, infrared, system, Badgelink, echo, IEEE 802.15.4) and the radio CLI are in `main/tanmatsu`.

- esp-hosted-mcu: `main` at `47edd5e3` (v3.1.0-127)
- ESP-IDF: v6.1.1

The radio keeps speaking the esp-hosted **2.x** wire protocol (SDIO streaming mode, RPC V2), because the P4 launcher uses an esp-hosted 2.x host. `main/CMakeLists.txt` refuses to build if that configuration is changed. See `REPORT.md`.

## Building

```
git submodule update --init --recursive
make build DEVICE=tanmatsu   # or DEVICE=why2025
make compress DEVICE=tanmatsu # merged-binary.zz + instructions.json for radio updates from the P4
```

ESP-IDF is found through `.IDF_PATH`, then `./esp-idf` (`make prepare`), then an EIM installation in `~/.espressif/v6.1.1` (`make eim-sdk`). `make print-sdk` shows which one is used.

## How to update esp-hosted

```
cd components/esp_hosted
git fetch origin
git checkout <new commit or tag>
git submodule update --init --recursive
cd ../..
git add components/esp_hosted
```

Then rebuild both devices and check:

- the build-time guard in `main/CMakeLists.txt` still passes (SDIO STREAM, RPC V2, MCU host)
- new Kconfig options with defaults that change behaviour (compare `sdkconfig_<device>` before and after)
- `main/tanmatsu/cli/tanmatsu_cli.c` against upstream `coprocessor/features/eh_cp_feat_cli/src/eh_cp_cli.c`, and port fixes

## Authors

Copyright 2027 Nicolai Electronics

Copyright 2021-2026 Espressif Systems (Shanghai) CO LTD

License: [Apache-2.0](LICENSE)
