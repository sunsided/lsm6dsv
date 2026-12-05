# LSM6DSV / LSM6DSV16X

[![CI](https://github.com/sunsided/lsm6dsv/actions/workflows/ci.yml/badge.svg)](https://github.com/sunsided/lsm6dsv/actions/workflows/ci.yml)
[![codecov](https://codecov.io/gh/sunsided/lsm6dsv/graph/badge.svg)](https://codecov.io/gh/sunsided/lsm6dsv)

`no_std` Rust support for the STMicroelectronics LSM6DSV and LSM6DSV16X 6-axis IMUs.

- [`lsm6dsv`](https://github.com/sunsided/lsm6dsv/tree/main/lsm6dsv): the driver, blocking and async, over I²C and SPI.
- [`lsm6dsv-registers`](https://github.com/sunsided/lsm6dsv/tree/main/lsm6dsv-registers): a typed register map, addressable over I²C and SPI.
- [`lsm6dsv-sim`](https://github.com/sunsided/lsm6dsv/tree/main/lsm6dsv-sim): a behavioral model of the device for host tests (not published).
- [`sim/wokwi-chip`](https://github.com/sunsided/lsm6dsv/tree/main/sim/wokwi-chip): the model as a Wokwi custom chip, and
  [`examples/esp32c3`](https://github.com/sunsided/lsm6dsv/tree/main/examples/esp32c3): ESP32-C3 firmware with a Wokwi scenario that CI runs.

Enable the `lsm6dsv16x` feature for registers and fields that exist only on the LSM6DSV16X.

The register map follows datasheets DS13510 (LSM6DSV16X) and DS13476 (LSM6DSV); see [`tools/register-gen`](https://github.com/sunsided/lsm6dsv/tree/main/tools/register-gen) for how it is generated. ST's [`lsm6dsv16x-rs`](https://github.com/STMicroelectronics/lsm6dsv16x-rs)
crate and the [`lsm6dsv-pid`](https://github.com/STMicroelectronics/lsm6dsv-pid) C driver served only as a cross-check;
no code was copied from either. If you want ST's own API, use `lsm6dsv16x-rs`.

## Emulation

The behavioral model in `lsm6dsv-sim` is used both as a fake bus in host tests and as a
[Wokwi](https://wokwi.com) custom chip (`sim/wokwi-chip`). Example firmware in
`examples/esp32c3` runs against the emulated chip using `wokwi-cli`.

**[Try it in the browser](https://wokwi.com/projects/480780581314522113)**: an ESP32-C3 talking to the emulated LSM6DSV on
wokwi.com. Click the chip and use its acceleration and angular-rate sliders.

### Use the chip in your own Wokwi project

Every [GitHub Release](https://github.com/sunsided/lsm6dsv/releases) carries the chip as
`chip.zip`. Add a `chip-lsm6dsv` part and this dependency to your `diagram.json`, with the
latest release version written without the tag's `v` (`@v0.3.1` fails to load):

```json
"dependencies": { "chip-lsm6dsv": "github:sunsided/lsm6dsv@0.3.1" }
```

This works on [wokwi.com](https://wokwi.com), in the Wokwi VS Code extension and with
`wokwi-cli`; nothing needs to be built.

For a browser demo, [`examples/arduino-esp32c3`](https://github.com/sunsided/lsm6dsv/blob/main/examples/arduino-esp32c3/README.md) has an
Arduino sketch and `diagram.json` to paste into a new wokwi.com project.

### Run the example locally

Needs [`wokwi-cli`](https://docs.wokwi.com/wokwi-ci/cli-installation) and a
`WOKWI_CLI_TOKEN` from the [Wokwi CI dashboard](https://wokwi.com/dashboard/ci):

```sh
sim/wokwi-chip/build.sh
cd examples/esp32c3
cargo build --release
wokwi-cli . --scenario scenarios/motion.yaml --timeout 30000
```

[`sim/wokwi-chip`](https://github.com/sunsided/lsm6dsv/blob/main/sim/wokwi-chip/README.md) describes building the chip and its pins;
[`examples/esp32c3`](https://github.com/sunsided/lsm6dsv/blob/main/examples/esp32c3/README.md) the wiring and the scenario.

## License

Licensed under any of the [EUPL-1.2](https://github.com/sunsided/lsm6dsv/blob/main/LICENSE-EUPL), [MIT](https://github.com/sunsided/lsm6dsv/blob/main/LICENSE-MIT) or [Apache-2.0](https://github.com/sunsided/lsm6dsv/blob/main/LICENSE-APACHE) licenses, at your option.
