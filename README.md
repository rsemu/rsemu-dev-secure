# rsemu-dev-secure

[![CI](https://github.com/rsemu/rsemu-dev-secure/actions/workflows/ci.yml/badge.svg)](https://github.com/rsemu/rsemu-dev-secure/actions/workflows/ci.yml)
[![crates.io](https://img.shields.io/crates/v/rsemu-dev-secure.svg)](https://crates.io/crates/rsemu-dev-secure)
[![docs.rs](https://img.shields.io/docsrs/rsemu-dev-secure)](https://docs.rs/rsemu-dev-secure)
[![License: MIT](https://img.shields.io/badge/license-MIT-blue.svg)](LICENSE)

Secure elements and NFC controllers for the rsemu emulator.

Part of [rsemu](https://github.com/rsemu/rsemu), a multiplatform emulator in
pure Rust built bottom-up on a generic framework. rsemu is split into one
crate per family (CPU cores, device families, buses, host frontends), each in
its own repository under [github.com/rsemu](https://github.com/rsemu), so a
program can depend on exactly the parts it runs. `rsemu` itself is the CLI and
browser frontend over all of them.

## Using it

Add these dependencies to `Cargo.toml`.

```toml
[dependencies]
rsemu-core = "0.2"
rsemu-dev-secure = { version = "0.2", features = ["dev-at24c"] }
```

Put this in `src/main.rs` and run `cargo run` to check the registered classes.

```rust
use rsemu_core::machine::Catalog;

fn main() -> rsemu_core::Result<()> {
    let mut catalog = Catalog::new();
    rsemu_dev_secure::register(&mut catalog)?;
    assert!(catalog.registry().get("atmel.at24c").is_some());
    Ok(())
}
```

Component features include `dev-at24c`, `dev-ataes132a`, `dev-atecc`, `dev-ds28c36`,
`dev-optiga`, `dev-st21nfc`, `dev-st25dv`, `dev-st25r3916`, `dev-st31`,
`dev-tropic01`, `machine-st31h320`.
The only default feature is `std`. See [Cargo.toml](Cargo.toml) for the full
feature list. For a `no_std` build with `alloc`, set `default-features = false`
on both dependencies and keep the component features you need.

The rsemu dependencies declared by this crate are `rsemu-core`, `rsemu-bus`,
`rsemu-cpu-arm`.

### ATAES132A public identification

Enable `dev-ataes132a` for an unprovisioned synthetic part with 4 KiB of
user EEPROM. An example machine declaration is

```text
object eeprom "atmel.ataes132a" { bus = "spi", cs = 0, serial = 1 }
```

For I²C use `interface = "i2c"` and the seven-bit `address` (default
`0x50`) in place of `cs`. Give each part its own public `serial` value
(default 1). Bit n of `protected-zones` denies standard access to user
zone n. The same bus handles ordinary EEPROM operations and identification.

Write a byte to `0xffe0` to reset the command and response pointers. Write
`09 0c 00 00 06 00 00 a9 e7` to `0xfe00` for INFO DeviceNum. A complete
request with a valid CRC returns status `0x40` at `0xfff0` and a response
of `06 00 0a 00 44 00` at `0xfe00`. Device number `0x0a` comes from
[Microchip's ATAES132A datasheet](https://ww1.microchip.com/downloads/en/DeviceDoc/atmel-8914-cryptoauth-ataes132a-datasheet.pdf),
Table O-2. Revision `0x00` is synthetic. INFO also reports ChipState,
NoAuth and a zero MAC count. Commands and responses can span transfers.
Incomplete or corrupt blocks set CRCE and produce no response.

BlockRead is limited to the public serial at `0xf000`–`0xf007` (most
significant byte first) and the device number at `0xf01a`. Standard
reads hide the configuration and key areas. Authentication, key operations,
provisioning and configuration writes are refused. Commands complete at
STOP or CS release. Sleep and processing delays are unmodelled.

Snapshots retain the public identity, staged writes and command and
response positions. Restore with the same serial. Older snapshots use
serial 1 and start in the power-up state.

## Developing

Clone [rsemu-dev](https://github.com/rsemu/rsemu-dev) and run these commands
from its root.

```sh
./clone-all.sh
cd crates/rsemu-dev-secure
cargo test --all-features
```

The script checks out the crates side by side and writes
`crates/.cargo/config.toml`. Run Cargo inside the crate directory to use
the local dependencies. Each checkout has its own Git history.

See [the project guidelines](https://github.com/rsemu/rsemu/blob/master/CLAUDE.md)
for design rules, source provenance and commit conventions.

## License

MIT. See [LICENSE](LICENSE).
