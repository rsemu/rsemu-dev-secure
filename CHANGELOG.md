# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

`rsemu-dev-secure` was split out of [`rsemu`](https://github.com/rsemu/rsemu) after
rsemu 0.0.29. For the history of this code before 0.1.0, see
[rsemu's changelog](https://github.com/rsemu/rsemu/blob/master/CHANGELOG.md).

## [Unreleased]
## [0.2.17](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.16...v0.2.17) - 2026-12-20

### Added

- *(st31)* schedule NESCRYPT completion on the shared AutoRun clock
## [0.2.16](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.15...v0.2.16) - 2026-12-20

### Added

- *(st31)* sleep in WFE for the synthetic flash event wait
- *(st31)* pause CPU clocks while selected AES or EDES operations run
- *(st31)* drive IO0 and CLK pad pulls on resolved contact nets
- *(ataes132a)* model public INFO and synthetic identity reads over SPI and I2C
- *(st31)* check SRAM initialization and discard data on chip reset
- *(st31)* call the registered flash delay from synthetic busy waits
- *(st31)* compute code and data integrity CRCs on the SC000

### Fixed

- *(st31)* start the SRAM safe-state interval at the faulting read
- *(st31)* abort flash copy services on a source bus alarm
- *(st31)* retain the SRAM snapshot identity and bulk bus access
- *(st31)* run the STABLE watchdog at half AutoRun
- *(st31)* keep the watchdog frozen when restoring standby

### Other

- *(st31)* verify watchdog reload through the SEC step wire
- *(st31)* initialize guest counters before flash callback reads
- require rsemu-cpu-arm 0.4.12 for ST31 execution observers
## [0.2.15](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.14...v0.2.15) - 2026-12-20

### Added

- *(ataes132a)* model standard serial EEPROM commands over SPI and I2C
- *(st31)* time flash programming and erases through FSTAT
## [0.2.14](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.13...v0.2.14) - 2026-12-20

### Added

- *(st31)* clock IO0 contacts and retry T=0 characters on parity errors
## [0.2.13](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.12...v0.2.13) - 2026-12-20

### Added

- *(st31)* apply CLK_CTRL to the CPU, timers and flash reads
## [0.2.12](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.11...v0.2.12) - 2026-12-20

### Added

- *(st31)* model software IO0 drive, clock sampling and standby wake
- *(st31)* encode and receive inverse-convention IART characters
## [0.2.11](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.10...v0.2.11) - 2026-12-20

### Fixed

- *(st31)* wait for reset release on a wire that starts low
## [0.2.10](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.9...v0.2.10) - 2026-12-20

### Fixed

- *(st31)* gate disabled IART and NESCRYPT registers across warm resets
- *(st31)* hold IART wake status throughout reception
## [0.2.9](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.8...v0.2.9) - 2026-12-20

### Added

- *(st31)* enter standby from the idle service when the IART is idle

### Fixed

- *(st31)* preserve user OTP across page, block and sector erase requests
- *(st31)* keep supplied system tables in control of their own slots
- *(st31)* service reset and system calls inside the CPU budget
## [0.2.8](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.7...v0.2.8) - 2026-12-20

### Added

- *(st31)* schedule AES and EDES completion on the device clock
- *(st31)* charge flash read wait states above 15 MHz
- *(st31)* model flash driver state and system information calls
- *(at24c)* support CAT24C04 through CAT24C512 and persistent media

### Fixed

- *(st31h320)* wire the SC000 interrupt count, multiplier and device clocks
## [0.2.7](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.6...v0.2.7) - 2026-12-14

### Fixed

- *(dev-secure)* let machines set the TROPIC01 firmware versions
## [0.2.6](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.5...v0.2.6) - 2026-12-14

### Fixed

- *(dev-secure)* return a successful empty read for erased TROPIC01 user slots
## [0.2.5](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.4...v0.2.5) - 2026-12-13

### Other

- build device dependencies only for the components that need them
- publish releases using crates.io trusted publishing
- import device dependencies directly
- align contributor guidance with the split repositories
- show a runnable catalog example and the local checkout layout
## [0.2.4](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.3...v0.2.4) - 2026-12-13

### Added

- *(machine)* register the family version with the catalog
- expose the crate version for snapshot metadata

### Other

- require rsemu-core 0.2.3 for versioned registration
## [0.2.3](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.2...v0.2.3) - 2026-12-13

### Other

- move to rsemu-cpu-arm 0.4 and rsemu-cpu-x86 0.4
## [0.2.2](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.1...v0.2.2) - 2026-12-12

### Other

- move to rsemu-cpu-arm 0.3 and rsemu-cpu-x86 0.3
## [0.2.1](https://github.com/rsemu/rsemu-dev-secure/compare/v0.2.0...v0.2.1) - 2026-12-12

### Other

- move the ST31H320 board and ST25DV replay tests from rsemu
- point the usage snippet at the 0.2 series
- name this crate's path for nescrypt in st31-nescheck
## [0.2.0](https://github.com/rsemu/rsemu-dev-secure/compare/v0.1.0...v0.2.0) - 2026-12-11

### Fixed

- *(dev-optiga)* keep the rst and vcc sinks alive for the wire that holds them
- *(dev-atecc)* stamp a UART host's tokens with when they were on the wire

### Other

- start the 0.2 series with rsemu-core 0.2
- ask for every rsemu crate at 0.2
- *(dev-stm32-i2c-v2)* deliver an operation's edges whole on a wired link, and stay quiet between events
## [0.1.0](https://github.com/rsemu/rsemu-dev-secure/releases/tag/v0.1.0) - 2026-12-09

### Added

- First release as a crate of its own, split out of [rsemu](https://github.com/rsemu/rsemu) (`docs/split/design.md`, Phase B). The code's history is rsemu's: see its changelog.
