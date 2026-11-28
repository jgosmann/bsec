# Changelog
All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [Unreleased]

### Added

* `no_std` support. The crate no longer requires the Rust standard library.
  Disable default features (`default-features = false`) to build it as
  `no_std`. The crate is **allocation-free** and requires no global allocator;
  all buffers are provided by the caller or live on the stack.

### Changed

* Added a `std` feature (enabled by default) gating the
  `clock::TimePassed` clock, which relies on `std::time::Instant`. The
  `use-bme680` feature now implies `std`.
* BREAKING: the crate no longer uses `alloc`. Methods that previously returned
  a `Vec` now take a caller-provided buffer and return the filled sub-slice:
    * `Bsec::update_subscription` takes a `&mut [SubscriptionScratch]` scratch
      buffer and a `&mut [RequiredInput; BSEC_MAX_PHYSICAL_SENSOR]` output
      buffer.
    * `Bsec::process_last_measurement` takes a
      `&mut [Output; MAX_VIRTUAL_SENSORS]` output buffer.
    * `Bsec::get_state` and `Bsec::get_configuration` take a `&mut [u8; N]`
      buffer (`N` = `BSEC_MAX_STATE_BLOB_SIZE` / `BSEC_MAX_PROPERTY_BLOB_SIZE`).
* BREAKING: `BmeSensor::get_measurement` now writes into a caller-provided
  `&mut [Input]` buffer and returns the number of inputs written, instead of
  returning a `Vec<Input>`.
* Added the `MAX_VIRTUAL_SENSORS` constant and the `SubscriptionScratch` type.


## [0.6.0] - 2024-10-19

### Changed

* BREAKING (if using the `use-bme680` feature): update `embedded-hal` to version
  1.


## [0.5.0] - 2023-02-12

### Changed

* Change implementation to compile against BSEC 1.4.9.2 (instead of 1.4.8.0).


## [0.4.1] - 2023-02-12

### Fixed

* Fix compilation of `bme680` module by adding `delay` arguments.


## [0.4.0] - 2023-02-12

### Changed

* Update dependencies. In particular, [bme680](https://crates.io/crates/bme680)
  to version 0.6.0 where methods now requires an additional `delay` argument.


## [0.3.1] - 2021-11-09

### Fixed

* Memory orderings for aquireing and releasing BSEC have been slightly relaxed.
* Memory orderings for the `FakeClock` (only used in tests) have been relaxed.


## [0.3.0] - 2021-05-15

### Added

* Support for the `HeatSource` and `DisableBaselineTracker` *Bosch BSEC* inputs
  in the `Bme680Sensor`.
* `SubscriptionRequest` is now hashable.

### Changed

* The `Bme680Sensor` cannot be instantiated directly anymore, but is created
  with the `Bme680SensorBuilder`.


## [0.2.0] - 2021-05-10

### Changed

* The `bsec::clock::test_support::FakeClock` is now `Sync`.


## [0.1.2] - 2021-05-04

Try to get documentation to build on docs.rs.


## [0.1.1] - 2021-05-04

Try to get documentation to build on docs.rs.


## [0.1.0] - 2021-05-04

Initial release.


[Unreleased]: https://github.com/jgosmann/bsec/compare/v0.6.0...HEAD
[0.6.0]: https://github.com/jgosmann/bsec/compare/v0.5.0...v0.6.0
[0.5.0]: https://github.com/jgosmann/bsec/compare/v0.4.1...v0.5.0
[0.4.1]: https://github.com/jgosmann/bsec/compare/v0.4.0...v0.4.1
[0.4.0]: https://github.com/jgosmann/bsec/compare/v0.3.1...v0.4.0
[0.3.1]: https://github.com/jgosmann/bsec/compare/v0.3.0...v0.3.1
[0.3.0]: https://github.com/jgosmann/bsec/compare/v0.2.0...v0.3.0
[0.2.0]: https://github.com/jgosmann/bsec/compare/v0.1.2...v0.2.0
[0.1.2]: https://github.com/jgosmann/bsec/compare/v0.1.1...v0.1.2
[0.1.1]: https://github.com/jgosmann/bsec/compare/v0.1.0...v0.1.1
[0.1.0]: https://github.com/jgosmann/bsec/releases/tag/v0.1.0
