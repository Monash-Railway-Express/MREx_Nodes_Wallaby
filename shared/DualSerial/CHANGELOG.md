# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.1.0] - 2026-12-25

### Added

- DualSerial can receive messages from the remote client over WiFi.

### Changed

- DualSerial inherits from HardwareSerial rather than Print.

### Fixed

- WiFi stations automatically attempt to reconnect if the connection is lost.
- Increase WiFi access point connection limit to the maximum 10.
- Send newline characters to the remote client.

## [1.0.0] - 2026-04-30

### Added

- DualSerial definition and implementation.
- README example code and use instructions.