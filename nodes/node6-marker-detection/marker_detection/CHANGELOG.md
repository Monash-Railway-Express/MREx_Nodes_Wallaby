# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.0.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.3.2] - 2026-12-10
### Changed 
  Function headers and formatting to standards

## [1.3.1] - 2026-12-10
### Changed 
  ChangeLocation() cleaned nested if statements
### Added 
  Function headers 
  New helper function ChallengeCheck

## [1.3.0] - 2026-12-10
### Changed 
  SendStandStill function now contains SDO calls using new standStillFlag variable 
  HandleLocationAnnoucement function now only contains annoucement triggers - with updates to standStillFlag
### Added 
  New Doxygen headers for related functions

## [1.2.0] - 2026-12-4
### Removed
  lastSensorMs from HandleAutostop as unessassaary SDO checks
  autostopLatched and sensorConfirmCount as global variables
  all autostop checks from OperationalMode()
### Changed 
  autostopLatched and sensorConfirmCount are static in HandleAutostop function 
  HandleAutostop now decides IF to run ReadSensor
  Moves the reset of autostop variables into HandleAutostop

## [1.1.5] - 2026-12-4
### Changed
  All used CanMREx variables and functions updated to 2.0.0 release

## [1.1.4] - 2026-12-3
### Added
  New header for marker detection file and moved all global and function prototypes 
### Changed 
  Function names adhere to conventions

## [1.1.3] - 2026-10-19
### Changed
  Use common header file

## [1.1.2] - 2026-05-30
### Added
  Location announcement SDO automatically hard-sets itself in certain challenge modes (eg. autostop, traction)

## [1.1.1] - 2026-05-27
### Changed
  Location announcement SDO properly increments now.

## [1.1.0] - 2026-05-19
### Added 
  Added train location announcement system using od_location_counter (OD 0x1051:00).
  Implemented location-based audio trigger handling for passing and standstill announcements.
  Added _HandleLocationAnnoucement() state handler for automatic announcement dispatch.
  Added _ChangeLocation() marker detection routine to increment train location state.
  Added _SendPassing() helper function to transmit passing announcements to Audio Node.
  Added _SendStandStill() helper function to transmit standstill announcements when train speed is zero.
  Added OD variable:
    od_location_counter (0x1051:00) — current train location index.
  Added OD variable:
    od_true_speed (0x606C:00) — true motor speed received via RPDO1.
    
