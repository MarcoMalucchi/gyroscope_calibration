# Gyroscope calibration

Firmware and Python software for a rotating-platform gyroscope calibration setup developed within the J2050 AOCS project.

The current phase characterises the optical signal from a perforated phonic wheel before using it as an angular-velocity reference for gyroscope calibration.

An Arduino Nano ESP32 captures the timestamps of rising and falling photocell edges, records them on an SD card, and transmits them to a computer over Bluetooth Low Energy (BLE). The motor is controlled manually through an external power supply.

## Development status

The repository contains several firmware revisions. The latest numbered revision is `photocells_firmware_v3.ino`, which implements readable commands, buffered edge acquisition, SD recording, and stop handling using communication/file protocol version 2.

The three Python files are currently empty placeholders. Their intended responsibilities are described below.

## Repository structure

| Path | Contents or intended responsibility |
| --- | --- |
| `firmware/photocells_control_system/` | Arduino firmware revisions for the photocell experiment. |
| `main.py` | BLE communication, handshake, acquisition settings, status handling, and cumulative live plots. |
| `logger.py` | Frame representation, byte-stream assembly, CRC validation, decoding, and storage of acquisition metadata and events. |
| `processing.py` | Calculation of edge intervals and pulse widths, with state retained between received batches and invalid intervals flagged. |
| `environment.yml` | Conda specification for the `gyro_cal` environment. |
| `.gitignore` | Excludes Python caches, notebook checkpoints, acquisition data under `data/`, and local firmware experiment folders. |
| `README.md` | Project overview, repository organisation, and setup instructions. |

### Firmware revisions

The following sketches currently reside in `firmware/photocells_control_system/`.

| File | Role |
| --- | --- |
| `photocells_control_system.ino` | Initial firmware framework and early workflow description. |
| `photocells_firmware.ino` | Earlier implementation with numeric commands and 20-byte protocol-v1 records. |
| `photocells_firmware_v2.ino` | Protocol-v2 implementation with readable commands and named record types. |
| `photocells_firmware_v3.ino` | Latest numbered revision, with expanded documentation, improved formatting, and the BLE transmission-failure counter in the footer. |

The filename suffix identifies the source revision. Both `v2` and `v3` use protocol version 2.

## Acquisition workflow

1. Power the board. Successful initialisation leads to `READY`.
2. Connect a BLE client and subscribe to status and data notifications.
3. Set the motor supply manually.
4. Send `START` with the acquisition settings.
5. Arduino waits in `SETTLING`, then captures both photocell edge directions in `MEASURING`.
6. When the configured duration expires or stopping is requested, Arduino enters `STOPPING`, processes buffered events, and attempts file finalisation.
7. Normal completion returns to `READY`. A safety stop ends in latched `SAFETY_STOPPED`.
8. Adjust the motor setting and start another acquisition with a new ID.

The firmware monitors the battery and the active-LOW stop button. A firmware stop disables acquisition; the operator remains responsible for stopping the motor.

BLE disconnection allows SD recording to continue. Recovery of missing computer-side data uses the complete SD acquisition.

### State machine

| State | Purpose |
| --- | --- |
| `INITIALIZING` | Initialise peripherals and check startup conditions. |
| `READY` | Wait for acquisition commands while monitoring the system. |
| `SETTLING` | Wait for the configured delay before enabling capture. |
| `MEASURING` | Capture, record, and transmit photocell events. |
| `STOPPING` | Disable capture, drain pending events, and finish recording. |
| `SAFETY_STOPPED` | Remain stopped until an explicit recovery request passes the required checks. |

## Commands

Commands are case-sensitive text terminated by a newline. The current command characteristic accepts chunks of up to 20 bytes.

### Starting an acquisition

```text
START <acquisition_id> <duration_ms> <settling_ms> <motor_mV>
```

| Argument | Meaning |
| --- | --- |
| `acquisition_id` | Positive identifier that increases within one board boot. |
| `duration_ms` | Recording duration in milliseconds, measured after settling. |
| `settling_ms` | Delay before edge capture, in milliseconds. Zero skips the wait. |
| `motor_mV` | Operator-entered motor voltage in millivolts, saved as metadata. |

For example,

```text
START 1 54000 10000 6000
```

requests acquisition 1, with 10 seconds of settling followed by 54 seconds of recording, and stores an entered motor voltage of 6 V.

Arduino enforces the recording duration locally. The voltage argument does not control the motor.

### Other commands

| Command | Purpose |
| --- | --- |
| `SET_TIME <unix_ms>` | Supply a calendar-time reference as Unix milliseconds. |
| `GET_STATUS` | Refresh the current status and detailed-status snapshot. |
| `STOP_ACQUISITION` | End an active acquisition normally. |
| `SAFETY_STOP` | Request a latched safety stop. |
| `CLEAR_STOP` | Attempt recovery from `SAFETY_STOPPED`. |
| `END_SESSION` | Finish an active acquisition, or acknowledge the request while idle. |

`ACCEPTED` acknowledges a command. Subsequent state updates and ending records report acquisition progress and completion.

The opening comment in the latest firmware documents argument limits, BLE UUIDs, responses, and the complete record format.

## Recorded data

Each optical event contains an event sequence number, an integer Arduino timestamp in microseconds, the pin level, and the acquisition ID.

Protocol-v2 binary frames occupy 27 bytes and use readable type labels.

| Record type | Meaning |
| --- | --- |
| `BEGIN` | Acquisition start reference. |
| `EDGE` | One rising or falling photocell transition. |
| `END` | Capture endpoint and detected-event count. |
| `SUMMARY` | Lost-event and BLE submission-failure counters. |

Each SD file contains a JSON metadata header, binary records, and a final JSON footer. Filenames are allocated sequentially, starting from `/P000001.BIN`.

The footer includes the stop reason, SD status, and `ble_unconfirmed` counter. That counter describes unsuccessful BLE submissions and does not establish whether the receiving computer saved every transmitted record.

Frames can span BLE notifications. The receiving software must reconstruct the byte stream and validate CRCs and sequence numbers.

Hole and revolution identification are derived afterwards from the timestamps and the wheel's three closely spaced marker holes.

## Python environment

The project environment is named `gyro_cal` and contains:

- Python 3.12
- NumPy
- Matplotlib
- Bleak

Modules such as `asyncio`, `threading`, `queue`, `dataclasses`, `struct`, and `json` are included with Python.

### Create the environment

Run from the repository directory.

```bash
conda env create -f environment.yml
conda activate gyro_cal
```

If `environment.yml` contains a machine-specific `prefix` line, remove it before recreating the environment on another computer.

### Activate an existing environment

```bash
conda activate gyro_cal
```

### Check the dependencies

```bash
python -c "import numpy, matplotlib, bleak; print('Imports successful')"
```

### Apply changes to the environment specification

```bash
conda env update -n gyro_cal -f environment.yml
```

After intentionally adding dependencies, export the explicitly requested packages.

```bash
conda activate gyro_cal
conda env export --from-history > environment.yml
```

Remove any machine-specific `prefix` line before committing the specification.

The Python entry point will become runnable as implementation progresses.

## Firmware setup

Use Arduino IDE with the **Arduino Nano ESP32** board selected and the ArduinoBLE, SPI, and SD dependencies available.

The firmware directory currently contains multiple complete sketches with repeated definitions. For compilation, place the selected revision in its own Arduino sketch folder, with the primary `.ino` file matching the folder name.

For example, copy the contents of `photocells_firmware_v3.ino` into a separate sketch located at:

```text
photocells_firmware_v3/photocells_firmware_v3.ino
```

Before acquisition:

- Configure `BATTERY_DIVIDER_GAIN` for the installed voltage divider.
- Check battery thresholds and calibration against the actual setup.
- Confirm the selected board and pin assignments.
- Verify compilation and operation on the hardware.

A divider gain of zero inhibits acquisition.

## Planned processing and visualisation

The Python interface will accumulate the complete acquisition and update the plots as newly decoded events arrive.

The processing module will calculate:

- Time intervals between successive rising edges.
- Time intervals between successive falling edges.
- Pulse widths from corresponding rising and falling edges.
- Time coordinates for the derived measurements.
- Validity information for missing records and incomplete pulses.

Live plots will retain all points from the current acquisition. Histograms will use the complete accumulated dataset.

A separate offline analysis script is planned for hole/revolution colour maps and further spectral analysis. Raw edge timestamps will be retained so that processing and marker recognition can be revisited.
