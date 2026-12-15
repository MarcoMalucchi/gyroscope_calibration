"""
PHOTOCELL ACQUISITION INTERFACE

Uses the existing classes:
    Logger
    StreamDecoder
    DataProcessor

Run:
    python main.py

Or specify Arduino's BLE address:
    python main.py --address XX:XX:XX:XX:XX:XX

The motor voltage is set manually.
The voltage supplied in START is recorded as acquisition metadata.

Plots retain all measurements from the current acquisition.
"""

import argparse
import asyncio
import json
import threading
import time

from datetime import datetime, timezone
from pathlib import Path
from queue import Queue, Empty

import matplotlib.pyplot as plt
import numpy as np

from bleak import BleakClient, BleakScanner

from logger import Logger, StreamDecoder
from processing import DataProcessor


# ------------------------------------------------------------
# BLE identifiers: these must match the firmware.
# ------------------------------------------------------------

SERVICE_UUID = "8d317100-8b5c-4c70-9a5c-335a8fc00000"

COMMAND_UUID = "8d317100-8b5c-4c70-9a5c-335a8fc00001"
STATUS_UUID = "8d317100-8b5c-4c70-9a5c-335a8fc00002"
DATA_UUID = "8d317100-8b5c-4c70-9a5c-335a8fc00003"
METADATA_UUID = "8d317100-8b5c-4c70-9a5c-335a8fc00004"
DETAILS_UUID = "8d317100-8b5c-4c70-9a5c-335a8fc00005"


HELP = """
Set the motor voltage manually, then enter:

    start 60 5 6.0

This requests:
    acquisition duration: 60 seconds
    settling time:         5 seconds
    motor supply voltage:  6.0 volts

Other commands:

    stop       Stop acquisition normally and wait for its footer.
    safety     Request SAFETY_STOP.
    clear      Request CLEAR_STOP after resolving the fault.
    status     Read firmware details.
    metadata   Read or retry the acquisition metadata.
    abandon    Release the local acquisition if its footer is unavailable.
    quit       Stop first if active; otherwise close the application.
    help       Display these commands.

SAFETY_STOP does not physically stop the manually powered motor.

All points remain visible until the next acquisition or window close.
"""


def terminal_reader(events):
    """
    Read operator commands without blocking the plotting window.

    Commands enter the shared queue and are handled on the main thread.
    """

    while True:
        try:
            line = input("command> ").strip()

        except (EOFError, KeyboardInterrupt):
            events.put(("input", "quit"))
            return

        events.put(("input", line))

        if line.lower() == "quit":
            return


class BluetoothConnection:
    """
    Handle BLE on a background thread running an asyncio event loop.

    Received notifications are placed in a thread-safe queue.
    Commands are serialized so their 20-byte chunks cannot interleave.
    """

    def __init__(self, address, events):
        self.address = address
        self.events = events

        self.loop = None
        self.client = None
        self.commands = None
        self.stop_event = None

        self.thread = threading.Thread(
            target=self._run,
            daemon=True,
        )

    def start(self):
        self.thread.start()

    def submit(self, command):
        """Schedule a command on the Bluetooth thread."""

        if (
            self.loop is None
            or self.commands is None
            or not self.thread.is_alive()
        ):
            raise RuntimeError("Bluetooth worker is unavailable.")

        self.loop.call_soon_threadsafe(
            self.commands.put_nowait,
            command,
        )

    def stop(self):
        """Ask the Bluetooth worker to disconnect."""

        if (
            self.loop is not None
            and self.stop_event is not None
            and self.thread.is_alive()
        ):
            self.loop.call_soon_threadsafe(self.stop_event.set)

    def _run(self):
        try:
            asyncio.run(self._connection())

        except Exception as error:
            self.events.put(("connection_error", str(error)))

        finally:
            self.events.put(("disconnected", None))

    async def _connection(self):
        self.loop = asyncio.get_running_loop()
        self.commands = asyncio.Queue()
        self.stop_event = asyncio.Event()

        device = self.address

        if not device:
            device = await BleakScanner.find_device_by_filter(
                lambda device, advertisement: SERVICE_UUID in [
                    uuid.lower()
                    for uuid in advertisement.service_uuids
                ],
                timeout=15,
            )

            if device is None:
                raise RuntimeError(
                    "Arduino service not found. Supply --address."
                )

        def disconnected_callback(client):
            self.loop.call_soon_threadsafe(self.stop_event.set)

        async with BleakClient(
            device,
            disconnected_callback=disconnected_callback,
        ) as client:

            self.client = client

            # Subscribe before permitting START.
            await client.start_notify(
                DATA_UUID,
                lambda sender, data: self.events.put(
                    ("data", bytes(data))
                ),
            )

            await client.start_notify(
                STATUS_UUID,
                lambda sender, data: self.events.put((
                    "status",
                    bytes(data)
                    .decode("ascii", errors="replace")
                    .strip("\0\r\n"),
                )),
            )

            # Arduino may already be READY before subscribing.
            initial_status = (
                bytes(await client.read_gatt_char(STATUS_UUID))
                .decode("ascii")
                .strip("\0\r\n")
            )

            self.events.put(("connected", initial_status))

            while not self.stop_event.is_set():
                try:
                    command = await asyncio.wait_for(
                        self.commands.get(),
                        timeout=0.1,
                    )

                except asyncio.TimeoutError:
                    continue

                try:
                    if command == "READ_METADATA":
                        raw = bytes(
                            await client.read_gatt_char(METADATA_UUID)
                        )

                        self.events.put(("metadata", json.loads(raw)))

                    elif command == "READ_DETAILS":
                        raw = bytes(
                            await client.read_gatt_char(DETAILS_UUID)
                        )

                        self.events.put(("details", json.loads(raw)))

                    else:
                        message = (command + "\n").encode("ascii")

                        for start in range(0, len(message), 20):
                            await client.write_gatt_char(
                                COMMAND_UUID,
                                message[start:start + 20],
                                response=True,
                            )

                        self.events.put(("sent", command))

                except Exception as error:
                    self.events.put((
                        "operation_error",
                        (command, str(error)),
                    ))


class Interface:
    """
    Coordinate acquisition, logging, processing and plots.

    All methods execute on the main GUI thread.
    """

    def __init__(self, connection, events, output):
        self.connection = connection
        self.events = events
        self.output = output

        self.connected = False
        self.state = "CONNECTING"
        self.active = False

        self.logger = None
        self.processor = None
        self.decoder = StreamDecoder()

        self.acquisition_id = None
        self.directory = None

        self.metadata_requested = False
        self.metadata_saved = False
        self.logging_failed = False

        self.ready_since = None
        self.warned_missing_footer = False

        self.origin_us = None

        # Parallel time coordinates for the processor's duration lists.
        self.times = {
            "rising": [],
            "falling": [],
            "holes": [],
        }

        self.dirty = False

        self.fig, self.axes = plt.subplots(
            2,
            2,
            figsize=(12, 8),
        )

        self.fig.canvas.manager.set_window_title(
            "Photocell acquisition"
        )

        self.fig.canvas.mpl_connect(
            "close_event",
            self._closed,
        )

        # Poll for incoming events. Redraw only when something changes.
        self.timer = self.fig.canvas.new_timer(interval=100)
        self.timer.add_callback(self.poll)
        self.timer.start()

        self.redraw()

    def _closed(self, event):
        if self.active and self.connected:
            try:
                self.connection.submit("STOP_ACQUISITION")
            except RuntimeError:
                pass

        print(
            "Window closed. Final records may be absent. "
            "SD acquisition may continue if disconnected."
        )

    def start_acquisition(self, words):
        if (
            not self.connected
            or self.state != "READY"
            or self.active
        ):
            raise ValueError(
                "START requires READY and completion of the previous "
                "acquisition, or explicit local abandonment."
            )

        if len(words) != 4:
            raise ValueError(
                "Use: start DURATION_SECONDS SETTLING_SECONDS MOTOR_VOLTS"
            )

        duration, settling, volts = map(float, words[1:])

        if not np.all(np.isfinite([duration, settling, volts])):
            raise ValueError("Parameters must be finite numbers.")

        duration_ms, settling_ms, motor_mv = [
            round(value * 1000)
            for value in (duration, settling, volts)
        ]

        if not (
            1 <= duration_ms <= 86_400_000
            and 0 <= settling_ms <= 86_400_000
            and 0 <= motor_mv <= 0xFFFFFFFF
        ):
            raise ValueError(
                "Duration: 0.001–86400 s; settling: 0–86400 s. "
                "Voltage must be nonnegative and fit uint32 millivolts."
            )

        # Increasing IDs across normal application restarts.
        self.acquisition_id = max(
            int(time.time()),
            (self.acquisition_id or 0) + 1,
        )

        stamp = datetime.now(timezone.utc).strftime(
            "%Y%m%dT%H%M%S_%fZ"
        )

        self.directory = (
            self.output / f"{stamp}_acq_{self.acquisition_id}"
        )

        # Prepare storage before sending START.
        self.logger = Logger(self.directory)

        request = {
            "acquisition_id": self.acquisition_id,
            "duration_ms": duration_ms,
            "settling_ms": settling_ms,
            "motor_mV": motor_mv,
        }

        # These are Python's requested settings. Arduino's actual
        # metadata are saved separately after START is accepted.
        with (self.directory / "request.json").open(
            "x",
            encoding="utf-8",
        ) as file:
            json.dump(request, file, indent=4)

        self.processor = DataProcessor()

        # Keep the connection's decoder to preserve partial bytes.
        self.times = {
            "rising": [],
            "falling": [],
            "holes": [],
        }

        self.origin_us = None
        self.metadata_requested = False
        self.metadata_saved = False
        self.logging_failed = False

        self.ready_since = None
        self.warned_missing_footer = False

        self.active = True

        self.connection.submit(
            f"SET_TIME {int(time.time() * 1000)}"
        )

        self.connection.submit(
            f"START {self.acquisition_id} "
            f"{duration_ms} {settling_ms} {motor_mv}"
        )

        self.dirty = True

        print("Saving acquisition to:", self.directory)

    def handle_input(self, line):
        words = line.split()

        if not words:
            return

        command = words[0].lower()

        if command == "start":
            self.start_acquisition(words)

        elif command in {
            "stop", "safety", "clear", "status", "metadata"
        }:
            if not self.connected:
                raise ValueError("Bluetooth is disconnected.")

            commands = {
                "stop": "STOP_ACQUISITION",
                "safety": "SAFETY_STOP",
                "clear": "CLEAR_STOP",
                "status": "READ_DETAILS",
                "metadata": "READ_METADATA",
            }

            self.connection.submit(commands[command])

        elif command == "abandon":
            self.active = False

            print(
                "Local acquisition released without claiming completion. "
                "Previously saved files are retained."
            )

        elif command == "quit":
            if self.active:
                self.connection.submit("STOP_ACQUISITION")

                print(
                    "Stop requested. Wait for the footer, then enter quit "
                    "again. Use abandon if completion is unavailable."
                )

            else:
                self.connection.stop()
                plt.close(self.fig)

        elif command == "help":
            print(HELP)

        else:
            raise ValueError("Unknown command. Enter help.")

    def process_frames(self, frames):
        for frame in frames:
            if (
                not self.active
                or frame.acquisition_id != self.acquisition_id
            ):
                print(
                    "Ignored frame outside current acquisition:",
                    frame,
                )
                continue

            if not self.logging_failed:
                self.logger.write_frame(frame)

            if frame.frame_type == "BEGIN":
                self.origin_us = frame.timestamp_us

            if frame.frame_type != "EDGE":
                continue

            if self.origin_us is None:
                # Fallback if BEGIN was not received.
                self.origin_us = frame.timestamp_us

            before = [
                len(self.processor._rising_distances),
                len(self.processor._falling_distances),
                len(self.processor._holes),
            ]

            self.processor.collect_timestamps([frame])
            self.processor.compute_differences()

            after = [
                len(self.processor._rising_distances),
                len(self.processor._falling_distances),
                len(self.processor._holes),
            ]

            # Associate a new duration with the edge that completed it.
            for key, old_length, new_length in zip(
                self.times,
                before,
                after,
            ):
                if new_length > old_length:
                    self.times[key].append(
                        (frame.timestamp_us - self.origin_us) / 1e6
                    )

            self.dirty = True

    def handle_event(self, kind, value):
        if kind == "input":
            self.handle_input(value)

        elif kind == "connected":
            self.connected = True
            self.state = value

            print("Connected; Arduino status:", value)

        elif kind == "status":
            print("Arduino:", value)

            states = {
                "READY",
                "SETTLING",
                "MEASURING",
                "STOPPING",
                "SAFETY_STOPPED",
                "INITIALIZING",
            }

            if value in states:
                self.state = value

            if (
                self.active
                and value in {"SETTLING", "MEASURING"}
                and not self.metadata_requested
            ):
                self.connection.submit("READ_METADATA")
                self.metadata_requested = True

            if (
                self.active
                and value in {"READY", "SAFETY_STOPPED"}
            ):
                self.ready_since = time.monotonic()

            self.dirty = True

        elif kind == "metadata":
            if not isinstance(value, dict):
                raise ValueError(
                    "Metadata characteristic did not contain a dictionary."
                )

            if (
                self.logger is not None
                and value.get("acquisition_id") == self.acquisition_id
            ):
                if not self.metadata_saved:
                    self.logger.save_metadata(value)
                    self.metadata_saved = True

                    print("Firmware metadata saved.")

            else:
                print(
                    "Metadata do not match the current acquisition:",
                    value,
                )

        elif kind == "data":
            frames, footer = self.decoder.feed(value)

            self.process_frames(frames)

            if footer is not None and self.active:
                if not self.logging_failed:
                    self.logger.save_footer(footer)

                self.active = False

                print("Acquisition footer:", footer)

                print(
                    "Decoder discarded bytes on this connection:",
                    self.decoder.discarded_bytes,
                )

                self.dirty = True

        elif kind == "disconnected":
            self.connected = False
            self.state = "DISCONNECTED"

            print(
                "Disconnected. Local files retained. "
                "Missing footer means incomplete reception."
            )

            self.dirty = True

        elif kind == "operation_error":
            print("BLE operation failed:", value)

        elif kind == "connection_error":
            print("Connection failed:", value)

        elif kind == "details":
            print(json.dumps(value, indent=2))

        elif kind == "sent":
            print("Sent:", value)

    def poll(self):
        # Limit the work per callback to keep the GUI responsive.
        for _ in range(500):
            try:
                kind, value = self.events.get_nowait()

            except Empty:
                break

            try:
                self.handle_event(kind, value)

            except OSError as error:
                self.logging_failed = True

                print(
                    "FILE ERROR:",
                    error,
                    "Further acquisition writes disabled.",
                )

                if self.connected and self.active:
                    self.connection.submit("STOP_ACQUISITION")

            except Exception as error:
                print("ERROR:", error)

        if (
            self.active
            and self.ready_since is not None
            and time.monotonic() - self.ready_since > 10
            and not self.warned_missing_footer
        ):
            print(
                "Footer not received. Files retained. "
                "Use metadata to retry the metadata read; "
                "abandon releases the local acquisition."
            )

            self.warned_missing_footer = True

        if self.dirty:
            self.redraw()
            self.dirty = False

    def redraw(self):
        for axis in self.axes.flat:
            axis.clear()

        trend, histogram, widths, width_histogram = self.axes.flat

        if self.processor is not None:
            series = (
                (
                    "rising",
                    self.processor._rising_distances,
                    "Rising–rising",
                ),
                (
                    "falling",
                    self.processor._falling_distances,
                    "Falling–falling",
                ),
            )

            for key, values, label in series:
                if values:
                    seconds = np.asarray(values) / 1e6

                    trend.plot(
                        self.times[key],
                        seconds,
                        ".",
                        label=label,
                    )

                    histogram.hist(
                        seconds,
                        bins="auto",
                        histtype="step",
                        label=label,
                    )

            if self.processor._holes:
                seconds = np.asarray(self.processor._holes) / 1e6

                widths.plot(
                    self.times["holes"],
                    seconds,
                    ".",
                )

                width_histogram.hist(
                    seconds,
                    bins="auto",
                    histtype="step",
                )

        trend.set(
            xlabel="Time since capture start [s]",
            ylabel="Same-edge interval [s]",
        )

        histogram.set(
            xlabel="Same-edge interval [s]",
            ylabel="Count",
        )

        widths.set(
            xlabel="Time since capture start [s]",
            ylabel="HIGH pulse duration [s]",
        )

        width_histogram.set(
            xlabel="HIGH pulse duration [s]",
            ylabel="Count",
        )

        for axis in (trend, histogram):
            if axis.get_legend_handles_labels()[0]:
                axis.legend()

        self.fig.suptitle(
            f"Arduino: {self.state} | "
            f"acquisition: {self.acquisition_id or 'none'}"
        )

        self.fig.tight_layout()
        self.fig.canvas.draw_idle()


def main():
    parser = argparse.ArgumentParser(
        description="Photocell acquisition interface."
    )

    parser.add_argument(
        "--address",
        help="Arduino BLE address; otherwise discover its service.",
    )

    parser.add_argument(
        "--output",
        type=Path,
        default=Path("data"),
        help="Parent directory for acquisition directories.",
    )

    args = parser.parse_args()

    events = Queue()

    connection = BluetoothConnection(
        args.address,
        events,
    )

    interface = Interface(
        connection,
        events,
        args.output,
    )

    print(HELP)

    threading.Thread(
        target=terminal_reader,
        args=(events,),
        daemon=True,
    ).start()

    connection.start()

    try:
        plt.show()

    finally:
        connection.stop()
        connection.thread.join(timeout=3)


if __name__ == "__main__":
    main()