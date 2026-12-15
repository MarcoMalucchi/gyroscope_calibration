import binascii
import json
from pathlib import Path
import csv

class Frame:
    """
    Decode and represent one binary frame from firmware protocol version 2.

    Frame layout
    ------------
    Bytes 0-7    : ASCII frame type, padded with zero bytes.
    Bytes 8-11   : EDGE sequence number, END detected-edge count,
                   SUMMARY lost-edge count, or zero for BEGIN.
    Bytes 12-19  : BEGIN/EDGE/END timestamp, or SUMMARY BLE counter.
    Byte 20      : Edge level, or zero for other frame types.
    Bytes 21-24  : Unsigned 32-bit acquisition ID.
    Bytes 25-26  : Unsigned 16-bit CRC.

    All multi-byte integers use little-endian order.

    This class checks one record's integrity and field values.
    Sequence continuity and relationships between records must be checked
    separately by the stream/acquisition processing code.
    """

    # Class attributes shared by all Frame instances.
    FRAME_SIZE = 27
    CRC_INITIAL = 0xFFFF
    VALID_TYPES = frozenset({"BEGIN", "EDGE", "END", "SUMMARY"})

    def __init__(self, raw_frame: bytes):
        """
        Construct a Frame from a complete binary record.

        Raises
        ------
        TypeError
            The input is not a supported bytes-like object.
        ValueError
            The length, CRC, type label, or field values are invalid.
        """

        if not isinstance(raw_frame, (bytes, bytearray, memoryview)):
            raise TypeError("raw_frame must be bytes, bytearray, or memoryview.")

        raw_frame = bytes(raw_frame)    # Keep an immutable copy

        if not self.validate_frame(raw_frame):
            raise ValueError("Frame CRC does not match.")   # validate_frame also checks that exactly 27 bytes were sent

        self._raw = raw_frame

        # Extract the frame type and remove its trailing zero padding.
        type_bytes = raw_frame[0:8]

        try:
            frame_type = type_bytes.rstrip(b"\0").decode("ascii")
        except UnicodeDecodeError as error:
            raise ValueError("Frame type is not valid ASCII.") from error

        if frame_type not in self.VALID_TYPES:
            raise ValueError(f"Unknown frame type: {frame_type!r}.")

        # Require the exact zero-padded representation used by Arduino.
        expected_type_bytes = frame_type.encode("ascii").ljust(8, b"\0")

        if type_bytes != expected_type_bytes:
            raise ValueError("Invalid padding in the frame-type field.")

        self._frame_type = frame_type

        # These fields have different meanings for different frame types.
        # Store them internally under neutral names.
        self._sequence_or_count = int.from_bytes(
            raw_frame[8:12],
            byteorder="little",
            signed=False,
        )

        self._payload = int.from_bytes(
            raw_frame[12:20],
            byteorder="little",
            signed=False,
        )

        # Indexing bytes already returns an integer between 0 and 255.
        self._value = raw_frame[20]

        self._acquisition_id = int.from_bytes(
            raw_frame[21:25],
            byteorder="little",
            signed=False,
        )

        self._received_crc = int.from_bytes(
            raw_frame[25:27],
            byteorder="little",
            signed=False,
        )

        # A matching CRC does not guarantee meaningful field values.
        self._validate_fields()

    @staticmethod
    def validate_frame(raw_frame: bytes) -> bool:
        """
        Compare the received CRC with a CRC calculated from bytes 0–24.

        An incorrect length raises ValueError.
        A complete record with a mismatching CRC returns False.
        """
        if len(raw_frame) != Frame.FRAME_SIZE:
            raise ValueError(
                f"A complete frame must contain {Frame.FRAME_SIZE} bytes; "
                f"received {len(raw_frame)}."
            )

        received_crc = int.from_bytes(raw_frame[25:27], byteorder="little", signed=False)

        calculated_crc = binascii.crc_hqx(raw_frame[:25], Frame.CRC_INITIAL)

        return calculated_crc == received_crc


    def _validate_fields(self) -> None:
        """Check field rules specific to the firmware's record format."""
        if self._acquisition_id == 0:
            raise ValueError("Acquisition ID must be positive.")

        if self._frame_type == "EDGE":
            if self._sequence_or_count == 0:
                raise ValueError("An EDGE sequence number must be positive.")

            if self._value not in (0, 1):
                raise ValueError("An EDGE level must be either 0 or 1.")

        else:
            # BEGIN, END, and SUMMARY reserve this byte as zero.
            if self._value != 0:
                raise ValueError(
                    f"The value byte must be zero for "
                    f"{self._frame_type} frames."
                )

        if self._frame_type == "BEGIN":
            if self._sequence_or_count != 0:
                raise ValueError("A BEGIN sequence field must be zero.")

    # Properties common to every frame type.
    # No setters are defined, so these public properties are read-only.

    @property
    def raw(self) -> bytes:
        # Return the original binary record, including its CRC
        return self._raw

    @property
    def frame_type(self) -> str:
        # Return the frame type
        return self._frame_type

    @property
    def acquisition_id(self) -> int:
        """Return the acquisition identifier."""
        return self._acquisition_id

    @property
    def received_crc(self) -> int:
        """Return the CRC stored in the received record."""
        return self._received_crc

    # Properties that interpret fields according to the frame type.

    # Both EDGE and END
    @property
    def timestamp_us(self) -> int:
        """
        Return the relative timestamp for BEGIN, EDGE, or END.

        SUMMARY uses this field for a counter and has no timestamp.
        """
        if self._frame_type == "SUMMARY":
            raise ValueError("SUMMARY-type fram does not contain a timestamp")

        return self._payload

    # Specifically EDGE
    @property
    def sequence_number(self) -> int:
        """Return the event number of an EDGE frame."""
        if self._frame_type != "EDGE":
            raise ValueError("sequence_number requires an EDGE frame.")

        return self._sequence_or_count

    @property
    def level(self) -> int:
        """Return the recorded digital level of an EDGE event at the time of detenction"""
        if self._frame_type != "EDGE":
            raise ValueError("level requires an EDGE frame.")

        return self._value

    @property
    def edge_type(self) -> str:
        """Returns RISING or FALLING for an EDGE frame event"""
        if self._frame_type != "EDGE":
            raise ValueError("edge_type requires an EDGE frame.")   #maybe a little bit of redundancy here considering that also level checks if the fram is actually EDGE

        return "RISING" if self.level == 1 else "FALLING"

    # Specifically END
    @property
    def detected_edges(self) -> int:
        """
        Return the detected-edge count reported by END.

        This includes an event that could not be buffered if overflow occurred.
        """
        if self._frame_type != "END":
            raise ValueError("detected_edges require an END-type frame.")

        return self._sequence_or_count

    # Specifically SUMMARY
    @property
    def lost_edges(self) -> int:
        """Return the buffer-overflow loss count reported by SUMMARY."""
        if self._frame_type != "SUMMARY":
            raise ValueError("lost_edges requires a SUMMARY frame.")

        return self._sequence_or_count

    @property
    def ble_unsent(self) -> int:
        """
        Return SUMMARY's BLE submission-failure count.

        This is sampled before transmitting SUMMARY itself.
        It does not confirm whether the computer saved submitted records.
        """
        if self._frame_type != "SUMMARY":
            raise ValueError("ble_unsent requires a SUMMARY frame.")

        return self._payload

    def __repr__(self) -> str:
        """Provide a readable representation for printing and inspection."""

        fields = [
            f"frame_type={self._frame_type!r}",
            f"acquisition_id={self.acquisition_id}",
        ]

        if self.frame_type == "SUMMARY":
            fields.extend([
                f"lost edges={self.lost_edges}",
                f"ble_unsent={self.ble_unsent}",
            ])
        else:
            fields.append(f"timestamp_us={self.timestamp_us}")

        if self.frame_type == "EDGE":
            fields.extend([
                f"sequence_number={self.sequence_number}",
                f"edge_type={self.edge_type!r}",
                        ])

        elif self.frame_type == "END":
            fields.append(f"detected_edges={self.detected_edges}")

        return f"Frame({', '.join(fields)})"

'''
The decoder is implemented as a class because it needs to retain state between calls.
In our firmware, a complete binary frame contains 27 bytes, while each BLE notification carries at most 20 bytes.
A notification therefore may contain only part of a frame.

The decoder instance stores incoming bytes in a persistent buffer.
Each call to its feed() method appends the newly received bytes, extracts and decodes all complete records available
and retains any incomplete bytes for the next call.

The method returns the decoded records. Using an ordinary function would also be possible,
but the caller would need to maintain and pass the buffer and diagnostic counters explicitly.

The advantage is encapsulating the persistent state, rather than a capability exclusive to classes

An ordinary function can retain continuity if its caller maintains the buffer and passes it back in.
The class simply keeps that remembered information attached to one object: the methods of the class act on the object itself (i.e. self), then this means that
multiple calls of the same method on the same object add their effect on the object itself. This feature turns out to be particularly usefull for object which 
has to perform iterative operations on the same variable.
'''
class StreamDecoder:

    MAX_FOOTER_BYTES = 256
    FOOTER_PREFIX = b'{"stop_reason":'

    def __init__(self):
        '''
        Creates an empty buffer for each decoder instance created
        '''
        # NOTE: the underscore is a convenction indicating an internal attribute
        self._buffer = bytearray()
        self.discarded_bytes = 0

    def feed(self, new_bytes: bytes) -> tuple[list[Frame], dict | None]:
        self._buffer.extend(new_bytes)

        frames = []
        footer = None
        cursor = 0

        while cursor <  len(self._buffer):

            if self._buffer[cursor] == ord("{"):

                available = len(self._buffer) - cursor
                prefix_length = min(available, len(self.FOOTER_PREFIX))

                candidate_prefix = bytes(
                    self._buffer[cursor:cursor + prefix_length]
                )

                if candidate_prefix != self.FOOTER_PREFIX[:prefix_length]:
                    cursor += 1
                    self.discarded_bytes += 1
                    continue

                if available < len(self.FOOTER_PREFIX):
                    # The bytes match, but the prefix is still incomplete.
                    break

                newline_position = self._buffer.find(b"\n", cursor)

                if newline_position == -1:
                    footer_length = len(self._buffer) - cursor
                    # The footer is incomplete, then it is preserved for the next call
                else:
                    footer_length = newline_position - cursor

                # Then let's check the length of the detected footer to disregard corrupeted bytes
                if footer_length > self.MAX_FOOTER_BYTES:
                    cursor +=1
                    self.discarded_bytes +=1
                    continue

                if newline_position == -1:
                    # Here is handled the case: within the limit, but imcomplete, wait for new bytes to arrive
                    break

                footer_bytes = bytes(self._buffer[cursor:newline_position])

                # json footer content validation
                try:
                    candidate_footer = json.loads(footer_bytes)
                except (UnicodeDecodeError, json.JSONDecodeError):
                    # This branch handle invalide footer
                    cursor +=1
                    self.discarded_bytes +=1
                    continue

                # And now the check of the actual structure of the received footer
                valid_footer = (
                    isinstance(candidate_footer, dict)    # checks that the output of json.loads is actually a dictionary
                    and isinstance(candidate_footer.get("stop_reason"), str)
                    and type(candidate_footer.get("sd_healthy")) is bool
                    and type(candidate_footer.get("ble_unconfirmed")) is int
                    and candidate_footer["ble_unconfirmed"] >= 0
                )

                if not valid_footer:
                    cursor +=1
                    self.discarded_bytes +=1
                    continue

                # After the succeed of the two checks
                footer = candidate_footer
                
                #print("Validated footer: ", footer) 

                cursor = newline_position + 1 # to move after the footer
                
            else:

                if len(self._buffer) - cursor < Frame.FRAME_SIZE:
                    #  Preserve the incomplete binary frame for the next call
                    break

                stop = cursor + Frame.FRAME_SIZE

                complete_frame = bytes(self._buffer[cursor:stop])

                try:
                    frame = Frame(complete_frame)
                except ValueError:
                    cursor +=1
                    self.discarded_bytes +=1
                else:
                    frames.append(frame)
                    cursor = stop

        del self._buffer[:cursor]   # Remove everything read during this call
        #NOTE: the cursor can be local to each call since the consumed prefix
        # is removed before returning. So the next call always starts reading
        # the buffer starting from zero

        return frames, footer

class Logger:

    def __init__(self, directory: str | Path):
        self._directory = Path(directory)
        self._directory.mkdir(parents=True, exist_ok=False)

    def save_metadata(self, metadata: dict):
        metadata_path = self._directory / "metadata.json"

        with metadata_path.open("x", encoding="utf-8") as file:
            json.dump(metadata, file, indent=4)

    def write_csv(self, frame: Frame):
        
        csv_path = self._directory / "data.csv"
        new_file = not csv_path.exists()

        #NOTE: "a" stems for "append"
        with csv_path.open("a", encoding="utf-8", newline="") as file:
            writer = csv.writer(file)

            if new_file:
                #The command below write one row in the .csv file, converting the supplies values to text
                writer.writerow([
                    "frame_type",
                    "acquisition_id",
                    "acquisition_begin_us",
                    "sequence_number",
                    "timestamp_us",
                    "edge_type",
                    "event_count",
                    "acquisition_stop_us",
                    "edge_lost_count",
                    "BLE_submission_failures_count",
                ])

            if frame.frame_type == "BEGIN":
                writer.writerow([
                    frame.frame_type,
                    frame.acquisition_id,
                    frame.timestamp_us,
                    None,
                    None,
                    None,
                    None,
                    None,
                    None,
                    None,
                ])

            elif frame.frame_type == "EDGE":
                writer.writerow([
                    frame.frame_type,
                    frame.acquisition_id,
                    None,
                    frame.sequence_number,
                    frame.timestamp_us,
                    frame.edge_type,
                    None,
                    None,
                    None,
                    None,
                ])

            elif frame.frame_type == "END":
                writer.writerow([
                    frame.frame_type,
                    frame.acquisition_id,
                    None,
                    None,
                    None,
                    None,
                    frame.detected_edges,
                    frame.timestamp_us,
                    None,
                    None,
                ])

            elif frame.frame_type == "SUMMARY":
                writer.writerow([
                    frame.frame_type,
                    frame.acquisition_id,
                    None,
                    None,
                    None,
                    None,
                    None,
                    None,
                    frame.lost_edges,
                    frame.ble_unsent,
                ])

    def write_binary(self, frame: Frame):
        binary_path = self._directory / "data.bin"

        with binary_path.open("ab") as file:    # here "b" stends for "binary mode"
            file.write(frame.raw)

    def save_footer(self, footer: dict):
        footer_path = self._directory / "footer.json"

        with footer_path.open("x", encoding="utf-8") as file:
            json.dump(footer, file, indent=4)

    def write_frame(self, frame: Frame):
        self.write_binary(frame)
        self.write_csv(frame)  

