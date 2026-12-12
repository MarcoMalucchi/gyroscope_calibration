import binascii
import json

class Frame:
    """
    Decode and represent one binary frame from firmware protocol version 2.

    Frame layout
    ------------
    Bytes 0-7    : ASCII frame type, padded with zero bytes.
    Bytes 8-11   : Unsigned 32-bit sequence number or counter.
    Bytes 12-19  : Unsigned 64-bit timestamp or counter.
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

        if self.fram_type == "SUMMARY":
            fields.extend([
                f"lost edges={self.lost_edges}",
                f"ble_unsent{self.ble_unsent}",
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

class StreamDecoder:
    pass