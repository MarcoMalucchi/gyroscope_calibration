from logger import Frame
import numpy as np

class DataProcessor:

    def  __init__(self):
        self._events = []

        self._rising_distances = []
        self._falling_distances = []
        self._holes = []

        self._processed_events = 0

        self._previous_rising = None    # computes the rising-rising interval
        self._previous_falling = None   # computes the falling-falling interval
        self._previous_event = None # checks sequence, time and alternation

    def collect_timestamps(self, frames: list[Frame]):

        for frame in frames:
            if frame.frame_type == "EDGE":
                sequence_number = frame.sequence_number
                timestamp = frame.timestamp_us
                level = frame.level

                self._events.append((sequence_number, timestamp, level))

    def compute_differences(self):

        for index in range(self._processed_events, len(self._events)):
            sequence, timestamp, level = self._events[index]

            # No previous event means no interval can be measured yet.
            continuous = False

            if self._previous_event is not None:
                previous_sequence, previous_time, previous_level = (
                    self._previous_event
                )

                # True only for consecutive, time-ordered, alternating edges.
                continuous = (
                    sequence == previous_sequence + 1
                    and timestamp > previous_time
                    and level != previous_level
                )

                if not continuous:
                    # Do not calculate intervals across a discontinuity.
                    self._previous_rising = None
                    self._previous_falling = None

            if level == 1:
                if self._previous_rising is not None:
                    _, previous_rising_time = self._previous_rising

                    self._rising_distances.append(
                        timestamp - previous_rising_time
                    )

                self._previous_rising = (sequence, timestamp)

            else:
                if self._previous_falling is not None:
                    _, previous_falling_time = self._previous_falling

                    self._falling_distances.append(
                        timestamp - previous_falling_time
                    )

                # A continuous falling edge follows a rising edge.
                # Their difference is the HIGH pulse duration.
                if continuous:
                    self._holes.append(timestamp - previous_time)

                self._previous_falling = (sequence, timestamp)

            self._previous_event = (sequence, timestamp, level)
            self._processed_events = index + 1

    def marker_finder(self):
        """
        Return three arrays with shape (complete_revolutions, 34):

            rising_map:  rising interval from each hole to the next
            falling_map: falling interval from each hole to the next
            width_map:   HIGH duration of each starting hole

        Column zero corresponds to the central marker hole.
        All values are integer microseconds.
        """

        events = np.asarray(self._events, dtype=np.int64).reshape(-1, 3)

        if len(events) < 2:
            raise ValueError("Not enough events to identify complete holes.")

        sequences = events[:, 0]
        timestamps = events[:, 1]
        levels = events[:, 2]

        # Fixed-column folding requires uninterrupted event ordering.
        if (
            np.any(np.diff(sequences) != 1)
            or np.any(np.diff(timestamps) <= 0)
            or np.any(levels[1:] == levels[:-1])
        ):
            raise ValueError(
                "Cannot fold this acquisition directly: "
                "event continuity is broken."
            )

        # Find complete HIGH pulses: rising edge followed by falling edge.
        opening_indices = np.flatnonzero(
            (levels[:-1] == 1) & (levels[1:] == 0)
        )

        rising_times = timestamps[opening_indices]
        falling_times = timestamps[opening_indices + 1]

        # Each position now refers to the same physical hole.
        rising_intervals = np.diff(rising_times)
        falling_intervals = np.diff(falling_times)
        widths = falling_times - rising_times

        if len(rising_intervals) < 35:
            raise ValueError(
                "At least 35 intervals between complete holes are required."
            )

        normal_interval = np.median(rising_intervals)
        target_ratio = 1 / 3
        relative_tolerance = 0.25

        ratios = rising_intervals / normal_interval

        short_intervals = (
            np.abs(ratios - target_ratio)
            <= relative_tolerance * target_ratio
        )

        candidates = np.flatnonzero(
            short_intervals[:-1] & short_intervals[1:]
        )

        if candidates.size == 0:
            raise ValueError("No three-hole marker was identified.")

        # For this simple folding method, recognized markers must repeat
        # every 34 holes.
        if np.any(np.diff(candidates) != 34):
            raise ValueError(
                "Marker candidates do not repeat every 34 holes."
            )

        # The first short interval ends at the central marker hole.
        start = int(candidates[0]) + 1

        number_of_revolutions = (len(rising_intervals) - start) // 34

        if number_of_revolutions == 0:
            raise ValueError(
                "Marker found, but no complete revolution follows it."
            )

        stop = start + number_of_revolutions * 34

        rising_map = rising_intervals[start:stop].reshape(-1, 34)
        falling_map = falling_intervals[start:stop].reshape(-1, 34)
        width_map = widths[start:stop].reshape(-1, 34)

        return rising_map, falling_map, width_map


if __name__ == "__main__":
    from types import SimpleNamespace

    def edge(sequence, timestamp, level):
        """Create an object with the EDGE attributes used by DataProcessor."""
        return SimpleNamespace(
            frame_type="EDGE",
            sequence_number=sequence,
            timestamp_us=timestamp,
            level=level,
        )

    def expect_value_error(operation):
        try:
            operation()
        except ValueError:
            return

        raise AssertionError("Expected ValueError was not raised.")

    def feed_batches(processor, frames, batch_size=7):
        """Simulate frames arriving in successive batches."""
        for start in range(0, len(frames), batch_size):
            processor.collect_timestamps(
                frames[start:start + batch_size]
            )
            processor.compute_differences()

    # ------------------------------------------------------------
    # 1. Empty input and basic timing across calls.
    # ------------------------------------------------------------

    processor = DataProcessor()
    processor.compute_differences()  # Must not fail on empty input.

    frames = [
        edge(1, 100, 1),
        edge(2, 130, 0),
        edge(3, 200, 1),
        edge(4, 240, 0),
    ]

    feed_batches(processor, frames, batch_size=1)

    assert processor._rising_distances == [100]
    assert processor._falling_distances == [110]
    print("Recorded hole durations:", processor._holes)
    assert processor._holes == [30, 40]
    assert processor._processed_events == 4

    # Calling again without new events must not duplicate results.
    processor.compute_differences()

    assert processor._rising_distances == [100]
    assert processor._falling_distances == [110]
    assert processor._holes == [30, 40]

    print("PASS: empty input, incremental timing, repeated calls")

    # ------------------------------------------------------------
    # 2. Acquisition beginning on a falling edge.
    # ------------------------------------------------------------

    processor = DataProcessor()

    feed_batches(processor, [
        edge(1, 50, 0),   # Opening edge occurred before acquisition.
        edge(2, 100, 1),
        edge(3, 130, 0),
        edge(4, 200, 1),
        edge(5, 240, 0),
    ])

    assert processor._rising_distances == [100]
    assert processor._falling_distances == [80, 110]
    assert processor._holes == [30, 40]

    print("PASS: initial incomplete hole is excluded")

    # ------------------------------------------------------------
    # 3. Missing event: no interval or width may cross the gap.
    # ------------------------------------------------------------

    processor = DataProcessor()

    feed_batches(processor, [
        edge(1, 100, 1),
        edge(2, 130, 0),
        # Event 3 is missing.
        edge(4, 230, 0),
        edge(5, 300, 1),
        edge(6, 330, 0),
        edge(7, 400, 1),
    ], batch_size=2)

    assert processor._rising_distances == [100]
    assert processor._falling_distances == [100]
    assert processor._holes == [30, 30]

    expect_value_error(processor.marker_finder)

    print("PASS: missing-event recovery and folding rejection")

    # ------------------------------------------------------------
    # 4. Ignore non-EDGE frames.
    # ------------------------------------------------------------

    processor = DataProcessor()

    processor.collect_timestamps([
        SimpleNamespace(frame_type="BEGIN"),
        edge(1, 100, 1),
        SimpleNamespace(frame_type="SUMMARY"),
    ])

    assert processor._events == [(1, 100, 1)]

    print("PASS: non-EDGE frames ignored")

    # ------------------------------------------------------------
    # Synthetic wheel:
    #
    # Column 0 = central marker hole.
    # Column 1 = right extra hole.
    # Column 33 = left extra hole.
    #
    # Intervals leaving those holes:
    # central -> right extra: 1000 us
    # right extra -> next normal: 2000 us
    # normal intervals: 3000 us
    # previous normal -> left extra: 2000 us
    # left extra -> central: 1000 us
    # ------------------------------------------------------------

    pitch_pattern = np.array(
        [1000, 2000] + [3000] * 30 + [2000, 1000],
        dtype=np.int64,
    )

    # Different widths help expose misalignment between arrays.
    width_pattern = 200 + np.arange(34, dtype=np.int64) * 5

    assert len(pitch_pattern) == 34
    assert len(width_pattern) == 34

    def synthetic_wheel(start_hole, hole_count=6 * 34 + 1):
        frames = []
        rising_times = []
        falling_times = []
        widths = []
        hole_ids = []

        timestamp = 10_000

        for position in range(hole_count):
            hole_id = (start_hole + position) % 34
            width = int(width_pattern[hole_id])

            rising_times.append(timestamp)
            falling_times.append(timestamp + width)
            widths.append(width)
            hole_ids.append(hole_id)

            frames.extend([
                edge(2 * position + 1, timestamp, 1),
                edge(2 * position + 2, timestamp + width, 0),
            ])

            timestamp += int(pitch_pattern[hole_id])

        return (
            frames,
            np.asarray(rising_times, dtype=np.int64),
            np.asarray(falling_times, dtype=np.int64),
            np.asarray(widths, dtype=np.int64),
            np.asarray(hole_ids, dtype=np.int64),
        )

    # ------------------------------------------------------------
    # 5. Fold acquisitions starting at every possible hole position,
    #    with either a rising or falling first edge.
    # ------------------------------------------------------------

    for start_hole in range(34):
        for starts_falling in (False, True):
            (
                frames,
                rising_times,
                falling_times,
                widths,
                hole_ids,
            ) = synthetic_wheel(start_hole)

            if starts_falling:
                # Remove the opening edge of the first physical hole.
                frames = frames[1:]
                rising_times = rising_times[1:]
                falling_times = falling_times[1:]
                widths = widths[1:]
                hole_ids = hole_ids[1:]

            processor = DataProcessor()
            feed_batches(processor, frames, batch_size=7)

            rising_map, falling_map, width_map = (
                processor.marker_finder()
            )

            # Find the first central hole whose left extra hole
            # was also recorded, allowing recognition of both
            # short marker intervals.
            possible_starts = np.flatnonzero(hole_ids == 0)
            start = int(possible_starts[possible_starts >= 1][0])

            rising_intervals = np.diff(rising_times)
            falling_intervals = np.diff(falling_times)

            revolutions = (len(rising_intervals) - start) // 34
            stop = start + revolutions * 34

            expected_rising = rising_intervals[start:stop].reshape(-1, 34)
            expected_falling = falling_intervals[start:stop].reshape(-1, 34)
            expected_widths = widths[start:stop].reshape(-1, 34)

            np.testing.assert_array_equal(rising_map, expected_rising)
            np.testing.assert_array_equal(falling_map, expected_falling)
            np.testing.assert_array_equal(width_map, expected_widths)

            assert rising_map.shape == (revolutions, 34)
            assert falling_map.shape == rising_map.shape
            assert width_map.shape == rising_map.shape

            # Check the physical identity of the first column.
            assert np.all(rising_map[:, 0] == pitch_pattern[0])
            assert np.all(width_map[:, 0] == width_pattern[0])

    print("PASS: folding and alignment for all acquisition start positions")

    # ------------------------------------------------------------
    # 6. Too little data and no marker.
    # ------------------------------------------------------------

    processor = DataProcessor()
    expect_value_error(processor.marker_finder)

    # Enough complete holes, but all intervals are equal.
    uniform_frames = []

    for position in range(100):
        timestamp = 10_000 + position * 3000
        uniform_frames.extend([
            edge(2 * position + 1, timestamp, 1),
            edge(2 * position + 2, timestamp + 200, 0),
        ])

    processor = DataProcessor()
    feed_batches(processor, uniform_frames)
    expect_value_error(processor.marker_finder)

    print("PASS: insufficient data and absent marker rejected")

    # ------------------------------------------------------------
    # 7. Two marker candidates separated by 35 rather than 34 holes.
    # ------------------------------------------------------------

    bad_intervals = np.full(100, 3000, dtype=np.int64)
    bad_intervals[10:12] = 1000
    bad_intervals[45:47] = 1000

    bad_times = np.concatenate((
        np.array([10_000], dtype=np.int64),
        10_000 + np.cumsum(bad_intervals),
    ))

    bad_frames = []

    for position, timestamp in enumerate(bad_times):
        timestamp = int(timestamp)
        bad_frames.extend([
            edge(2 * position + 1, timestamp, 1),
            edge(2 * position + 2, timestamp + 200, 0),
        ])

    processor = DataProcessor()
    feed_batches(processor, bad_frames)
    expect_value_error(processor.marker_finder)

    print("PASS: inconsistent marker spacing rejected")

    print("\nAll DataProcessor checks passed.")