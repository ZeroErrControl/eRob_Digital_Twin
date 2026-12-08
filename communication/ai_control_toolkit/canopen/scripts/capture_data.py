"""CANopen capture files and per-channel quality evaluation; no hardware access."""
import csv
import json
from pathlib import Path
import statistics


class CaptureData:
    def __init__(self, targets, rated_ma, path, emit):
        self.targets, self.rated_ma, self.emit = targets, rated_ma, emit
        self.times = {key: [] for key in targets}
        self.count, self.first, self.last = 0, None, None
        self.sequence = 0
        self.errors = []
        self.files = []
        self.writer = self.frame_writer = None
        self.path = Path(path).resolve() if path else None
        self.result = None
        if self.path:
            self.partial = self.path.with_name(self.path.stem + ".partial.csv")
            self.frames = self.path.with_name(self.path.stem + ".frames.csv")
            self.partial_frames = self.path.with_name(self.path.stem + ".partial.frames.csv")
            self.meta = self.path.with_name(self.path.stem + ".meta.json")
            for target in (self.path, self.partial, self.frames, self.partial_frames, self.meta):
                if target.exists():
                    raise FileExistsError(target)
            self.path.parent.mkdir(parents=True, exist_ok=True)
            try:
                raw = self.partial.open("x", newline="", encoding="utf-8-sig")
                self.files.append(raw)
                wide = self.partial_frames.open("x", newline="", encoding="utf-8-sig")
                self.files.append(wide)
                self.writer = csv.DictWriter(raw, fieldnames=["sample_id", "host_elapsed_s", "receive_timestamp_s",
                    "method", "pdo", "object", "name", "value", "unit", "current_equivalent_mA", "read_duration_s"])
                columns = ["sample_id", "method", "pdo", "receive_timestamp_s"]
                for key in targets:
                    columns += [key, key + "_elapsed_s", key + "_read_duration_s"]
                    if key in ("0x6077:0", "0x6078:0"):
                        columns.append(key + "_mA")
                self.frame_writer = csv.DictWriter(wide, fieldnames=columns)
                self.writer.writeheader()
                self.frame_writer.writeheader()
            except BaseException:
                for handle in self.files:
                    handle.close()
                raise

    def output_batch(self, rows):
        if not rows:
            return
        self.sequence += 1
        frame = {"sample_id": self.sequence, "method": rows[0]["method"], "pdo": rows[0]["pdo"],
                 "receive_timestamp_s": rows[0]["receive_timestamp_s"]}
        units = {"0x6064:0": "count", "0x606C:0": "count/s", "0x6075:0": "mA",
                 "0x6077:0": "rated_current_per_mille", "0x6078:0": "rated_current_per_mille"}
        for row in rows:
            row = dict(row, sample_id=self.sequence, unit=units.get(row["object"], "raw"),
                       current_equivalent_mA="")
            key, stamp = row["object"], row["host_elapsed_s"]
            if key in ("0x6077:0", "0x6078:0"):
                row["current_equivalent_mA"] = row["value"] * self.rated_ma / 1000
                frame[key + "_mA"] = row["current_equivalent_mA"]
            frame.update({key: row["value"], key + "_elapsed_s": stamp,
                          key + "_read_duration_s": row["read_duration_s"]})
            if self.writer:
                self.writer.writerow(row)
            else:
                self.emit(row)
            self.times[key].append(stamp)
            self.count += 1
            self.first = stamp if self.first is None else min(self.first, stamp)
            self.last = stamp if self.last is None else max(self.last, stamp)
        if self.frame_writer:
            self.frame_writer.writerow(frame)

    def quality(self, seconds, intervals):
        channels = {}
        for key, stamps in self.times.items():
            nominal = intervals[key]
            gaps = [b - a for a, b in zip(stamps, stamps[1:])]
            span = stamps[-1] - stamps[0] if len(stamps) > 1 else 0
            first_gap = stamps[0] if stamps else seconds
            last_gap = max(0, seconds - stamps[-1]) if stamps else seconds
            max_gap = max(gaps + [first_gap, last_gap])
            hz = (len(stamps) - 1) / span if span > 0 else None
            covered = (len(stamps) >= 2 and first_gap <= 2 * nominal and last_gap <= 2 * nominal
                       and span >= max(0, seconds - 2 * nominal))
            gap_ok = max_gap <= 3 * nominal
            rate_ok = hz is not None and abs(hz * nominal - 1) <= .2
            channels[key] = {"name": self.targets[key], "samples": len(stamps),
                "first_sample_s": stamps[0] if stamps else None, "last_sample_s": stamps[-1] if stamps else None,
                "coverage_s": span, "coverage_fraction": min(1, span / seconds),
                "actual_hz": hz, "median_hz": 1 / statistics.median(gaps) if gaps and statistics.median(gaps) > 0 else None,
                "expected_interval_s": nominal, "max_internal_gap_s": max(gaps, default=None),
                "leading_gap_s": first_gap, "trailing_gap_s": last_gap, "max_gap_with_edges_s": max_gap,
                "gaps_over_reference": sum(g > 3 * nominal for g in gaps),
                "coverage_ok": covered, "gap_ok": gap_ok, "rate_within_reference": rate_ok}
        return {"channels": channels, "coverage_and_gaps_ok": all(v["coverage_ok"] and v["gap_ok"] for v in channels.values()),
                "rate_within_reference": all(v["rate_within_reference"] for v in channels.values()),
                "reference_criteria": {"edge_tolerance_intervals": 2, "max_gap_intervals": 3,
                                       "relative_rate_tolerance": .2}}

    def finish(self, metadata, intervals):
        if self.result is not None:
            return self.result
        for handle in self.files:
            handle.close()
        quality = self.quality(metadata["requested_seconds"], intervals)
        complete = bool(metadata["acquisition_completed"] and quality["coverage_and_gaps_ok"] and not self.errors)
        output = frames = None
        if self.path:
            output, frames = self.partial, self.partial_frames
            if complete:
                self.partial.rename(self.path)
                self.partial_frames.rename(self.frames)
                output, frames = self.path, self.frames
        self.result = {**metadata, "capture_complete": complete, "quality": quality,
                       "data_errors": self.errors,
                       "rated_current_mA": self.rated_ma, "rows": self.count, "samples_or_frames": self.sequence,
                       "first_sample_s": self.first, "last_sample_s": self.last,
                       "output": str(output) if output else None, "frames_output": str(frames) if frames else None,
                       "metadata_output": str(self.meta) if self.path else None,
                       "columns": {key: {"name": ref} for key, ref in self.targets.items()}}
        if self.path:
            with self.meta.open("x", encoding="utf-8") as handle:
                json.dump(self.result, handle, ensure_ascii=False, indent=2, allow_nan=False)
        return self.result
