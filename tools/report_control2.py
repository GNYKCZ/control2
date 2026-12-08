"""Summarize CRC-protected Control2 UART traces and optionally export decoded samples."""
import argparse
import binascii
import csv
import json
import math
from pathlib import Path
from statistics import fmean

HEADER = ("profile", "legacy_ref_ma", "samples", "compute_max_us", "apply_max_us",
          "bench_count", "bench_fault", "start_us", "zero_u_sum", "zero_v_sum",
          "encoder_zero", "pole_pairs", "fault_flags", "action_reason",
          "target_rpm", "direction", "blend_peak_ma", "first_run_us", "acquire_command_rpm")
SAMPLE = ("index", "sequence", "stamp_us", "iq_ref_ma", "id_ma", "iq_ma",
          "vd_mv", "vq_mv", "compute_us", "apply_us", "voltage_limited",
          "encoder_raw", "control_phase", "estimate_phase", "encoder_mrad_s",
          "estimate_mrad_s", "target_mrad_s", "emf_mv", "stage", "phase_residual_milli",
          "phase_aligned", "ccr_u", "ccr_v", "ccr_w", "raw_u", "raw_v")
TRACE_STRIDE = 20
STAGE_BLEND = 3
STAGE_RUN = 4
PROFILES = {0x50001: "encoder_smo", 0x50002: "sensorless", 0x50003: "sensorless_witness"}
BANNER_SPEED_MODES = {b"PI_DOB": "pi_dob", b"MPC": "mpc"}
RPM_PER_MRAD_S = 60.0 / (2.0 * math.pi * 1000.0)

def parse_frame(line, fields):
    body, _, crc = line.rpartition(b",")
    if len(crc) != 4 or binascii.crc_hqx(body + b",", 0xffff) != int(crc, 16):
        raise ValueError("CRC mismatch")
    words = body.split(b",")[1:]
    if len(words) != len(fields) or any(len(word) != 8 for word in words):
        raise ValueError("unexpected field count or width")
    result = {}
    for key, word in zip(fields, words):
        value = int(word, 16)
        if value >= 2**31 and (key.endswith(("_ma", "_mv", "_mrad_s")) or
                              key in ("direction", "phase_residual_milli") or
                              (key == "detail" and body.startswith(b"P1E1,"))):
            value -= 2**32
        result[key] = value
    return result

def read_trace(path):
    header = None
    samples = []
    failures = []
    current_trips = []
    banner = None
    for line in Path(path).read_bytes().splitlines():
        if line.startswith(b"FW1,"):
            if banner is not None or header is not None or failures:
                raise ValueError("capture one reset and one action per file")
            banner = line.split(b",")
        elif line.startswith(b"P1K1,"):
            failure = parse_frame(line, ("profile", "reason", "sequence", "stamp_us", "detail"))
            failures.append(failure)
        elif line.startswith(b"P1D0,0005000"):
            if header is not None:
                raise ValueError("capture one reset and one action per file")
            header = parse_frame(line, HEADER)
            profile = PROFILES.get(header["profile"])
            if profile is None:
                raise ValueError("unknown Control2 profile")
            if banner is not None:
                if len(banner) not in (3, 4) or banner[2] != b"CONTROL2_" + profile.upper().encode("ascii"):
                    raise ValueError("firmware banner disagrees with capture profile")
                header["firmware_version"] = banner[1].decode("ascii")
                if len(banner) == 4:
                    if profile == "encoder_smo" or banner[3] not in BANNER_SPEED_MODES:
                        raise ValueError("invalid speed controller in firmware banner")
                    header["speed_controller"] = BANNER_SPEED_MODES[banner[3]]
        elif header is None and line.startswith((b"P1E1,", b"P1D1,")):
            raise ValueError("action data precedes capture header")
        elif line.startswith(b"P1E1,"):
            current_trips.append(parse_frame(line, ("reason", "sequence", "stamp_us",
                                                     "raw_u", "raw_v", "encoder_raw", "detail")))
        elif line.startswith(b"P1D1,"):
            point = parse_frame(line, SAMPLE)
            if point["index"] != len(samples):
                raise ValueError("missing or out-of-order sample")
            if point["phase_aligned"] not in (0, 1) or abs(point["phase_residual_milli"]) > 1000:
                raise ValueError("invalid observer phase data")
            elapsed_us = (point["stamp_us"] - header["start_us"]) & 0xffffffff
            if elapsed_us >= 0x80000000:
                raise ValueError("sample predates action start")
            point["elapsed_ms"] = elapsed_us / 1000
            if samples:
                previous = samples[-1]
                sequence_step = (point["sequence"] - previous["sequence"]) & 0xffffffff
                if sequence_step != TRACE_STRIDE or point["elapsed_ms"] <= previous["elapsed_ms"]:
                    raise ValueError("invalid sample sequence or time order")
            samples.append(point)
    if header is None or len(samples) != header["samples"]:
        message = "missing header or incomplete capture"
        if failures:
            first = failures[0]
            message += (f"; P1K1 profile=0x{first['profile']:08X} reason={first['reason']}"
                        f" sequence={first['sequence']} stamp_us={first['stamp_us']}"
                        f" detail=0x{first['detail']:08X}")
        raise ValueError(message)
    if any(failure["profile"] != header["profile"] for failure in failures):
        raise ValueError("device failure frame disagrees with capture profile")
    return header, samples, failures, current_trips

def witness_intervals(samples):
    # Difference adjacent valid mechanical angles; never bridge a missing witness sample.
    for before, after in zip(samples, samples[1:]):
        dt_ms = after["elapsed_ms"] - before["elapsed_ms"]
        if not (15 <= dt_ms <= 25 and before["encoder_raw"] <= 16383 and after["encoder_raw"] <= 16383):
            continue
        ticks = (after["encoder_raw"] - before["encoder_raw"] + 8192) % 16384 - 8192
        stamp_ms = (before["elapsed_ms"] + after["elapsed_ms"]) / 2
        yield before, after, stamp_ms, ticks * 60000.0 / (16384.0 * dt_ms)


def tracking_metrics(points, target_rpm, end_ms, window_ms):
    """Measure the published speed during the final target hold, where data are available."""
    start_ms = end_ms - window_ms
    window = [(stamp, speed) for stamp, speed in points if stamp >= start_ms]
    direction = 1 if target_rpm >= 0 else -1
    band = abs(target_rpm) * 0.05
    errors = [abs(speed - target_rpm) for _, speed in window]
    # Both ends and every interior interval must be covered by the 20 ms trace cadence.
    covered = (len(window) >= 2 and window[0][0] - start_ms <= 25
               and end_ms - window[-1][0] <= 25
               and all(0 < after[0] - before[0] <= 25
                       for before, after in zip(window, window[1:])))
    within_band = None
    if any(error > band for error in errors):
        within_band = False
    elif covered:
        within_band = True
    return {
        "hold_points": len(points),
        "final_window_points": len(window),
        "final_window_mae_rpm": fmean(errors) if errors else None,
        "peak_overshoot_rpm": (max(0.0, max(speed * direction for _, speed in points) - abs(target_rpm))
                               if points else None),
        "final_window_within_5pct": within_band,
    }


def summarize(header, samples, failures, current_trips, window_ms):
    mode = PROFILES[header["profile"]]
    encoder = mode == "encoder_smo"
    run = [p for p in samples if p["stage"] == STAGE_RUN]
    summary = {
        "mode": mode,
        "speed_controller": header.get("speed_controller", "pi") if "firmware_version" in header else None,
        "target_rpm": header["direction"] * header["target_rpm"],
        "firmware_version": header.get("firmware_version"),
        "recorded_points": len(samples),
        "acquire_command_rpm": None if encoder else header["acquire_command_rpm"],
        "fault_flags": header["fault_flags"],
        "action_reason": header["action_reason"],
        "device_failures": failures,
        "current_trips": current_trips,
        "max_compute_us": header["compute_max_us"],
        "max_apply_us": header["apply_max_us"],
        "blend_peak_ma": header["blend_peak_ma"],
        "first_run_ms": (((header["first_run_us"]-header["start_us"]) & 0xffffffff) / 1000
                         if header["first_run_us"] or run else None),
    }
    if samples:
        end_ms = samples[-1]["elapsed_ms"]
        target_rpm = summary["target_rpm"]
        final_run = [p for p in run if p["elapsed_ms"] >= end_ms - window_ms]
        comparison = [p for p in final_run if p["phase_aligned"]]
        summary["run_points_in_final_window"] = len(final_run)
        if final_run:
            summary["estimated_rpm_mean"] = fmean(p["estimate_mrad_s"] for p in final_run) * RPM_PER_MRAD_S
        if encoder and final_run:
            summary["encoder_rpm_mean"] = fmean(p["encoder_mrad_s"] for p in final_run) * RPM_PER_MRAD_S
            summary["encoder_speed_tracking_mae_rpm"] = (
                fmean(abs(p["target_mrad_s"]-p["encoder_mrad_s"]) for p in final_run) * RPM_PER_MRAD_S)

        hold = [p for p in run
                if abs(p["target_mrad_s"] * RPM_PER_MRAD_S - target_rpm) <= RPM_PER_MRAD_S]
        if encoder:
            source = "encoder_speed"
            velocity = [(p["elapsed_ms"], p["encoder_mrad_s"] * RPM_PER_MRAD_S) for p in hold]
        elif mode == "sensorless_witness":
            source = "witness_encoder_intervals"
            velocity = [(stamp, speed) for _, _, stamp, speed in witness_intervals(hold)]
        else:
            source = "observer_estimate"
            velocity = [(p["elapsed_ms"], p["estimate_mrad_s"] * RPM_PER_MRAD_S) for p in hold
                        if p["phase_aligned"]]
        tracking = tracking_metrics(velocity, target_rpm, end_ms, window_ms)
        if header["fault_flags"] or header["action_reason"] != 4:
            tracking["final_window_within_5pct"] = None
        summary["speed_tracking_at_target"] = {"source": source, **tracking}
        if encoder and comparison:
            phase_error = [((p["estimate_phase"]-p["control_phase"]+8192) % 16384 - 8192)
                           * 360 / 16384 for p in comparison]
            summary["phase_comparison_points"] = len(comparison)
            summary["electrical_angle_rms_deg"] = math.sqrt(fmean(e * e for e in phase_error))
            summary["observer_speed_mae_rpm"] = (
                fmean(abs(p["estimate_mrad_s"]-p["encoder_mrad_s"]) for p in comparison) * RPM_PER_MRAD_S)
        if mode == "sensorless_witness":
            def angle_error(point):
                phase = (point["encoder_raw"] - header["encoder_zero"]) * header["pole_pairs"]
                return ((point["estimate_phase"] - phase + 8192) % 16384 - 8192) * 360 / 16384

            for name, window in (
                ("blend", [p for p in samples if p["stage"] == STAGE_BLEND]),
                ("final_window", final_run),
            ):
                speeds, estimated_errors, tracking_errors = [], [], []
                for before, after, _, actual in witness_intervals(window):
                    estimate = (before["estimate_mrad_s"] + after["estimate_mrad_s"]) * RPM_PER_MRAD_S / 2
                    target = (before["target_mrad_s"] + after["target_mrad_s"]) * RPM_PER_MRAD_S / 2
                    speeds.append(actual)
                    if before["phase_aligned"] and after["phase_aligned"]:
                        estimated_errors.append(abs(actual - estimate))
                    tracking_errors.append(abs(actual - target))
                angles = [angle_error(p) for p in window if p["encoder_raw"] <= 16383 and p["phase_aligned"]]
                summary[name + "_witness"] = {
                    "speed_intervals": len(speeds),
                    "encoder_rpm_mean": fmean(speeds) if speeds else None,
                    "observer_speed_mae_rpm": fmean(estimated_errors) if estimated_errors else None,
                    "speed_tracking_mae_rpm": fmean(tracking_errors) if tracking_errors else None,
                    "electrical_angle_rms_deg": math.sqrt(fmean(a * a for a in angles)) if angles else None,
                }
            summary["witness_missing_points"] = sum(p["encoder_raw"] > 16383 for p in samples)
    return summary

def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("capture", type=Path)
    parser.add_argument("--csv", type=Path)
    parser.add_argument("--window-ms", type=int, default=400)
    args = parser.parse_args()
    if args.window_ms <= 0:
        parser.error("--window-ms must be positive")
    try:
        header, samples, failures, trips = read_trace(args.capture)
    except (OSError, ValueError) as exc:
        parser.exit(1, f"{exc}\n")
    if args.csv is not None and args.csv.exists() and args.csv.samefile(args.capture):
        parser.error("CSV output must differ from the input capture")
    print(json.dumps(summarize(header, samples, failures, trips, args.window_ms), indent=2))
    if args.csv is not None:
        with args.csv.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=[*SAMPLE, "elapsed_ms"])
            writer.writeheader()
            writer.writerows(samples)

if __name__ == "__main__":
    main()
