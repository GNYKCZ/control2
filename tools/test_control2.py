"""Compile and exercise the control2 controller on a host; no serial or probe access."""
import binascii
import csv
import os
from pathlib import Path
import shutil
import subprocess
import sys
from tempfile import TemporaryDirectory

from report_control2 import read_trace, summarize, tracking_metrics

root = Path(__file__).resolve().parents[1]
firmware = root / "firmware/stm32f103"
output = root / "build/host"
output.mkdir(parents=True, exist_ok=True)
gcc = Path(os.environ.get("CONTROL2_GCC", shutil.which("gcc") or r"D:\mingw64\bin\gcc.exe"))
gxx = gcc.with_name("g++.exe" if gcc.suffix == ".exe" else "g++")
os.environ["PATH"] = str(gcc.parent) + os.pathsep + os.environ["PATH"]
core = root / "control_core"
warnings = ["-O2", "-Wall", "-Wextra", "-Werror", "-pedantic"]

def run(argv, capture=False):
    return subprocess.run(list(map(str, argv)), cwd=root, check=True, text=True,
                          stdout=subprocess.PIPE if capture else None,
                          encoding="utf-8").stdout

def check_trace_boundaries(trace, header, points, expected_run_ms):
    def frame(*words):
        body = ",".join(words) + ","
        return body + f"{binascii.crc_hqx(body.encode('ascii'), 0xffff):04X}"

    with TemporaryDirectory() as directory:
        path = Path(directory) / "trace.log"

        def rejected(data, message):
            path.write_text(data, encoding="ascii")
            try:
                read_trace(path)
            except ValueError as error:
                assert message in str(error), str(error)
            else:
                raise AssertionError(f"Expected {message}")

        banner = next(line for line in trace.splitlines() if line.startswith("FW1,"))
        sample = next(line for line in trace.splitlines() if line.startswith("P1D1,"))
        rejected(trace + "\n" + banner, "one reset and one action")
        rejected(sample + "\n" + trace, "action data precedes capture header")
        fault = frame("P1K1", "00050002", "00000022", "00000001", "00000000", "FFFFFF60")
        rejected(fault, "reason=34 sequence=1 stamp_us=0 detail=0xFFFFFF60")
        trip = frame("P1E1", "00000008", "00000001", "00000000",
                     "000007EB", "000007EC", "00000000", "FFFFFF60")
        path.write_text(trace + "\n" + fault + "\n" + trip, encoding="ascii")
        _, _, failures, trips = read_trace(path)
        assert failures[0]["detail"] == 0xffffff60 and trips[0]["detail"] == -160

        path.write_text(trace, encoding="ascii")
        original = path.read_bytes()
        alias = path.with_name("linked.log")
        os.link(path, alias)
        for destination in (path, alias):
            result = subprocess.run([sys.executable, str(root / "tools/report_control2.py"),
                                     str(path), "--csv", str(destination)], capture_output=True)
            assert result.returncode == 2 and b"CSV output must differ" in result.stderr
            assert path.read_bytes() == original

        # Shift every wire timestamp so the confirmed RUN transition happens at tick zero.
        shifted = []
        for line in trace.splitlines():
            words = line.split(",")
            indexes = {"P1D0": (8, 18), "P1D1": (3,)}.get(words[0], ())
            if indexes:
                for i in indexes:
                    words[i] = f"{(int(words[i], 16) - header['first_run_us']) & 0xffffffff:08X}"
                line = frame(*words[:-1])
            shifted.append(line)
        path.write_text("\n".join(shifted), encoding="ascii")
        wrapped = read_trace(path)
        assert wrapped[0]["first_run_us"] == 0 and wrapped[0]["start_us"] > 0
        assert summarize(*wrapped, 400)["first_run_ms"] == expected_run_ms
        assert summarize(wrapped[0], [], [], [], 400)["first_run_ms"] is None
        assert [p["elapsed_ms"] for p in wrapped[1]] == [p["elapsed_ms"] for p in points]

# Time coverage, reverse overshoot and dropout are distinct checks.
settled = [(stamp, -105.0) for stamp in range(0, 401, 20)]
assert tracking_metrics(settled, -105, 400, 400)["final_window_within_5pct"] is True
overshoot = tracking_metrics([*settled[:-1], (400, -126.0)], -105, 400, 400)
assert overshoot["peak_overshoot_rpm"] == 21.0
assert overshoot["final_window_within_5pct"] is False
missing = [point for point in settled if point[0] != 200]
assert tracking_metrics(missing, -105, 400, 400)["final_window_within_5pct"] is None
assert tracking_metrics([(400, -126.0)], -105, 400, 400)["final_window_within_5pct"] is False

algorithm = [core / name for name in ("sensorless.c", "current_control.c")]
model = output / "test_sensorless.exe"
run([gcc, "-std=c11", *warnings, "-I", core, root / "tests/test_sensorless.c",
     *algorithm, "-lm", "-o", model])
run([model])

io_source = (firmware / "board/board_io.c").read_text(encoding="utf-8")
for name, begin, end in (
    ("production_control_irq.h", "void PendSV_Handler(void)", "\nbool board_start_sampling"),
    ("production_adc_irq.h", "void ADC1_2_IRQHandler(void)", "/** TIM2 "),
):
    start = io_source.index(begin)
    finish = io_source.index(end, start)
    (output / name).write_text(io_source[start:finish] + "\n", encoding="utf-8")

fixture = root / "tests/m1/pwm_model"
includes = [x for p in (core, output, fixture, firmware / "board", firmware / "app") for x in ("-I", p)]
c_sources = [firmware / name for name in (
    "app/motor_runtime.c", "app/command.c", "app/current_loop.c",
    "board/sample_frame.c")] + algorithm + [core / "sensor_input.c"]
standalone = {}
speed_modes = ("pi", "pi_dob", "mpc")
load_results = []
reverse_edge = ["-DCONTROL2_DIRECTION=-1", "-DCONTROL2_TARGET_RPM=105", "-DCONTROL2_ACQUIRE_RPM=50"]
variants = [
    (0, "baseline", [], 0),
    (1, "encoder", [], 0),
    (2, "sensorless", [], 0),
    (3, "witness", [], 0),
    (2, "sensorless_reverse_edge", reverse_edge, 0),
]
variants.extend(
    (profile, f"{name}_{speed_modes[mode]}", flags, mode)
    for mode in (1, 2) for profile, name, flags in (
        (2, "sensorless", []), (2, "sensorless_reverse_edge", reverse_edge), (3, "witness", []),
    )
)
for mode, name, overrides, speed_mode in variants:
    build = output / name
    build.mkdir(exist_ok=True)
    flags = [*warnings, *includes, f"-DCONTROL2_MODE={mode}", f"-DCONTROL2_SPEED_MODE={speed_mode}", *overrides]
    objects = []
    for source in c_sources:
        obj = build / (source.stem + ".o")
        run([gcc, "-std=c11", *flags, "-c", source, "-o", obj])
        objects.append(obj)
    board = build / "board_pwm.o"
    run([gxx, "-std=c++11", *flags, "-include", fixture / "linkage.h", "-x", "c++",
         "-c", firmware / "board/board_pwm.c", "-o", board])
    path_test = build / "test_control2_path.exe"
    run([gxx, "-std=c++11", *flags, root / "tests/m1/test_control2_path.cpp", board,
         *objects, "-lm", "-o", path_test])
    trace = run([path_test], capture=True)
    capture = output / f"{name}_path.log"
    capture.write_text(trace, encoding="utf-8")
    replies = [line.encode("ascii") for line in trace.splitlines()
               if line.startswith(("P1R2,", "P1Z1,"))]
    assert len(replies) == 3
    for reply in replies:
        body, _, crc = reply.rpartition(b",")
        expected_length = 93 if reply.startswith(b"P1R2,") else 136  # splitlines removes CRLF.
        assert len(reply) == expected_length
        assert binascii.crc_hqx(body + b",",0xffff) == int(crc,16)
    if mode == 0:
        print(trace.strip().splitlines()[-1], flush=True)
        continue
    header, points, failures, trips = read_trace(capture)
    report = summarize(header, points, failures, trips, 400)
    if name == "sensorless":
        check_trace_boundaries(trace, header, points, report["first_run_ms"])
        with TemporaryDirectory() as directory:
            path = Path(directory) / "idle.log"
            for source, flags in (("adc", 4), ("sample", 2)):
                path.write_text(run([path_test, f"--idle-{source}-fault"], capture=True), encoding="ascii")
                idle = summarize(*read_trace(path), 400)
                assert idle["fault_flags"] == flags and idle["action_reason"] == 0
                assert idle["recorded_points"] == 0 and idle["first_run_ms"] is None
                if source == "adc":
                    failure, = idle["device_failures"]
                    assert (failure["reason"], failure["sequence"], failure["stamp_us"],
                            failure["detail"]) == (34, 100, 10000, 1)
                else:
                    assert not idle["device_failures"]
    assert report["speed_controller"] == speed_modes[speed_mode]
    assert report["mode"] == {1:"encoder_smo", 2:"sensorless", 3:"sensorless_witness"}[mode]
    assert report["recorded_points"] == 125 and report["fault_flags"] == 0
    assert any(p["phase_residual_milli"] < 0 and p["phase_aligned"] == 1 for p in points)
    assert any(p["phase_residual_milli"] == 0 and p["phase_aligned"] == 1 for p in points)
    if mode==1:
        assert report["electrical_angle_rms_deg"] < 10
    else:
        assert 1300 < report["first_run_ms"] < 1900 and report["blend_peak_ma"] < 65
    digest, = (line for line in trace.splitlines() if line.startswith("PWM_DIGEST "))
    load_rows = [line.split(",")[1:] for line in trace.splitlines() if line.startswith("LOAD_STEP,")]
    assert len(load_rows) == (3 if mode == 2 else 0)
    for selected_mode, *metrics in load_rows:
        assert int(selected_mode) == speed_mode
        load_results.append((speed_modes[speed_mode], *metrics))
    if name=="sensorless_reverse_edge":
        assert report["target_rpm"] == -105 and report["acquire_command_rpm"] == 50
        assert report["estimated_rpm_mean"] < 0
        tracking = report["speed_tracking_at_target"]
        assert tracking["source"] == "observer_estimate"
        assert tracking["peak_overshoot_rpm"] < 7.0
        assert tracking["final_window_mae_rpm"] < 5.0
        print("PASS reverse firmware path with 105 rpm target and 50 rpm I/f limit", flush=True)
    if mode==2 and not overrides:
        standalone[speed_mode] = points, digest
    if mode==3:
        independent_points, standalone_digest = standalone[speed_mode]
        assert digest == standalone_digest
        assert report["witness_missing_points"] == 6
        assert report["blend_witness"]["speed_intervals"] >= 4
        assert report["final_window_witness"]["electrical_angle_rms_deg"] < 10
        assert report["speed_tracking_at_target"]["source"] == "witness_encoder_intervals"
        # 同一独立对象；编码器连上、掉帧或超龄，都不能改变控制结果。
        def control_output(frame):
            return tuple(frame[k] for k in ("control_phase", "iq_ref_ma", "ccr_u", "ccr_v", "ccr_w", "stage"))
        assert list(map(control_output, independent_points)) == list(map(control_output, points))
        print("PASS witness validity and missing frames leave PWM and stage identical", flush=True)
    bad = output / "corrupt_trace.log"
    bad.write_text(trace.replace("P1D1,00000000", "P1D1,00000001", 1), encoding="utf-8")
    try:
        read_trace(bad)
    except ValueError as error:
        assert str(error) == "CRC mismatch"
    else:
        raise AssertionError("Corrupted UART frame accepted")
    # A frame with valid CRC and index can still carry an invalid ADC sequence.
    lines = trace.splitlines()
    sample_line = next(i for i, line in enumerate(lines) if line.startswith("P1D1,00000001,"))
    words = lines[sample_line].split(",")
    words[2] = f"{(int(words[2],16)+1)&0xffffffff:08X}"
    body = ",".join(words[:-1]) + ","
    lines[sample_line] = body + f"{binascii.crc_hqx(body.encode('ascii'),0xffff):04X}"
    bad.write_text("\n".join(lines) + "\n", encoding="utf-8")
    try:
        read_trace(bad)
    except ValueError as error:
        assert str(error) == "invalid sample sequence or time order"
    else:
        raise AssertionError("Out-of-sequence UART frame accepted")
    print(trace.strip().splitlines()[-1], flush=True)

comparison = output / "speed_comparison.csv"
with comparison.open("w", encoding="utf-8", newline="") as stream:
    writer = csv.writer(stream)
    writer.writerow(("controller", "target_rpm", "acquire_rpm", "load_micro_nm", "inertia_ratio", "adc_noise_peak_counts",
                     "peak_below_target_rpm", "peak_load_induced_drop_rpm", "recover_1rpm_ms", "load_mae_rpm", "tail_speed_std_rpm",
                     "near_current_limit_ms_20ms_trace", "peak_unload_overshoot_rpm"))
    writer.writerows(load_results)
print(f"Speed controller comparison: {comparison}", flush=True)
