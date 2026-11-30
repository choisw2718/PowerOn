"""Guide an unpowered forward roll using the Nano's existing Wi-Fi telemetry."""

import json
import os
import re
import tempfile
import time
from pathlib import Path

from hardware import straight_encoder_scales
from hardware.generate_firmware_profile import HEADER, render_header
from vehicle.drive_data import ROOT, acquire_lock, session
from vehicle.drive_data.analysis import analyze_run
from vehicle.wifi.client import WifiController
from .keyboard import KeyboardInput
from .rear_drive import RearSession


def capture_push(controller, rate):
    rear = RearSession(controller)
    summary = rear.receive("STATUS ", timeout=2.0)
    if not {"mode=dual_rear", "telemetry=1", "armed=0", "enabled=0"} <= set(summary.split()):
        raise ValueError("정지 상태에서 상세 기록을 지원하는 듀얼 후륜 일반 펌웨어를 사용하세요.")
    rear.read_status(summary)
    rear.read_status()  # The client also requested STATUS during connection.
    rear.enable_telemetry(summary, rate)
    print("앞바퀴를 직진으로 놓고 출발 표시에서 잠시 정지하세요.", flush=True)
    rear.capture_until(time.monotonic() + 1.0)
    print("이제 차를 앞으로 한 번 미세요. 도착 표시에서 멈춘 뒤 Enter를 누르세요. Q는 취소입니다.", flush=True)
    with KeyboardInput() as keyboard:
        while rear.telemetry_interval is not None:
            rear.poll_telemetry()
            key = keyboard.read(0.01)
            if key in ("\r", "\n"):
                break
            if key in ("q", "Q", "\x1b", ""):
                raise KeyboardInterrupt
    rear.capture_until(time.monotonic() + 0.65)
    if rear.telemetry_interval is None:
        raise ValueError("측정 중 Nano 표본 수신이 중단됐습니다. 연결을 확인하고 다시 기록하세요.")


def atomic_write(path, data):
    with tempfile.NamedTemporaryFile(dir=path.parent, delete=False) as temp:
        tmp_path = Path(temp.name)
    try:
        tmp_path.write_bytes(data)
        os.replace(tmp_path, path)
    finally:
        tmp_path.unlink(missing_ok=True)


def apply_straight_inputs(inputs, recorded_profile, root=ROOT):
    keys = ("straight_distance_m", "left_straight_counts", "right_straight_counts")
    if set(inputs) != set(keys) or straight_encoder_scales(inputs) is None:
        raise ValueError("유효한 양쪽 엔코더 보정값이 필요합니다.")
    path = root / "hardware/control_profile.json"
    header = root / HEADER.relative_to(ROOT)
    lock_dir = root / "build"
    lock_dir.mkdir(exist_ok=True)
    with acquire_lock(lock_dir / ".encoder-calibration.lock"):
        before = path.read_bytes()
        source = before.decode("utf-8")
        profile = json.loads(source)
        rear = profile["dual_rear"]
        if (profile["cad"]["hardware_revision"] != recorded_profile["cad"]["hardware_revision"]
                or any(rear.get(k) != recorded_profile["dual_rear"].get(k)
                       and rear.get(k, {}).get("value") != inputs[k] for k in keys)):
            raise ValueError("측정 후 차량 개정 또는 후륜 보정값이 변경됐습니다. 현재 차체를 확인하세요.")
        for key in keys:
            rear.setdefault(key, {})["value"] = inputs[key]
            # Preserve the compact annotated profile, including unrelated numeric precision.
            pattern = rf'("{key}"\s*:\s*\{{\s*"value"\s*:\s*)[-+0-9.eE]+'
            source = re.sub(pattern, lambda m: m[1] + json.dumps(inputs[key]), source)
        if json.loads(source) != profile:  # Older profiles can lack the three inputs.
            source = json.dumps(profile, ensure_ascii=False, indent=2, allow_nan=False) + "\n"
        parameters = {section: {name: entry["value"] for name, entry in fields.items()}
                      for section, fields in profile.items()}
        generated = render_header(parameters).encode("utf-8")
        updated = source.encode("utf-8")
        previous_header = header.read_bytes() if header.is_file() else None
        try:
            if updated != before:
                atomic_write(path, updated)
            if previous_header != generated:
                atomic_write(header, generated)
        except (OSError, KeyboardInterrupt) as error:
            both_written = isinstance(error, KeyboardInterrupt) and header.is_file() and header.read_bytes() == generated
            if not both_written and updated != before and path.read_bytes() == updated:
                atomic_write(path, before)
            raise


def run_encoder_calibration(args, host):
    print("모터 전원을 끄고 Nano와 두 엔코더의 전원을 켜세요. 준비되면 Enter를 누르세요.")
    try:
        input()
        with session(args, "encoder-calibration", {"telemetry_hz": args.telemetry_hz}) as recorder:
            controller = WifiController(host, args.port, args.connect_timeout, args.ready_timeout)
            try:
                capture_push(controller, args.telemetry_hz)
            finally:
                controller.close_safely(send_idle=False)
            print(f"기록 폴더 · {recorder.folder}")
            while True:
                try:
                    distance = float(input("실제로 앞으로 민 거리(m) > "))
                    if 0.20 <= distance < float("inf"):
                        break
                except ValueError:
                    pass
                print("0.20 m 이상의 실제 거리를 숫자로 입력하세요.")
            recorder.manifest["straight_distance_m"] = distance
        if recorder.manifest["state"] != "closed":
            raise ValueError("회차 기록이 불완전합니다. 저장 상태를 확인하세요.")
        report, _ = analyze_run(recorder.folder, straight_distance_m=distance)
        push = report["straight_push"]
        inputs = push["dual_rear_inputs"]
        for side, label, scale in zip(("left", "right"), ("왼쪽", "오른쪽"), push["signed_m_per_raw_count"]):
            print(f"{label} · {inputs[side + '_straight_counts']:+d} count, {scale * 1000:+.6g} mm/count")
        if input("이 결과를 공용 프로필과 Nano 헤더에 저장할까요? [y/N] ").strip().lower() in ("y", "yes"):
            apply_straight_inputs(inputs, recorder.manifest["hardware_profile"])
            print("보정값을 저장했습니다. Nano에 적용하려면 펌웨어를 빌드하고 업로드하세요.")
        return 0
    except (KeyboardInterrupt, EOFError):
        print("\n보정을 취소했습니다.")
        return 130
    except (OSError, RuntimeError, ValueError, KeyError) as error:
        print(f"엔코더 보정 중단 · {error}")
        return 1
