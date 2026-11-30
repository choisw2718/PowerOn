"""Collect Pi feedback with the drive disarmed and print TOML settings."""

import math


def sample(client):
    state = client.status()
    if state["mode"] is not None or state["fault"] is not None or state["sample"] is None:
        raise RuntimeError("calibration needs an idle controller and healthy device feedback")
    stamp, counts, tick = state["sample"]
    return state["instance"], stamp, counts, tick


def check_sequence(measurements):
    for earlier, later in zip(measurements, measurements[1:]):
        if earlier[0] != later[0] or earlier[1] >= later[1]:
            raise RuntimeError("Pi restarted or the samples did not advance")


def rear_scales(distance, start, end):
    check_sequence((start, end))
    if not math.isfinite(distance) or distance < 0.20:
        raise ValueError("use a measured forward distance of at least 0.20 m")
    deltas = [(last - first + 2**31) % 2**32 - 2**31
              for first, last in zip(start[2], end[2])]
    if any(abs(value) < 10 for value in deltas):
        raise ValueError("both wheel encoders must report at least 10 counts")
    return tuple(distance / value for value in deltas)


def measure_rear(client, distance):
    input("모터 구동을 차단하고 앞바퀴를 직진으로 맞춘 뒤 Enter > ")
    start = sample(client)
    input("차를 앞으로 밀고 거리를 확인한 뒤 정지 상태에서 Enter > ")
    end = sample(client)
    left, right = rear_scales(distance, start, end)
    print(f"[rear]\nleft_m_per_count = {left:.10g}\nright_m_per_count = {right:.10g}")


def measure_steering(client):
    samples = []
    for label in ("직진", "왼쪽 허용 끝", "오른쪽 허용 끝"):
        input(f"조향 토크가 꺼진 상태에서 앞빔을 {label}에 놓고 Enter > ")
        samples.append(sample(client))
    check_sequence(samples)
    center, left, right = (item[3] for item in samples)
    if not min(left, right) < center < max(left, right) or max(abs(left - center), abs(right - center)) > 512:
        raise ValueError("직진 틱이 좌우 사이에 있고 모든 틱이 같은 단회전 범위에 있어야 합니다.")
    print(f"[steering]\ncenter_tick = {center}\nleft_tick = {left}\nright_tick = {right}")
