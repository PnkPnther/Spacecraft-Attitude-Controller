import socket
import subprocess
import time
from pathlib import Path
import pytest

ADDR = ("127.0.0.1", 9000)
BIN_PATH = Path(__file__).resolve().parent.parent / "build" / "pid_daemon"


@pytest.fixture(scope="module")
def daemon():
    proc = subprocess.Popen([str(BIN_PATH)])
    time.sleep(0.2)  # Give the daemon a moment to bind the socket
    yield proc
    proc.terminate()
    proc.wait(timeout=2)


def send_cmd(payload: bytes, expect_reply: bool = True) -> str:
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
        s.settimeout(0.5)
        s.sendto(payload, ADDR)
        if not expect_reply:
            return ""
        data, _ = s.recvfrom(256)
        return data.decode().strip()


def get_telem():
    raw = send_cmd(b"TELEM")
    angle, rate, torque, jitter_us = [float(x) for x in raw.split(",")]
    return angle, rate, torque, jitter_us


def test_step_response_convergence(daemon):
    assert send_cmd(b"TARGET 30") == "OK"
    time.sleep(2.5)
    angle, rate, _, _ = get_telem()
    assert abs(angle - 30.0) < 1.0, f"Expected angle near 30, got {angle}"
    assert abs(rate) < 2.0, f"Expected rate near 0, got {rate}"


def test_target_clamping(daemon):
    assert send_cmd(b"TARGET 9999") == "OK"
    time.sleep(3.5)
    angle, _, _, _ = get_telem()
    assert 170.0 <= angle <= 185.0, f"Expected angle clamped to ~180, got {angle}"


def test_fault_injection_malformed_packets(daemon):
    bad_packets = [
        b"",
        b"GARBAGE_COMMAND",
        b"TARGET not_a_number",
        b"TARGET nan",
        b"TARGET 10 extra_tokens",
        b"\x00\xff\xfe\xfa" * 20,
    ]
    for pkt in bad_packets:
        send_cmd(pkt, expect_reply=False)

    # Daemon must still respond cleanly to telemetry requests
    angle, rate, torque, jitter_us = get_telem()
    assert all(isinstance(v, float) for v in (angle, rate, torque, jitter_us))