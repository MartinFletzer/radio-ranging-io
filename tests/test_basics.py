import os
import subprocess
import sys

import pytest

from radio_ranging_io import framing
from radio_ranging_io.config import ConfigError, load_config
from radio_ranging_io.merger import TimeOrderedMerger
from radio_ranging_io import semtech


def test_xor_known_lines():
    # real lines from the BLE board and the NUCLEO
    for line in ("$CSR,ANC1_A,1.234,1.310,35*20",
                 "$LRB,1,7637,630219368,OK,96949.55,24.06,*49"):
        assert framing.split(line) is not None
        body = line[1:line.rfind("*")]
        assert framing.frame(body) == line


def test_bad_checksum_and_format():
    with pytest.raises(framing.FrameError) as e:
        framing.split("$LRB,1,7637,630219368,OK,96949.55,24.06,*48")
    assert e.value.reason == "checksum"
    with pytest.raises(framing.FrameError) as e:
        framing.split("$LRB,1,7637,630219368,OK,969")      # truncated
    assert e.value.reason == "format"
    assert framing.split("[LORA] Start") is None


def test_config_ok(cfg):
    assert cfg.devices["lora0"].node == 48
    assert cfg.calibration.lora_offset(48, 1) == (0.5, 0.4)
    assert cfg.calibration.ble_offset("0A:BC:DE:00:00:01", 0)[0] == 0.25
    assert [a.site_id for a in cfg.anchors] == ["lora:1"]


@pytest.mark.parametrize("text, msg", [
    ("devices: {x: {type: lora_nucleo, port: /a}}", "box_id missing"),
    ("box_id: b\ndevices: {x: {type: gps, port: /a}}", "type"),
    ("box_id: b\ndevices: {x: {type: lora_nucleo}}", "port missing"),
    ("box_id: b\ndevices: {x: {type: lora_nucleo, port: /a, node: 99}}", "node"),
    ("box_id: b\ndevices: {x: {type: lora_nucleo, port: /a, format: v7}}", "format"),
    ("box_id: b\ndevices: {x: {type: lora_nucleo, port: /a}, y: {type: lora_nucleo, port: /a}}",
     "more than once"),
    ("box_id: b\ndevices: {x: {type: lora_nucleo, port: /a, bad: 1}}", "unknown keys"),
    ("box_id: b\ndevices: {x: {type: lora_nucleo, port: /a}}\nfiles: {anchors: missing.yaml}",
     "does not exist"),
    ("box_id: b\ndevices: {x: {type: lora_nucleo, port: /a}}\nframes: {a: {parent: z}}",
     "parent"),
])
def test_config_rejected(tmp_path, text, msg):
    p = tmp_path / "box.yaml"
    p.write_text(text)
    with pytest.raises(ConfigError, match=msg):
        load_config(str(p))


def test_no_ros_import():
    src = os.path.join(os.path.dirname(__file__), "..", "src", "radio_ranging_io")
    code = ("import sys, radio_ranging_io, radio_ranging_io.cli, radio_ranging_io.export, "
            "radio_ranging_io.sim\n"
            "bad=[m for m in sys.modules if m.split('.')[0] in ('rclpy','rospy','rosbag2_py')]\n"
            "assert not bad, bad")
    env = dict(os.environ, PYTHONPATH=os.path.abspath(os.path.join(src, "..")))
    subprocess.run([sys.executable, "-c", code], check=True, env=env)
    for root, _, files in os.walk(src):
        for f in files:
            if f.endswith(".py"):
                text = open(os.path.join(root, f), encoding="utf-8").read()
                assert "import rclpy" not in text


def test_semtech_matches_firmware_example():
    # $LRR meas 603 from the device: dist_corr 2.11 -> dist_poly 2.81
    assert abs(semtech.poly(2.11) - 2.81) < 0.015      # the firmware uses the unrounded median
    assert semtech.poly(150.0) == 150.0
    assert semtech.level_corr(500) == semtech.CORR_SF6BW1600[159]


class _M:
    def __init__(self, t, rx):
        self.t_mono_ns, self.rx_mono_ns = t, rx


def test_merger_orders_by_measurement_time():
    mg = TimeOrderedMerger(delay_s=1.0)
    out = []
    out += mg.push(_M(5_000_000_000, 5_100_000_000))
    out += mg.push(_M(4_500_000_000, 5_200_000_000))     # received later, measured earlier
    out += mg.push(_M(7_000_000_000, 7_000_000_000))
    out += mg.flush()
    assert [m.t_mono_ns for m in out] == [4_500_000_000, 5_000_000_000, 7_000_000_000]
    assert mg.late == 0
