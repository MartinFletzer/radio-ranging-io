import os
import textwrap

import pytest

from radio_ranging_io.config import load_config

BOX_LORA = textwrap.dedent("""\
    box_id: test
    settle_s: 0.0
    devices:
      lora0: {type: lora_nucleo, port: /dev/null-lora, baud: 115200, format: v1, node: 48}
    files: {anchors: anchors.yaml, calibration: calibration.yaml}
""")
ANCHORS = textwrap.dedent("""\
    site: test
    origin: {lat: 0, lon: 0, h: 0}
    anchors:
      - {site_id: "lora:1", tech: lora, xyz: [1, 2, 3]}
""")
CALIB = textwrap.dedent("""\
    lora:
      - {initiator: 48, node: 1, offset_m: 0.5, sigma_m: 0.4}
    ble:
      - {anchor_id: "0a:bc:de:00:00:01", ap: 0, offset_m: 0.25}
""")


@pytest.fixture
def cfg_dir(tmp_path):
    (tmp_path / "box.yaml").write_text(BOX_LORA)
    (tmp_path / "anchors.yaml").write_text(ANCHORS)
    (tmp_path / "calibration.yaml").write_text(CALIB)
    return tmp_path


@pytest.fixture
def cfg(cfg_dir):
    return load_config(os.path.join(cfg_dir, "box.yaml"))
