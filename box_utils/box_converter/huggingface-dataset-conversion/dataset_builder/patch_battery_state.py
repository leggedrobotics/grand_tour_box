"""\
rebuild only the anymal_state_battery tar of an already published mission

the original release re-deserialized pdb_msgs/BatteryState with the anymal_msgs/BatteryState
layout, which corrupted every field after cell_temperature. this rebuilds the tar from the
mission's *_anymal_state.bag with the fixed parser and checks it against the bag and against
the published tar (same messages and timestamps) before it is used to replace the published one

python -m dataset_builder.patch_battery_state --mission_name=2024-11-03-13-59-54 \
    --bags_path=<dir with the anymal_state bag> --published_tar=<published anymal_state_battery.tar> \
    --output_path=<dir that receives <mission>/data/anymal_state_battery.tar>
"""

from __future__ import annotations

import json
import shutil
import tarfile
import tempfile
from argparse import ArgumentParser
from pathlib import Path
from typing import Any
from typing import Dict

import numpy as np
import zarr

from dataset_builder.build_data import DATA_PREFIX
from dataset_builder.build_data import _generate_dataset_from_topic_description_and_attribute_types
from dataset_builder.build_data import _tar_ball_dirs_in_dir
from dataset_builder.dataset_config import load_config
from dataset_builder.message_parsing import extract_header_metadata_from_deserialized_message
from dataset_builder.utils import messages_in_bag_with_topic

ALIAS = "anymal_state_battery"
DEFAULT_CONFIG_PATH = Path(__file__).parent.parent / "configs" / "grandtour_release.yaml"
SENSOR_VALUE_FIELDS = (
    "cell_temperature",
    "fet_temperature",
    "bms_temperature",
    "voltage",
    "current",
    "state_of_charge",
    "humidity",
    "pressure",
)
# fields the original release parsed correctly, they must not change
UNCHANGED_FIELDS = ("timestamp", "sequence_id", "is_connected", "cell_temperature")
CURRENT_LIMIT = 32.767


def _check_against_bag(group: zarr.Group, bag_path: Path, topic: str) -> None:
    messages = list(messages_in_bag_with_topic(bag_path, topic, progress_bar=False))
    assert group["current"].shape[0] == len(messages), "message count differs from bag"

    for key in SENSOR_VALUE_FIELDS:
        expected = np.array([getattr(m, key).value for m in messages], dtype=np.float32)
        np.testing.assert_array_equal(group[key][:], expected, err_msg=key)

    cell_voltages = np.array([m.cell_voltages.values for m in messages], dtype=np.float32)
    np.testing.assert_array_equal(group["cell_voltages"][:], cell_voltages, err_msg="cell_voltages")
    stamps = np.array([m.header.stamp.to_sec() for m in messages], dtype=np.float64)
    np.testing.assert_array_equal(group["timestamp"][:], stamps, err_msg="timestamp")


def _check_against_published(group: zarr.Group, published_tar: Path) -> None:
    with tempfile.TemporaryDirectory() as tmp:
        with tarfile.open(published_tar) as tar:
            members = [m for m in tar.getmembers() if m.isfile() or m.isdir()]
            assert all(m.name == ALIAS or m.name.startswith(ALIAS + "/") for m in members), "unexpected tar layout"
            tar.extractall(tmp, members=members)
        published = zarr.open_group(str(Path(tmp) / ALIAS), mode="r")

        for key in UNCHANGED_FIELDS:
            np.testing.assert_array_equal(group[key][:], published[key][:], err_msg=key)
        for key in ("frame_id", "topic"):
            assert group.attrs[key] == published.attrs[key], f"attribute {key} differs from published"


def _check_ranges(group: zarr.Group) -> Dict[str, Any]:
    current = group["current"][:]
    voltage = group["voltage"][:]
    soc = group["state_of_charge"][:]
    cells = group["cell_voltages"][:]

    assert np.all(np.abs(current) <= CURRENT_LIMIT + 1e-3), "current outside the 16 bit mA range"
    assert np.all((voltage > 30.0) & (voltage < 60.0)), "battery voltage implausible"
    assert np.all((soc >= 0.0) & (soc <= 1.0)), "state of charge outside [0, 1]"
    assert np.all((cells > 2.5) & (cells < 4.5)), "cell voltage implausible"
    assert np.allclose(cells.sum(axis=1), voltage, atol=0.5), "cell voltages do not add up to battery voltage"

    return {
        "messages": int(current.shape[0]),
        "current_min": float(current.min()),
        "current_max": float(current.max()),
        "current_clipped": int(np.isclose(np.abs(current), CURRENT_LIMIT, atol=5e-4).sum()),
        "voltage_range": [float(voltage.min()), float(voltage.max())],
        "soc_range": [float(soc.min()), float(soc.max())],
        "cell_temperature_range": [float(group["cell_temperature"][:].min()), float(group["cell_temperature"][:].max())],
    }


def patch_mission(mission_name: str, bags_path: Path, published_tar: Path, output_path: Path) -> Dict[str, Any]:
    topic_registry, _ = load_config(DEFAULT_CONFIG_PATH, mission_name)
    attribute_types, topic_desc = topic_registry[ALIAS]
    bag_path = bags_path / topic_desc.file

    # same per-topic metadata as build_metadata_part
    first_message = next(messages_in_bag_with_topic(bag_path, topic_desc.topic, progress_bar=False))
    metadata = {ALIAS: {**extract_header_metadata_from_deserialized_message(first_message, topic_desc), "topic": ALIAS}}

    dataset_path = output_path / mission_name
    data_path = dataset_path / DATA_PREFIX
    if data_path.exists():
        shutil.rmtree(data_path)

    _generate_dataset_from_topic_description_and_attribute_types(
        dataset_path,
        bag_path,
        topic_desc=topic_desc,
        attribute_types=attribute_types,
        metadata=metadata,
        max_messages=-1,
    )

    group = zarr.open_group(str(data_path / ALIAS), mode="r")
    _check_against_bag(group, bag_path, topic_desc.topic)
    _check_against_published(group, published_tar)
    summary = _check_ranges(group)

    # the published dataset keeps data/.zgroup outside the tar, only the topic folder is replaced
    _tar_ball_dirs_in_dir(data_path, remove=True)
    (data_path / ".zgroup").unlink()

    return {"mission": mission_name, "tar": str(data_path / f"{ALIAS}.tar"), **summary}


def main() -> int:
    parser = ArgumentParser(description="Rebuild the anymal_state_battery tar of a published mission")
    parser.add_argument("--mission_name", required=True)
    parser.add_argument("--bags_path", type=Path, required=True)
    parser.add_argument("--published_tar", type=Path, required=True)
    parser.add_argument("--output_path", type=Path, required=True)
    args = parser.parse_args()

    summary = patch_mission(args.mission_name, args.bags_path, args.published_tar, args.output_path)
    print(json.dumps(summary))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
