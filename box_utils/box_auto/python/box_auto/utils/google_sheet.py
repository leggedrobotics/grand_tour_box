import json


def read_sheet_data(spreadsheet_id=None, sheet_name_topic="topic_overview", sheet_name_mission="mission_overview"):
    """
    The 2024 Google sheet's topic and mission tables, read from the repository instead of the sheet: the mission
    registry's sheet_2024 rows (box_auto/cfg/missions.yaml) and cfg/topic_overview_2024.json, both downloaded from the
    sheet on 2026-11-09. Nothing goes online; the arguments stay for the 2024 callers.

    Returns:
        tuple: (topic_data, mission_data) - as parse_topic_rows / parse_mission_rows gave them from the live sheet.
    """
    from box_auto.utils import mission_registry

    if (sheet_name_topic, sheet_name_mission) != ("topic_overview", "mission_overview"):
        raise ValueError("Only the topic_overview and mission_overview worksheets are kept in the repository")
    rows = json.loads((mission_registry.REGISTRY.parent / "topic_overview_2024.json").read_text())["rows"]
    topic_data = parse_topic_rows(rows)
    mission_data = {name: dict(entry["sheet_2024"]) for name, entry in mission_registry.load().items() if "sheet_2024" in entry}
    return topic_data, mission_data


def parse_topic_rows(rows):
    """Pad sparse spreadsheet rows; never silently truncate a late mission."""
    keys = ["topic_name_orig", "type", "frame_id_orig", "convert", "topic_name_out", "frame_id_out", "bag_name_out"]
    current_bag_name = None
    result = []
    for row in rows:
        values = list(row) + [""] * max(0, len(keys) - len(row))
        item = dict(zip(keys, map(str, values)))
        name = item["topic_name_orig"].strip()
        if name.startswith("Bag: "):
            current_bag_name = name[len("Bag: ") :]
            prefix = "2024-11-11-12-42-47_"
            if current_bag_name.startswith(prefix):
                current_bag_name = current_bag_name[len(prefix) :]
        if name.startswith("/") and item["convert"] in ("Yes", "ROSBAG"):
            if not current_bag_name:
                raise ValueError("Converted topic has no preceding bag: " + name)
            item["bag_name_orig"] = current_bag_name
            result.append(item)
    return result


def parse_mission_rows(rows):
    if not rows:
        raise ValueError("Mission worksheet is empty")
    keys = [str(k).strip() for k in rows[0][1:]]
    populated = [k for k in keys if k]
    if len(populated) != len(set(populated)):
        raise ValueError("Mission worksheet has duplicate headers")
    result = {}
    for row in rows[1:]:
        if not row or not any(str(v).strip() for v in row):
            continue
        mission = str(row[0]).strip()
        # The sheet's labelled totals row is not an unnamed recording. Other
        # populated rows without a mission identifier must still fail.
        if not mission and any(str(value).strip() == "VALID MISSIONS" for value in row[1:]):
            continue
        if not mission or mission in result:
            raise ValueError("Missing or duplicate mission identifier: " + mission)
        values = list(row[1:]) + [""] * len(keys)
        result[mission] = {key: str(value) for key, value in zip(keys, values) if key}
    return result
