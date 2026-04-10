from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path


def parse_cone_map(path: Path) -> dict[int, tuple[float, float]]:
    cone_map: dict[int, tuple[float, float]] = {}
    current_id: int | None = None
    current_values: list[float] = []

    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line:
            continue

        if line.endswith(":") and not line.startswith("-"):
            if current_id is not None:
                raise ValueError(f"Invalid cone map format in {path}: unfinished entry for {current_id}")
            current_id = int(line[:-1])
            current_values = []
            continue

        if line.startswith("-"):
            if current_id is None:
                raise ValueError(f"Invalid cone map format in {path}: value without cone id")
            value_text = line[1:].strip()
            if value_text.startswith(":"):
                value_text = value_text[1:].strip()
            current_values.append(float(value_text))
            if len(current_values) == 2:
                cone_map[current_id] = (current_values[0], current_values[1])
                current_id = None
                current_values = []
            continue

        raise ValueError(f"Unsupported line in {path}: {raw_line!r}")

    if current_id is not None:
        raise ValueError(f"Invalid cone map format in {path}: unfinished entry for {current_id}")

    return cone_map


def parse_boundaries(path: Path) -> dict[str, list[int]]:
    boundaries = {"left": [], "right": []}
    current_side: str | None = None

    for raw_line in path.read_text(encoding="utf-8").splitlines():
        line = raw_line.strip()
        if not line:
            continue

        if line == "left:" or line == "right:":
            current_side = line[:-1]
            continue

        if line.startswith("-"):
            if current_side is None:
                raise ValueError(f"Invalid boundary format in {path}: value without side")
            boundaries[current_side].append(int(line[1:].strip()))
            continue

        raise ValueError(f"Unsupported line in {path}: {raw_line!r}")

    return boundaries


def midpoint(left: tuple[float, float], right: tuple[float, float]) -> tuple[float, float]:
    return ((left[0] + right[0]) / 2.0, (left[1] + right[1]) / 2.0)


def build_start_pose(mid_points: list[dict[str, float]]) -> dict[str, float]:
    if not mid_points:
        return {
            "x": 0.0,
            "y": 0.0,
            "z": 0.24,
            "roll": 0.0,
            "pitch": 0.0,
            "yaw": 0.0,
        }

    yaw = 0.0
    for first_point, second_point in zip(mid_points, mid_points[1:]):
        dx = second_point["x"] - first_point["x"]
        dy = second_point["y"] - first_point["y"]
        if abs(dx) > 1e-9 or abs(dy) > 1e-9:
            yaw = math.atan2(dy, dx)
            break

    return {
        "x": mid_points[0]["x"],
        "y": mid_points[0]["y"],
        "z": 0.24,
        "roll": 0.0,
        "pitch": 0.0,
        "yaw": yaw,
    }


def build_track_json(track_index: int, cone_map_path: Path, boundaries_path: Path) -> dict:
    cone_map = parse_cone_map(cone_map_path)
    boundaries = parse_boundaries(boundaries_path)

    left_ids = boundaries["left"]
    right_ids = boundaries["right"]
    paired_count = min(len(left_ids), len(right_ids))

    if len(left_ids) != len(right_ids):
        print(
            f"[WARN] {cone_map_path.name}: left/right boundary lengths differ "
            f"({len(left_ids)} vs {len(right_ids)}), truncating to {paired_count}",
            flush=True,
        )

    cones: list[dict[str, object]] = []
    mid_points: list[dict[str, float]] = []

    for cone_number, (left_id, right_id) in enumerate(zip(left_ids[:paired_count], right_ids[:paired_count]), start=1):
        left_position = cone_map[left_id]
        right_position = cone_map[right_id]

        cones.append(
            {
                "name": f"cone_L_{cone_number:03d}",
                "color": "red",
                "size": "small",
                "x": left_position[0],
                "y": left_position[1],
                "z": 0.0,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
            }
        )
        cones.append(
            {
                "name": f"cone_R_{cone_number:03d}",
                "color": "blue",
                "size": "small",
                "x": right_position[0],
                "y": right_position[1],
                "z": 0.0,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
            }
        )

        mid_x, mid_y = midpoint(left_position, right_position)
        mid_points.append({"x": mid_x, "y": mid_y, "z": 0.0})

    for extra_number, cone_id in enumerate(left_ids[paired_count:], start=paired_count + 1):
        position = cone_map[cone_id]
        cones.append(
            {
                "name": f"cone_L_{extra_number:03d}",
                "color": "red",
                "size": "small",
                "x": position[0],
                "y": position[1],
                "z": 0.0,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
            }
        )

    for extra_number, cone_id in enumerate(right_ids[paired_count:], start=paired_count + 1):
        position = cone_map[cone_id]
        cones.append(
            {
                "name": f"cone_R_{extra_number:03d}",
                "color": "blue",
                "size": "small",
                "x": position[0],
                "y": position[1],
                "z": 0.0,
                "roll": 0.0,
                "pitch": 0.0,
                "yaw": 0.0,
            }
        )

    track_name = f"fsd_racetrack_{track_index}_track"
    return {
        "track_name": track_name,
        "start_pose": build_start_pose(mid_points),
        "cones": cones,
        "mid_points": mid_points,
    }


def discover_track_pairs(dataset_dir: Path) -> list[tuple[int, Path, Path]]:
    pairs: list[tuple[int, Path, Path]] = []
    for cone_map_path in sorted(dataset_dir.glob("cone_map_*.yaml")):
        match = re.search(r"(\d+)", cone_map_path.stem)
        if not match:
            continue
        track_index = int(match.group(1))
        boundaries_path = dataset_dir / f"boundaries_{track_index}.yaml"
        if not boundaries_path.exists():
            raise FileNotFoundError(f"Missing boundary file for track {track_index}: {boundaries_path}")
        pairs.append((track_index, cone_map_path, boundaries_path))
    return sorted(pairs, key=lambda item: item[0])


def write_track_json(output_dir: Path, track_data: dict, overwrite: bool) -> Path:
    output_dir.mkdir(parents=True, exist_ok=True)
    output_path = output_dir / f"{track_data['track_name'].removesuffix('_track')}.json"
    if output_path.exists() and not overwrite:
        raise FileExistsError(f"Output file already exists: {output_path}")

    output_path.write_text(json.dumps(track_data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return output_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Convert FSD racetrack dataset YAML files to track JSON files.")
    parser.add_argument(
        "--dataset-dir",
        type=Path,
        default=Path("others/fsd_racetrack_dataset/dataset"),
        help="Directory containing cone_map_*.yaml and boundaries_*.yaml",
    )
    parser.add_argument(
        "--output-dir",
        type=Path,
        default=Path("src/hps_core/tracks/FSD_racetrack"),
        help="Directory where the generated JSON files will be written",
    )
    parser.add_argument(
        "--overwrite",
        action="store_true",
        help="Overwrite existing JSON files in the output directory",
    )
    args = parser.parse_args()

    dataset_dir = args.dataset_dir.resolve()
    output_dir = args.output_dir.resolve()

    if not dataset_dir.exists():
        raise FileNotFoundError(f"Dataset directory does not exist: {dataset_dir}")

    track_pairs = discover_track_pairs(dataset_dir)
    if not track_pairs:
        raise FileNotFoundError(f"No track pairs found in {dataset_dir}")

    written_paths: list[Path] = []
    for track_index, cone_map_path, boundaries_path in track_pairs:
        track_data = build_track_json(track_index, cone_map_path, boundaries_path)
        written_paths.append(write_track_json(output_dir, track_data, overwrite=args.overwrite))

    print(f"[OK] Generated {len(written_paths)} track files in {output_dir}")


if __name__ == "__main__":
    main()