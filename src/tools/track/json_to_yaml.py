#!/usr/bin/env python3
"""Convert track JSON files to YAML files.

Default behavior converts all JSON files from:
  src/hps/hps_core/tracks
to:
  src/hps/hps_description/tracks
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path
from typing import Any

try:
	import yaml
except ImportError as exc:  # pragma: no cover
	raise SystemExit(
		"Missing dependency: pyyaml. Install with: pip install pyyaml"
	) from exc


HEADER = (
	"# Auto-generated from tracks_json.\n"
	"# Contains track_name, start_pose and cones for xacro/model assembly.\n"
)


def parse_args() -> argparse.Namespace:
	parser = argparse.ArgumentParser(
		description="Convert track JSON file(s) to YAML format."
	)
	parser.add_argument(
		"--input",
		type=Path,
		help="Input JSON file or directory. Default: src/hps/hps_core/tracks",
	)
	parser.add_argument(
		"--output-dir",
		type=Path,
		help="Output YAML directory. Default: src/hps/hps_description/tracks",
	)
	parser.add_argument(
		"--output-file",
		type=Path,
		help="Output YAML file path (only valid when --input is a single JSON file).",
	)
	parser.add_argument(
		"--overwrite",
		action="store_true",
		help="Overwrite existing YAML files. Default is skip existing files.",
	)
	return parser.parse_args()


def default_dirs() -> tuple[Path, Path]:
	workspace_root_str = os.environ.get("HPS_WS_PATH")
	if not workspace_root_str:
		raise SystemExit(
			"Environment variable HPS_WS_PATH is not set. "
			"Please export it to your workspace root, e.g. export HPS_WS_PATH=/path/to/HPS_ws"
		)

	workspace_root = Path(workspace_root_str).expanduser().resolve()
	if not workspace_root.exists() or not workspace_root.is_dir():
		raise SystemExit(
			f"HPS_WS_PATH is not a valid directory: {workspace_root}"
		)

	input_dir = workspace_root / "src/hps/hps_core/tracks"
	output_dir = workspace_root / "src/hps/hps_description/tracks"
	return input_dir, output_dir


def build_yaml_payload(track_data: dict[str, Any]) -> dict[str, Any]:
	payload: dict[str, Any] = {}
	for key in ("track_name", "start_pose", "cones", "mid_points"):
		if key in track_data:
			payload[key] = track_data[key]
	return payload


def json_to_yaml_text(json_path: Path) -> str:
	with json_path.open("r", encoding="utf-8") as f:
		data = json.load(f)

	if not isinstance(data, dict):
		raise ValueError(f"Root JSON object must be an object: {json_path}")

	payload = build_yaml_payload(data)
	if "track_name" not in payload or "start_pose" not in payload or "cones" not in payload:
		raise ValueError(
			f"Missing required keys in {json_path.name}: track_name/start_pose/cones"
		)

	yaml_text = yaml.safe_dump(
		payload,
		sort_keys=False,
		default_flow_style=False,
		allow_unicode=False,
	)
	return HEADER + yaml_text


def collect_json_files(input_path: Path) -> list[Path]:
	if input_path.is_file():
		if input_path.suffix.lower() != ".json":
			raise ValueError(f"Input file is not JSON: {input_path}")
		return [input_path]

	if input_path.is_dir():
		return sorted(p for p in input_path.glob("*.json") if p.is_file())

	raise FileNotFoundError(f"Input path does not exist: {input_path}")


def resolve_output_path(
	json_path: Path,
	input_path: Path,
	output_dir: Path,
	output_file: Path | None,
) -> Path:
	if input_path.is_file():
		if output_file is not None:
			return output_file
		return output_dir / f"{json_path.stem}.yaml"

	if output_file is not None:
		raise ValueError("--output-file only works when --input is a single JSON file")
	return output_dir / f"{json_path.stem}.yaml"


def main() -> int:
	args = parse_args()
	default_input, default_output = default_dirs()

	input_path = (args.input or default_input).resolve()
	output_dir = (args.output_dir or default_output).resolve()
	output_file = args.output_file.resolve() if args.output_file else None

	json_files = collect_json_files(input_path)
	if not json_files:
		print(f"No JSON files found in: {input_path}")
		return 0

	output_dir.mkdir(parents=True, exist_ok=True)

	converted = 0
	skipped = 0
	failed = 0

	for json_path in json_files:
		target_path = resolve_output_path(json_path, input_path, output_dir, output_file)
		if target_path.exists() and not args.overwrite:
			print(f"[SKIP] {target_path} (exists, use --overwrite)")
			skipped += 1
			continue

		try:
			yaml_text = json_to_yaml_text(json_path)
			target_path.parent.mkdir(parents=True, exist_ok=True)
			with target_path.open("w", encoding="utf-8") as f:
				f.write(yaml_text)
			print(f"[OK] {json_path} -> {target_path}")
			converted += 1
		except Exception as exc:
			print(f"[ERR] {json_path}: {exc}")
			failed += 1

	print(
		f"Done. converted={converted}, skipped={skipped}, failed={failed}, total={len(json_files)}"
	)
	return 1 if failed else 0


if __name__ == "__main__":
	sys.exit(main())
