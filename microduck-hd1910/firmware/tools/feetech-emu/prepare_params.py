#!/usr/bin/env python3
"""Make a host copy of robotd.toml: calibration + content-addressed policy paths.

No policy is disabled, replaced by a different network, or loaded from the robot.
Every configured network must have a local bundle: robotd loads all skill slots.
"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import tomllib

HERE = Path(__file__).resolve().parent
FIRMWARE = HERE.parent.parent


def prepare(source, calibration, roots, prefix_maps=()):
    data = tomllib.loads(source)
    old_calibration = data["bus"]["feetech_calibration"]
    source = source.replace(json.dumps(old_calibration), json.dumps(str(calibration.resolve())))
    local = {}
    for root in roots:
        for path in sorted(root.rglob("policy.onnx")):
            digest = hashlib.sha256(path.read_bytes()).hexdigest()
            local.setdefault(digest[:32], path.resolve())
    mapped, unmatched = {}, set()
    for path in re.findall(r'"([^"\n]+/policy\.onnx)"', source):
        key = Path(path).parent.name
        replacement = local.get(key)
        for remote, host in prefix_maps:
            if path.startswith(remote.rstrip("/") + "/"):
                replacement = Path(host) / path[len(remote.rstrip("/"))+1:]
                break
        if replacement is not None and replacement.is_file():
            mapped[path] = str(replacement.resolve())
            source = source.replace(json.dumps(path), json.dumps(str(replacement.resolve())))
        elif not Path(path).is_file():
            unmatched.add(path)
    # Verify the resulting file is still valid TOML and uses native Feetech IO.
    result = tomllib.loads(source)
    if result["bus"]["protocol"] != "feetech":
        raise ValueError("integration config must select protocol=feetech")
    return source, mapped, sorted(unmatched)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path, help="read-only copy of robot's robotd.toml")
    parser.add_argument("output", type=Path)
    parser.add_argument("--calibration", type=Path, default=HERE / "calibration.toml")
    parser.add_argument("--model-root", type=Path, action="append", default=[],
                        help="extra directory of model bundles (e.g. packaging/models)")
    parser.add_argument("--path-map", action="append", default=[], metavar="REMOTE=HOST",
                        help="explicit bundle prefix map for non-content-addressed studio/roller paths")
    args = parser.parse_args()
    prefix_maps = []
    for mapping in args.path_map:
        if "=" not in mapping:
            parser.error("--path-map requires REMOTE=HOST")
        remote, host = mapping.split("=", 1)
        prefix_maps.append((remote, Path(host).resolve()))
    source, mapped, unmatched = prepare(args.source.read_text(), args.calibration,
                                       [FIRMWARE / "policies", FIRMWARE / "packaging/models", *args.model_root],
                                       prefix_maps)
    if unmatched:
        parser.error("missing local policy bundles: " + ", ".join(unmatched))
    if args.source.resolve() == args.output.resolve():
        parser.error("output must be a separate host copy")
    args.output.write_text(source)
    print(json.dumps({"params": str(args.output.resolve()), "mapped": mapped}, indent=2))


if __name__ == "__main__":
    main()
