#!/usr/bin/env python3
"""Show the version and completeness of a robot calibration record."""
import argparse
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import calibration_record as record_lib


def main(argv=None):
    parser = argparse.ArgumentParser(description="Validate/show a robot calibration record")
    parser.add_argument("record", help="calibration YAML or legacy JSON record")
    parser.add_argument("--json", action="store_true")
    args = parser.parse_args(argv)
    data = record_lib.load_yaml_file(args.record)
    info = record_lib.summary(data)
    if args.json:
        print(json.dumps(info, ensure_ascii=False, indent=2))
    else:
        print("schema_version: %s" % info["schema_version"])
        print("calibration_version: %s" % info["calibration_version"])
        print("complete: %s" % ("true" if info["complete"] else "false"))
        if info["missing_fields"]:
            print("missing_fields: %s" % ", ".join(info["missing_fields"]))
    return 0 if info["complete"] else 0


if __name__ == "__main__":
    raise SystemExit(main())
