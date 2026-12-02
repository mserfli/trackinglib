#!/usr/bin/env python3
"""Run trackinglib's clang-tidy checks or replay a failed CI configuration."""

import argparse
from concurrent.futures import ThreadPoolExecutor
import json
import os
from pathlib import Path
import re
import shlex
import subprocess
import sys
from tempfile import TemporaryDirectory


ROOT = Path(__file__).resolve().parents[1]
TOOLS = ("clang-tidy-18", "clang++-18", "cmake")
REPORT_VERSION = 1
DIAGNOSTIC = re.compile(
    r"^(.+?):(\d+):(\d+): (warning|error|fatal error): (.*?)(?: \[([^\]]+)\])?$",
    re.MULTILINE,
)


def run(command, cwd=ROOT):
    return subprocess.run(
        command, cwd=cwd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
        text=True, errors="replace", check=False,
    )


def write_json(path, value):
    path.write_text(json.dumps(value, indent=2) + "\n", encoding="utf-8")


def location(path, build):
    for scope, directory in (("build", build), ("source", ROOT)):
        if path.is_relative_to(directory):
            return {"scope": scope, "path": path.relative_to(directory).as_posix()}
    return {"scope": "external", "path": str(path)}


def project_entries(build):
    entries = json.loads((build / "compile_commands.json").read_text(encoding="utf-8"))
    for entry in entries:
        directory = Path(entry["directory"])
        source = (directory / entry["file"]).resolve()
        if not any(source.is_relative_to(path) for path in (
            build / "header_tests", ROOT / "tests", ROOT / "examples",
        )):
            continue

        # CMake's output path identifies the target even when two targets use the same source.
        if "output" in entry:
            output = (build / entry["output"]).resolve()
        else:
            arguments = entry.get("arguments") or shlex.split(entry["command"])
            output = (directory / arguments[arguments.index("-o") + 1]).resolve()
        identity = {**location(source, build), "output": output.relative_to(build).as_posix()}
        yield identity, entry


def entry_key(identity):
    return identity["scope"], identity["path"], identity["output"]


def select_entries(build, files, replay):
    entries = list(project_entries(build))
    if replay is not None:
        wanted = {entry_key(failure["entry"]) for failure in replay["failures"]}
        selected = [(identity, entry) for identity, entry in entries if entry_key(identity) in wanted]
        missing = wanted - {entry_key(identity) for identity, _ in selected}
        if missing:
            labels = ", ".join(f"{path} ({output})" for _, path, output in sorted(missing))
            raise ValueError(f"CI compilation entries are missing from the local database: {labels}")
        return selected

    if files:
        wanted = set(files)
        selected = [(identity, entry) for identity, entry in entries
                    if identity["scope"] == "source" and identity["path"] in wanted]
        missing = wanted - {identity["path"] for identity, _ in selected}
        if missing:
            raise ValueError(f"No project compilation entry for: {', '.join(sorted(missing))}")
        return selected
    return entries


def analyze(index, entry, scratch, build):
    directory = Path(entry["directory"])
    database = scratch / str(index)
    database.mkdir()
    # A one-entry database preserves the flags for the exact target being analyzed.
    write_json(database / "compile_commands.json", [entry])
    result = run([
        TOOLS[0], str((directory / entry["file"]).resolve()), f"-p={database}",
        f"--config-file={ROOT / '.clang-tidy'}",
        f"--header-filter=^{re.escape(str(ROOT))}/include/trackingLib/",
        "--use-color=false", "--quiet",
    ], cwd=directory)
    diagnostics = []
    for file, line, column, severity, message, check in DIAGNOSTIC.findall(result.stdout):
        diagnostics.append({
            **location((directory / file).resolve(), build),
            "line": int(line), "column": int(column), "severity": severity,
            "check": check.split(",", 1)[0] or None, "message": message,
        })
    return result.returncode, result.stdout, diagnostics


def collect(args, report, log, replay):
    for tool in TOOLS:
        version = run([tool, "--version"])
        if version.returncode:
            log.write(version.stdout)
            raise ValueError(f"Could not determine the version of {tool}")
        report["tools"][tool] = version.stdout.splitlines()[0]

    revision = run(["git", "rev-parse", "HEAD"])
    if revision.returncode:
        log.write(revision.stdout)
        raise ValueError("Could not identify the repository revision")
    report["analyzed_sha"] = revision.stdout.strip()

    print(f"Configuring clang-tidy for C++{args.standard} {args.build_type}", flush=True)
    configured = run([
        "cmake", "-S", str(ROOT), "-B", str(args.build_dir), "-G", "Unix Makefiles",
        f"-DCMAKE_CXX_COMPILER={TOOLS[1]}", f"-DCMAKE_CXX_STANDARD={args.standard}",
        f"-DCMAKE_BUILD_TYPE={args.build_type}", "-DCMAKE_EXPORT_COMPILE_COMMANDS=ON",
        "-DBUILD_HEADER_TESTS=ON", "-DBUILD_EXAMPLES=ON",
    ])
    log.write(f"=== CMake configure ===\n{configured.stdout}\n")
    if configured.returncode:
        print(configured.stdout, file=sys.stderr, end="")
        raise ValueError("CMake configuration failed")

    entries = select_entries(args.build_dir, args.file, replay)
    if not entries:
        raise ValueError("No project compilation entries selected")

    print(f"Analyzing {len(entries)} compilation entries", flush=True)
    with TemporaryDirectory(prefix="trackinglib-clang-tidy-") as temp:
        with ThreadPoolExecutor(max_workers=args.jobs) as pool:
            tasks = [(identity, pool.submit(analyze, index, entry, Path(temp), args.build_dir))
                     for index, (identity, entry) in enumerate(entries)]
            for identity, task in tasks:
                label = f"{identity['path']} ({identity['output']})"
                status, output, diagnostics = task.result()
                log.write(f"=== {label} | exit {status} ===\n{output}\n")
                report["analyzed_entries"] += 1
                if status or diagnostics:
                    print(f"=== {label} | exit {status} ===\n{output}", end="\n", flush=True)
                    report["failures"].append({
                        "entry": identity, "exit_code": status, "diagnostics": diagnostics,
                    })


def read_replay(path):
    replay = json.loads(path.read_text(encoding="utf-8"))
    if replay["schema_version"] != REPORT_VERSION:
        raise ValueError("Unsupported clang-tidy report version")
    configuration = replay["configuration"]
    if configuration["standard"] not in (17, 20) or configuration["build_type"] not in ("Debug", "Release"):
        raise ValueError("Report does not specify a supported analysis configuration")
    if not replay["failures"]:
        raise ValueError("Report has no failed compilation entries to replay. See its analysis.log.")
    return replay


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="mode", required=True)
    scan = commands.add_parser("scan", help="analyze one configuration")
    scan.add_argument("--standard", type=int, choices=(17, 20), required=True)
    scan.add_argument("--build-type", choices=("Debug", "Release"), required=True)
    scan.add_argument("--file", action="append", help="restrict analysis to a repository-relative .cpp file")
    replay_parser = commands.add_parser("replay", help="rerun failed entries from a downloaded report")
    replay_parser.add_argument("report", type=Path, help="path to the downloaded report.json")
    for command in (scan, replay_parser):
        command.add_argument("--build-dir", type=Path, help="override the CMake build directory")
        command.add_argument("--report-dir", type=Path, help="write report.json and analysis.log here")
        command.add_argument("--jobs", type=int, default=min(4, os.cpu_count() or 1), help="parallel analyses")
    args = parser.parse_args()
    if args.jobs < 1:
        parser.error("--jobs must be positive")

    replay = None
    if args.mode == "replay":
        try:
            replay = read_replay(args.report)
        except (OSError, ValueError, KeyError, TypeError) as error:
            parser.error(f"Cannot replay {args.report}: {error}")
        args.standard = replay["configuration"]["standard"]
        args.build_type = replay["configuration"]["build_type"]
        args.file = None
    args.build_dir = (args.build_dir or ROOT / "build" / "clang-tidy" /
                      f"{args.standard}-{args.build_type}").resolve()
    report_dir = (args.report_dir or args.build_dir / args.mode).resolve()
    if replay is not None and args.report.resolve() == report_dir / "report.json":
        parser.error("Choose a separate output directory to preserve the input report")
    report_dir.mkdir(parents=True, exist_ok=True)

    report = {
        "schema_version": REPORT_VERSION,
        "configuration": {"standard": args.standard, "build_type": args.build_type},
        "tools": {},
        "analyzed_sha": None,
        "pr_head_sha": os.getenv("PR_HEAD_SHA") or None,
        "pr_number": os.getenv("PR_NUMBER") or None,
        "run_id": os.getenv("GITHUB_RUN_ID"),
        "run_attempt": os.getenv("GITHUB_RUN_ATTEMPT"),
        "analyzed_entries": 0,
        "failures": [],
        "error": None,
    }
    with (report_dir / "analysis.log").open("w", encoding="utf-8") as log:
        try:
            collect(args, report, log, replay)
        except (OSError, ValueError, KeyError, TypeError) as error:
            report["error"] = str(error)
            log.write(f"clang-tidy: {error}\n")
            print(f"clang-tidy: {error}", file=sys.stderr)
    write_json(report_dir / "report.json", report)
    print(f"Analyzed {report['analyzed_entries']} compilation entries, "
          f"{len(report['failures'])} failed. Report: {report_dir / 'report.json'}")
    return int(bool(report["failures"] or report["error"]))


if __name__ == "__main__":
    sys.exit(main())
