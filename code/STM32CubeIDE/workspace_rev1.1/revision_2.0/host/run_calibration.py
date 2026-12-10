"""
  ******************************************************************************
  * @file    run_calibration.py
  * @brief   Launch calibrate_grid.py from calibrate.ini.
  *
  * Typing a dozen flags for every calibration run invites drift between runs,
  * so run_calibration.bat calls this with --ini and the settings live in one
  * reviewed file.  Values map straight onto calibrate_grid.py's flags:
  *
  *   blank value            -> the flag is omitted, so the tool's default wins
  *   paths                  -> resolved against the INI's own folder
  *   yes/no/true/false/1/0  -> boolean flags
  *   fit_exclude            -> comma or semicolon separated, one flag each
  *   fit_geometry = yes     -> bare --fit-geometry (angle-only fit)
  *   fit_geometry = free    -> --fit-geometry free
  *
  * Unknown sections or keys are rejected instead of ignored: a typo in an
  * INI otherwise looks like the option silently not working.
  *
  * Extra command-line arguments are appended after the INI-derived ones, so a
  * one-off override still works:
  *
  *   run_calibration.bat --hits 10
  *
  * --print-command shows the resolved command line and runs nothing.  --dry-run
  * is forwarded to calibrate_grid.py, which validates the arguments and prints
  * the plan before any device write.
  ******************************************************************************
  """

from __future__ import annotations

import argparse
import configparser
import shlex
import sys
from pathlib import Path

import calibrate_grid

DEFAULT_INI = Path(__file__).resolve().parent.parent / "calibrate.ini"

SECTIONS = ("device", "files", "fit", "detector", "apply")

# key -> flag, value passed through as-is
SCALAR_KEYS = {
    ("device", "port"): "--port",
    ("device", "hits"): "--hits",
    ("device", "timeout"): "--timeout",
    ("files", "calib"): "--calib",
    ("files", "header"): "--header",
    ("files", "grid"): "--grid",
    ("files", "save_session"): "--save-session",
    ("files", "load_session"): "--load-session",
    ("files", "halfwave"): "--halfwave",
    ("fit", "speed"): "--speed",
    ("fit", "centre_hits"): "--centre-hits",
    ("fit", "map_hits"): "--map-hits",
}

# key -> flag, emitted only when the value is true
FLAG_KEYS = {
    ("fit", "no_fit"): "--no-fit",
    ("fit", "exclude_clipped"): "--exclude-clipped",
    ("fit", "centre_gain"): "--centre-gain",
    ("fit", "centre_offsets"): "--centre-offsets",
    ("detector", "enabled"): "--with-detector",
    # [apply] files rewrites calib.json + hit_geom.h after a live apply; the
    # legacy `apply` key is an alias for it.  live pushes to the running board.
    ("apply", "apply"): "--apply",
    ("apply", "files"): "--apply",
    ("apply", "live"): "--apply-live",
    ("apply", "confirm"): "--confirm",
}

PATH_KEYS = {
    ("files", "calib"),
    ("files", "header"),
    ("files", "grid"),
    ("files", "save_session"),
    ("files", "load_session"),
    ("files", "halfwave"),
}

LIST_KEY = ("fit", "fit_exclude")
GEOMETRY_KEY = ("fit", "fit_geometry")

TRUE_WORDS = frozenset({"1", "yes", "true", "on"})
FALSE_WORDS = frozenset({"0", "no", "false", "off", ""})


def read_ini(path: Path) -> configparser.ConfigParser:
    """Parse the calibration INI, keeping ';' comments only."""
    if not path.exists():
        raise FileNotFoundError(f"{path} not found")

    parser = configparser.ConfigParser(interpolation=None,
                                       inline_comment_prefixes=(";",))
    parser.optionxform = str.lower
    with path.open(encoding="utf-8") as handle:
        parser.read_file(handle)
    return parser


def _boolean(value: str, section: str, key: str) -> bool:
    word = value.strip().lower()
    if word in TRUE_WORDS:
        return True
    if word in FALSE_WORDS:
        return False
    raise ValueError(
        f"[{section}] {key}: expected yes/no/true/false/1/0, got {value!r}"
    )


def _known_keys() -> set[tuple[str, str]]:
    return set(SCALAR_KEYS) | set(FLAG_KEYS) | {LIST_KEY, GEOMETRY_KEY}


def build_argv(settings: configparser.ConfigParser, base_dir: Path) -> list[str]:
    """Translate parsed INI settings into calibrate_grid.py arguments."""
    known = _known_keys()
    argv: list[str] = []

    # `[apply] files` supersedes the legacy `[apply] apply` alias when both are
    # present; detect it up front so ordering inside the section does not matter.
    files_present = any(
        section.strip().lower() == "apply"
        and "files" in {opt.strip().lower() for opt in settings.options(section)}
        for section in settings.sections()
    )
    emitted_flags: set[str] = set()

    for section in settings.sections():
        name = section.strip().lower()
        if name not in SECTIONS:
            raise ValueError(
                f"unknown section [{section}] (expected one of "
                f"{', '.join(SECTIONS)})"
            )

        for raw_key, raw_value in settings.items(section):
            key = (name, raw_key.strip().lower())
            value = raw_value.strip()

            if key in FLAG_KEYS:
                if key == ("apply", "apply") and files_present:
                    continue                      # `files` wins over the alias
                if _boolean(value, name, key[1]):
                    flag = FLAG_KEYS[key]
                    if flag not in emitted_flags:  # emits --apply at most once
                        argv.append(flag)
                        emitted_flags.add(flag)
                continue

            if key not in known:
                valid = ", ".join(sorted(k for s, k in known if s == name))
                raise ValueError(
                    f"unknown key [{section}] {raw_key} "
                    f"(valid: {valid or 'none'})"
                )

            if key == LIST_KEY:
                names = [part.strip() for part in value.replace(";", ",").split(",")]
                for entry in names:
                    if entry:
                        argv.extend(["--fit-exclude", entry])
                continue

            if key == GEOMETRY_KEY:
                word = value.lower()
                if word in FALSE_WORDS:
                    continue
                if word in TRUE_WORDS:
                    argv.append("--fit-geometry")     # const "angles"
                elif word in ("angles", "free"):
                    argv.extend(["--fit-geometry", word])
                else:
                    raise ValueError(
                        f"[{section}] {raw_key}: expected blank, yes, angles "
                        f"or free, got {value!r}"
                    )
                continue

            if not value:
                continue                              # tool default wins
            if key == ("files", "grid") and value.lower() == "sensor":
                # Strike the sensors themselves; no grid marks on the head.
                argv.append("--sensor-points")
                continue
            if key in PATH_KEYS:
                value = str((base_dir / value).resolve()) if not Path(value).is_absolute() \
                    else value
            argv.extend([SCALAR_KEYS[key], value])

    return argv


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Run host/calibrate_grid.py from calibrate.ini"
    )
    parser.add_argument("--ini", metavar="FILE", default=str(DEFAULT_INI),
                        help=f"settings file (default {DEFAULT_INI.name})")
    parser.add_argument("--print-command", action="store_true",
                        help="print the resolved command line and exit")
    parser.add_argument("--dry-run", action="store_true",
                        help="forward --dry-run to calibrate_grid.py, which "
                             "validates the arguments and prints the plan")
    return parser


def main(argv: list[str] | None = None) -> int:
    known, extra = build_parser().parse_known_args(argv)
    ini = Path(known.ini)
    if not ini.is_absolute():
        ini = (Path.cwd() / ini).resolve()

    try:
        settings = read_ini(ini)
        args = build_argv(settings, ini.parent)
    except (FileNotFoundError, ValueError) as exc:
        print(f"calibrate.ini: {exc}", file=sys.stderr)
        return 2

    args.extend(token for token in extra if token != "--")

    # A command-line --yes turns the prompt off, so drop the INI's --confirm:
    # calibrate_grid.py treats --yes and --confirm as mutually exclusive.
    if "--yes" in extra and "--confirm" not in extra:
        args = [item for item in args if item != "--confirm"]

    command = " ".join(shlex.quote(part)
                       for part in ["calibrate_grid.py", *args])
    print(f"settings  {ini}")
    print(f"command   {command}")
    print()

    if known.print_command:
        return 0

    if known.dry_run:
        args.append("--dry-run")

    return calibrate_grid.main(args)


if __name__ == "__main__":
    raise SystemExit(main())
