#!/usr/bin/env python3
"""Compare ARM ELF section/symbol sizes and check for forbidden helper symbols.

Zero-dependency Python 3 helper for Cortex-M4 (keel, float-out-boy) and
Cortex-M0 (thumbv6m) flash-budget checks.

Examples:
  tools/elf-size-diff.py base.elf head.elf
  tools/elf-size-diff.py base.elf head.elf --top 10 --check-no-float-div
  tools/elf-size-diff.py base.elf head.elf --json
  tools/elf-size-diff.py probe.elf --check-no-float-div
"""

from __future__ import annotations

import argparse
import collections
import json
import statistics
import subprocess
import sys
from pathlib import Path
from typing import Any

CANONICAL_SECTIONS = (".text", ".rodata", ".data", ".bss")
FORBIDDEN_NO_FLOAT_DIV = (
    "__aeabi_f",
    "__aeabi_d",
    "__aeabi_uidiv",
    "__aeabi_idiv",
    "__aeabi_ldiv",
    "__aeabi_uldiv",
    "u32_div_rem",
)


def run_tool(tool: str, args: list[str], elf: str) -> str:
    cmd = [tool, *args, elf]
    try:
        proc = subprocess.run(
            cmd,
            check=True,
            capture_output=True,
            text=True,
        )
    except FileNotFoundError as exc:
        raise SystemExit(f"error: tool not found: {tool} ({exc})") from exc
    except subprocess.CalledProcessError as exc:
        detail = (exc.stderr or exc.stdout or "").strip()
        raise SystemExit(f"error: {' '.join(cmd)} failed ({exc.returncode}): {detail}") from exc
    return proc.stdout


def parse_size_a(output: str) -> tuple[dict[str, int], int]:
    sections: dict[str, int] = {}
    total: int | None = None
    for raw in output.splitlines():
        line = raw.strip()
        if not line or line.endswith(":") or line.startswith("section"):
            continue
        parts = line.split()
        if len(parts) < 2:
            continue
        name = parts[0]
        try:
            size = int(parts[1])
        except ValueError:
            continue
        if name == "Total":
            total = size
        else:
            sections[name] = sections.get(name, 0) + size
    if total is None:
        total = sum(sections.values())
    return sections, total


def parse_nm_sized(output: str) -> tuple[dict[str, int], dict[str, str], dict[str, int]]:
    """Parse `arm-none-eabi-nm -CS --size-sort` output."""
    sizes: dict[str, int] = {}
    types: dict[str, str] = {}
    counts: dict[str, int] = {}
    for raw in output.splitlines():
        parts = raw.split(None, 3)
        if len(parts) != 4:
            continue
        _addr, size_hex, sym_type, name = parts
        try:
            size = int(size_hex, 16)
        except ValueError:
            continue
        sizes[name] = sizes.get(name, 0) + size
        counts[name] = counts.get(name, 0) + 1
        # Keep the first type observed, preferring text ('t'/'T') if mixed.
        prev = types.get(name)
        if prev is None or (prev.lower() != "t" and sym_type.lower() == "t"):
            types[name] = sym_type
    return sizes, types, counts


def parse_nm_all(output: str) -> list[tuple[str, str]]:
    """Parse `arm-none-eabi-nm -C` output as `(sym_type, name)` pairs."""
    symbols: list[tuple[str, str]] = []
    for raw in output.splitlines():
        stripped = raw.strip()
        if not stripped:
            continue
        parts = stripped.split(None, 2)
        if len(parts) == 2:
            # Undefined symbol: "U symbol_name"
            sym_type, name = parts
        elif len(parts) == 3:
            _addr, sym_type, name = parts
        else:
            continue
        symbols.append((sym_type, name))
    return symbols


def matches_forbidden(name: str, prefix: str) -> bool:
    if name.startswith(prefix):
        return True
    # Match Rust module-qualified or trait-qualified helpers such as
    # `compiler_builtins::int::udiv::u32_div_rem` or `<T>::u32_div_rem`.
    if f"::{prefix}" in name or f"<{prefix}" in name:
        return True
    return False


def find_forbidden_symbols(
    sized_sizes: dict[str, int],
    sized_types: dict[str, str],
    all_symbols: list[tuple[str, str]],
    prefixes: list[str],
) -> list[dict[str, Any]]:
    if not prefixes:
        return []
    seen: set[tuple[str, str]] = set()
    hits: list[dict[str, Any]] = []
    for sym_type, name in all_symbols:
        for prefix in prefixes:
            if matches_forbidden(name, prefix):
                key = (name, prefix)
                if key not in seen:
                    seen.add(key)
                    hits.append(
                        {
                            "name": name,
                            "type": sym_type,
                            "size": sized_sizes.get(name, 0),
                            "matched_prefix": prefix,
                        }
                    )
                break
    # Also ensure anything only present in sized output is checked.
    for name, size in sized_sizes.items():
        for prefix in prefixes:
            if matches_forbidden(name, prefix):
                key = (name, prefix)
                if key not in seen:
                    seen.add(key)
                    hits.append(
                        {
                            "name": name,
                            "type": sized_types.get(name, "?"),
                            "size": size,
                            "matched_prefix": prefix,
                        }
                    )
                break
    hits.sort(key=lambda item: (-int(item["size"]), str(item["name"])))
    return hits


def top_level_crate(symbol: str) -> str:
    cleaned = symbol.lstrip("<")
    if "::" in cleaned:
        return cleaned.split("::", 1)[0]
    return cleaned


def detect_uniform_shift(
    base_sizes: dict[str, int],
    base_types: dict[str, str],
    head_sizes: dict[str, int],
    head_types: dict[str, str],
) -> dict[str, Any]:
    """Detect a uniform small size shift across unrelated non-outlined text functions."""
    deltas: list[tuple[str, int]] = []
    for name in set(base_sizes) & set(head_sizes):
        if name.startswith("OUTLINED_FUNCTION_"):
            continue
        if base_types.get(name, "").lower() != "t" or head_types.get(name, "").lower() != "t":
            continue
        delta = head_sizes[name] - base_sizes[name]
        if delta != 0:
            deltas.append((name, delta))

    if not deltas:
        return {
            "detected": False,
            "changed_functions": 0,
            "mode_delta": None,
            "mode_count": 0,
            "mode_share": 0.0,
            "median_delta": 0.0,
            "crates": [],
            "samples": [],
            "reason": None,
        }

    counter = collections.Counter(d for _, d in deltas)
    mode_delta, mode_count = counter.most_common(1)[0]
    changed_count = len(deltas)
    mode_share = mode_count / changed_count
    median_delta = float(statistics.median(d for _, d in deltas))
    pos_count = sum(1 for _, d in deltas if d > 0)
    neg_count = sum(1 for _, d in deltas if d < 0)
    same_sign_share = abs(pos_count - neg_count) / changed_count

    shifted_names = sorted(name for name, d in deltas if d == mode_delta)
    crates = sorted({top_level_crate(name) for name in shifted_names})

    reason: str | None = None
    if mode_count >= 5 and mode_share >= 0.25:
        reason = (
            f"{mode_count}/{changed_count} ({mode_share * 100:.1f}%) changed text functions "
            f"shifted by {mode_delta:+d} B across {len(crates)} module(s)"
        )
    elif changed_count >= 8 and same_sign_share >= 0.65 and 0 < abs(median_delta) <= 8:
        direction = "grew" if pos_count > neg_count else "shrank"
        reason = (
            f"{max(pos_count, neg_count)}/{changed_count} changed text functions {direction} "
            f"(median {median_delta:+.1f} B, mode {mode_delta:+d} B x{mode_count})"
        )

    return {
        "detected": reason is not None,
        "changed_functions": changed_count,
        "positive_count": pos_count,
        "negative_count": neg_count,
        "mode_delta": mode_delta,
        "mode_count": mode_count,
        "mode_share": round(mode_share, 4),
        "median_delta": median_delta,
        "crates": crates,
        "samples": shifted_names[:5],
        "top_deltas": [{"delta": d, "count": c} for d, c in counter.most_common(5)],
        "reason": reason,
    }


def fmt_delta(delta: int) -> str:
    return f"{delta:+d}" if delta != 0 else "0"


def build_single_report(
    elf: str,
    size_tool: str,
    nm_tool: str,
    top: int,
    prefixes: list[str],
) -> dict[str, Any]:
    sections, total = parse_size_a(run_tool(size_tool, ["-A"], elf))
    sized_out = run_tool(nm_tool, ["-CS", "--size-sort"], elf)
    sizes, types, counts = parse_nm_sized(sized_out)
    all_symbols = parse_nm_all(run_tool(nm_tool, ["-C"], elf)) if prefixes else []
    forbidden = find_forbidden_symbols(sizes, types, all_symbols, prefixes)

    ordered_names = list(CANONICAL_SECTIONS)
    for name in sorted(sections):
        if name not in ordered_names and sections[name] != 0:
            ordered_names.append(name)

    section_rows = [
        {"name": name, "size": sections.get(name, 0)} for name in ordered_names
    ]
    top_syms = sorted(
        (
            {
                "name": name,
                "size": size,
                "type": types.get(name, "?"),
                "count": counts.get(name, 1),
            }
            for name, size in sizes.items()
        ),
        key=lambda item: (-int(item["size"]), str(item["name"])),
    )[:top]

    return {
        "mode": "single",
        "head": elf,
        "sections": section_rows,
        "total": total,
        "symbol_count": len(sizes),
        "top_symbols": top_syms,
        "forbidden_prefixes": prefixes,
        "forbidden_symbols": forbidden,
        "ok": len(forbidden) == 0,
    }


def build_diff_report(
    base: str,
    head: str,
    size_tool: str,
    nm_tool: str,
    top: int,
    prefixes: list[str],
) -> dict[str, Any]:
    base_sections, base_total = parse_size_a(run_tool(size_tool, ["-A"], base))
    head_sections, head_total = parse_size_a(run_tool(size_tool, ["-A"], head))
    base_sizes, base_types, base_counts = parse_nm_sized(
        run_tool(nm_tool, ["-CS", "--size-sort"], base)
    )
    head_sizes, head_types, head_counts = parse_nm_sized(
        run_tool(nm_tool, ["-CS", "--size-sort"], head)
    )
    all_head_symbols = parse_nm_all(run_tool(nm_tool, ["-C"], head)) if prefixes else []
    forbidden = find_forbidden_symbols(head_sizes, head_types, all_head_symbols, prefixes)

    ordered_names = list(CANONICAL_SECTIONS)
    for name in sorted(set(base_sections) | set(head_sections)):
        if name not in ordered_names and base_sections.get(name, 0) != head_sections.get(name, 0):
            ordered_names.append(name)

    section_rows = []
    for name in ordered_names:
        b = base_sections.get(name, 0)
        h = head_sections.get(name, 0)
        section_rows.append({"name": name, "base": b, "head": h, "delta": h - b})

    added: list[dict[str, Any]] = []
    removed: list[dict[str, Any]] = []
    grown: list[dict[str, Any]] = []
    shrunk: list[dict[str, Any]] = []
    unchanged = 0

    for name in set(base_sizes) | set(head_sizes):
        b = base_sizes.get(name, 0)
        h = head_sizes.get(name, 0)
        delta = h - b
        if delta == 0:
            unchanged += 1
            continue
        entry = {
            "name": name,
            "base": b,
            "head": h,
            "delta": delta,
            "type": head_types.get(name, base_types.get(name, "?")),
            "base_count": base_counts.get(name, 0),
            "head_count": head_counts.get(name, 0),
        }
        if b == 0:
            added.append(entry)
        elif h == 0:
            removed.append(entry)
        elif delta > 0:
            grown.append(entry)
        else:
            shrunk.append(entry)

    added.sort(key=lambda item: (-int(item["delta"]), str(item["name"])))
    removed.sort(key=lambda item: (int(item["delta"]), str(item["name"])))
    grown.sort(key=lambda item: (-int(item["delta"]), str(item["name"])))
    shrunk.sort(key=lambda item: (int(item["delta"]), str(item["name"])))

    uniform_shift = detect_uniform_shift(base_sizes, base_types, head_sizes, head_types)

    return {
        "mode": "diff",
        "base": base,
        "head": head,
        "sections": section_rows,
        "total": {
            "base": base_total,
            "head": head_total,
            "delta": head_total - base_total,
        },
        "symbols": {
            "counts": {
                "added": len(added),
                "removed": len(removed),
                "grown": len(grown),
                "shrunk": len(shrunk),
                "unchanged": unchanged,
            },
            "added": added[:top],
            "removed": removed[:top],
            "grown": grown[:top],
            "shrunk": shrunk[:top],
        },
        "uniform_shift": uniform_shift,
        "forbidden_prefixes": prefixes,
        "forbidden_symbols": forbidden,
        "ok": len(forbidden) == 0,
    }


def print_single_report(report: dict[str, Any]) -> None:
    print(f"ELF: {report['head']}")
    print("\nSections:")
    print(f"  {'section':<24} {'size':>10}")
    for row in report["sections"]:
        print(f"  {row['name']:<24} {row['size']:>10d}")
    print(f"  {'total':<24} {report['total']:>10d}")

    if report["top_symbols"]:
        print(f"\nTop {len(report['top_symbols'])} symbols (of {report['symbol_count']}):")
        for sym in report["top_symbols"]:
            count_note = f" (x{sym['count']})" if sym["count"] > 1 else ""
            print(f"  {sym['size']:>8d}  {sym['type']}  {sym['name']}{count_note}")

    print_forbidden(report["forbidden_prefixes"], report["forbidden_symbols"])


def print_diff_report(report: dict[str, Any]) -> None:
    print(f"Base: {report['base']}")
    print(f"Head: {report['head']}")

    print("\nSections:")
    print(f"  {'section':<24} {'base':>10} {'head':>10} {'delta':>10}")
    for row in report["sections"]:
        print(
            f"  {row['name']:<24} {row['base']:>10d} {row['head']:>10d} {fmt_delta(row['delta']):>10}"
        )
    tot = report["total"]
    print(
        f"  {'total':<24} {tot['base']:>10d} {tot['head']:>10d} {fmt_delta(tot['delta']):>10}"
    )

    counts = report["symbols"]["counts"]
    print(
        "\nSymbols: "
        f"added={counts['added']} removed={counts['removed']} "
        f"grown={counts['grown']} shrunk={counts['shrunk']} unchanged={counts['unchanged']}"
    )
    for key, label in (
        ("added", "Added"),
        ("removed", "Removed"),
        ("grown", "Grown"),
        ("shrunk", "Shrunk"),
    ):
        items = report["symbols"][key]
        if not items:
            continue
        print(f"\n{label} (top {len(items)} of {counts[key]}):")
        for sym in items:
            print(
                f"  {fmt_delta(sym['delta']):>8}  {sym['base']:>6d} -> {sym['head']:<6d}  "
                f"{sym['type']}  {sym['name']}"
            )

    shift = report["uniform_shift"]
    if shift["detected"]:
        print(f"\nWARNING: uniform shift detected — {shift['reason']}")
        if shift["top_deltas"]:
            dist = ", ".join(f"{d['delta']:+d}B x{d['count']}" for d in shift["top_deltas"])
            print(f"  top non-outlined text deltas: {dist}")
        if shift["samples"]:
            print(f"  sample shifted ({shift['mode_delta']:+d} B):")
            for name in shift["samples"]:
                print(f"    {name}")
        print("  hint: verify compiler flags, target-cpu, opt-level, panic/LTO, and codegen settings match.")

    print_forbidden(report["forbidden_prefixes"], report["forbidden_symbols"])


def print_forbidden(prefixes: list[str], hits: list[dict[str, Any]]) -> None:
    if not prefixes:
        return
    if not hits:
        print(f"\nForbidden symbols: OK (checked {len(prefixes)} prefix(es), 0 matches)")
        return
    print(f"\nForbidden symbols: FAIL ({len(hits)} match(es))")
    for hit in hits:
        print(
            f"  {hit['size']:>8d}  {hit['type']}  {hit['name']}  "
            f"[matched: {hit['matched_prefix']}]"
        )


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Compare ARM ELF section/symbol sizes, detect uniform codegen shifts, "
            "and check for forbidden soft-float or integer-division helper symbols."
        ),
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog=(
            "Default --check-no-float-div prefixes:\n  "
            + ", ".join(FORBIDDEN_NO_FLOAT_DIV)
        ),
    )
    parser.add_argument(
        "elves",
        metavar="ELF",
        nargs="+",
        help="BASE_ELF HEAD_ELF to diff, or a single ELF to inspect/check.",
    )
    parser.add_argument(
        "--top",
        type=int,
        default=15,
        help="Maximum symbols to display per category (default: 15).",
    )
    parser.add_argument(
        "--forbid-prefix",
        action="append",
        default=[],
        metavar="PREFIX",
        help="Forbid symbols matching PREFIX (repeatable). Exits nonzero if found.",
    )
    parser.add_argument(
        "--check-no-float-div",
        action="store_true",
        help="Forbid soft-float and integer-division helper symbols.",
    )
    parser.add_argument(
        "--json",
        action="store_true",
        help="Emit structured JSON output.",
    )
    parser.add_argument(
        "--size",
        default="arm-none-eabi-size",
        help="Path to arm-none-eabi-size binary (default: arm-none-eabi-size).",
    )
    parser.add_argument(
        "--nm",
        default="arm-none-eabi-nm",
        help="Path to arm-none-eabi-nm binary (default: arm-none-eabi-nm).",
    )
    args = parser.parse_args(argv)
    if len(args.elves) > 2:
        parser.error("expected 1 ELF (inspect) or 2 ELFs (BASE_ELF HEAD_ELF)")
    if args.top < 0:
        parser.error("--top must be >= 0")
    for elf in args.elves:
        if not Path(elf).is_file():
            parser.error(f"file not found: {elf}")
    return args


def main(argv: list[str] | None = None) -> int:
    args = parse_args(argv)
    prefixes = list(args.forbid_prefix)
    if args.check_no_float_div:
        for prefix in FORBIDDEN_NO_FLOAT_DIV:
            if prefix not in prefixes:
                prefixes.append(prefix)

    if len(args.elves) == 1:
        report = build_single_report(args.elves[0], args.size, args.nm, args.top, prefixes)
        if args.json:
            json.dump(report, sys.stdout, indent=2)
            sys.stdout.write("\n")
        else:
            print_single_report(report)
    else:
        report = build_diff_report(
            args.elves[0], args.elves[1], args.size, args.nm, args.top, prefixes
        )
        if args.json:
            json.dump(report, sys.stdout, indent=2)
            sys.stdout.write("\n")
        else:
            print_diff_report(report)

    return 0 if report["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
