"""Read-only commissioning evidence. Candidate inspection never grants approval."""
import argparse
import csv
from datetime import date, datetime, timedelta, timezone
import hashlib
import io
import json
import math
from pathlib import Path
import re
import stat

from .energy_runtime import battery_trace


TEMPLATE = Path(__file__).with_name("energy_evidence_template.json")
HEADER = ("t,voltage,current,soc,power_supply_status,power_supply_health,present,"
          "serial_number,docked,charger_serial,charger_voltage,charger_current")
MAX_ROWS = 100_000


def _require(condition, reason):
    if not condition:
        raise ValueError(reason)


def _identifier(s):
    return (type(s) is str and 1 <= len(s) <= 256 and s.isprintable() and s == s.strip()
            and s.casefold() not in {"unknown", "n/a", "tbd", "null", "none", "unset", "?"})


def _digest(s):
    return type(s) is str and re.fullmatch("[0-9a-f]{64}", s) is not None


def _file(folder, name, limit, sha=None):
    path = folder / name
    info = path.lstat()
    _require(stat.S_ISREG(info.st_mode) and 0 < info.st_size <= limit
             and not getattr(info, "st_file_attributes", 0) & stat.FILE_ATTRIBUTE_REPARSE_POINT,
             "Missing, redirected or oversized " + name)
    with path.open("rb") as stream:
        raw = stream.read(limit + 1)
    _require(len(raw) == info.st_size, "Changing file " + name)
    if sha is not None:
        _require(_digest(sha) and hashlib.sha256(raw).hexdigest() == sha, "Digest mismatch " + name)
    return raw


def _unique(pairs):
    obj = dict(pairs)
    _require(len(obj) == len(pairs), "Duplicate manifest keys")
    return obj


def _timestamp(s):
    _require(_identifier(s) and re.fullmatch(r"\d{4}-\d\d-\d\dT\d\d:\d\d:\d\d(?:\.\d{1,6})?Z", s),
             "UTC timestamp required")
    return datetime.fromisoformat(s)


def _cycle(folder, m, charging):
    name = "charge.csv" if charging else "loaded.csv"
    raw = _file(folder, name, 12_000_000, m["sha256"][name])
    eq = m["equipment"]
    reader = csv.reader(io.StringIO(raw.decode("utf8")), strict=True)
    _require(next(reader, None) == HEADER.split(","), "Incorrect CSV fields " + name)
    samples = []
    ah = duty_wh = 0.
    duty_end = False
    for row in reader:
        _require(len(samples) < MAX_ROWS and len(row) == 12, "Oversized or incomplete CSV " + name)
        t, v, a, soc, cv, ca = [float(row[i]) for i in (0, 1, 2, 3, 10, 11)]
        _require(all(map(math.isfinite, (t, v, a, soc, cv, ca))) and m["min_v"] <= v <= m["max_v"]
                 and m["cutoff_soc"] <= soc <= 1 and row[5:8] == ["1", "1", eq["pack_serial"]],
                 "Invalid pack, health or operating envelope " + name)
        if charging:
            _require(row[8:10] == ["1", eq["charger_serial"]] and 0 <= a <= m["max_charge_a"]
                     and ((row[4] == "1" and a > 0 and cv > 0 and ca > 0)
                          or (row[4] == "4" and soc == 1 and cv >= 0 and ca >= 0)),
                     "Missing dock, charger or charging signal")
        else:
            _require(row[8:10] == ["0", ""] and cv == ca == 0 and row[4] == "2"
                     and -m["max_load_a"] <= a < 0, "Expected undocked discharge")
        if samples:
            prev = samples[-1]
            dt = t - prev["t"]
            _require(0 < dt <= m["max_gap_s"] + 1e-9 and prev["power_supply_status"] != 4
                     and (soc >= prev["soc"] if charging else soc <= prev["soc"]),
                     "Gap, nonmonotone SOC or extra full record")
            ah += abs(a + prev["current"]) * dt / 7200
            if not charging and t <= m["duty_duration_s"]:
                duty_wh -= (v * a + prev["voltage"] * prev["current"]) * dt / 7200
                duty_end = t == m["duty_duration_s"]
        else:
            _require(t == 0 and soc == (m["cutoff_soc"] if charging else 1),
                     "Incomplete start of cycle")
        samples.append(dict(t=t, voltage=v, current=a, soc=soc, power_supply_status=int(row[4]),
                            power_supply_health=1, present=True, serial_number=row[7]))
    _require(len(samples) >= 2, "Missing cycle")
    result = battery_trace(samples, now_s=samples[-1]["t"], max_gap_s=m["max_gap_s"] + 1e-9)
    if charging:
        _require(result["full_confirmed"] and result["observed_charge_to_full_s"] == samples[-1]["t"],
                 "No confirmed charge to full")
    else:
        _require(samples[-1]["soc"] == m["cutoff_soc"] and duty_end,
                 "Missing end of duty or operating cutoff")
        result["duty_wh"] = duty_wh
    ref = m["meter_charge_ah" if charging else "meter_load_ah"]
    _require(abs(ah - ref) <= m["tolerance_ah"] and ref - m["tolerance_ah"] >= m["minimum_cycle_ah"]
             and all(math.isfinite(x) for x in
             (ah, duty_wh, result["terminal_output_wh"], result["terminal_input_wh"])),
             "Terminal integral disagrees with calibrated meter")
    return dict(result, sample_count=len(samples), integrated_ah=ah)


def _parse(folder, *, pin=None, fixture=False):
    """Fixture mode is for unit tests only. Never called from the production gate."""
    _require(folder.is_dir() and folder.absolute() == folder.resolve(), "Redirected evidence folder")
    raw = _file(folder, "manifest.json", 16384)
    digest = hashlib.sha256(raw).hexdigest()
    m = json.loads(raw, object_pairs_hook=_unique)
    template = json.loads(TEMPLATE.read_bytes())
    _require(type(m) is dict and m.keys() == template.keys()
             and m["kind"] == ("fixture" if fixture else "measured"), "Invalid evidence kind or schema")
    for k in ("schema", "mobile_profile", "sku", "camera_article", "nominal_v", "nominal_ah"):
        _require(type(m[k]) is type(template[k]) and m[k] == template[k], "Wrong profile " + k)
    eq = m["equipment"]
    _require(type(eq) is dict and eq.keys() == template["equipment"].keys()
             and all(map(_identifier, eq.values())), "Missing equipment provenance")
    _require(type(m["sha256"]) is dict and m["sha256"].keys() == template["sha256"].keys()
             and all(map(_digest, m["sha256"].values())) and _digest(m["duty_trace_sha256"]),
             "Missing file identities")
    for k in ("organization", "operator", "report_id", "calibration_id", "load_configuration"):
        _require(_identifier(m[k]), "Invalid provenance " + k)
    for k in ("ambient_c", "cutoff_soc", "max_gap_s", "min_v", "max_v", "max_charge_a", "max_load_a",
              "meter_charge_ah", "meter_load_ah", "tolerance_ah", "minimum_cycle_ah", "duty_duration_s"):
        _require(type(m[k]) in (int, float) and math.isfinite(m[k])
                 and (k == "ambient_c" or m[k] > 0 or k == "cutoff_soc" and m[k] == 0),
                 "Invalid measurement " + k)
    _require(m["min_v"] < 48 < m["max_v"] and m["cutoff_soc"] < 1 and m["max_gap_s"] <= 5
             and m["tolerance_ah"] < min(m["meter_charge_ah"], m["meter_load_ah"]),
             "Invalid operating or metering limits")
    charge_start, load_start = map(_timestamp, (m["charge_start_utc"], m["loaded_start_utc"]))
    if pin is not None:
        _require(not fixture and type(pin) is dict
                 and set(pin) == {"manifest_sha256", "equipment", "reviewed_by", "reviewed_on"}
                 and digest == pin["manifest_sha256"] and eq == pin["equipment"]
                 and _identifier(pin["reviewed_by"]) and pin["reviewed_by"].casefold() != m["operator"].casefold(),
                 "Missing independent review, changed manifest or wrong equipment")
    report = _file(folder, "report.pdf", 16_000_000, m["sha256"]["report.pdf"])
    _require(report.startswith(b"%PDF-") and report.rstrip().endswith(b"%%EOF"), "Missing report")
    charge = _cycle(folder, m, True)
    loaded = _cycle(folder, m, False)
    end = load_start + timedelta(seconds=loaded["duration_s"])
    now = datetime.now(timezone.utc)
    _require(date.fromisoformat(m["calibrated_on"]) <= charge_start.date()
             and charge_start + timedelta(seconds=charge["duration_s"]) <= load_start
             and end <= now and end.date() <= date.fromisoformat(m["calibration_expires"]),
             "Overlapping, future or uncalibrated observations")
    if pin is not None:
        _require(end.date() <= date.fromisoformat(pin["reviewed_on"]) <= now.date(), "Invalid review date")
    return dict(manifest_sha256=digest, equipment=eq, report_id=m["report_id"], cutoff_soc=m["cutoff_soc"],
                load_configuration=m["load_configuration"], ambient_c=m["ambient_c"], charge=charge,
                loaded=loaded, duty_trace_sha256=m["duty_trace_sha256"], duty_duration_s=m["duty_duration_s"])


def inspect(folder):
    try:
        return _parse(Path(folder))
    except (csv.Error, RecursionError, RuntimeError, OverflowError, TypeError) as exc:
        raise ValueError("Malformed evidence") from exc


def load_reviewed(cfg, root):
    pin = cfg["reviewed_bundle"]
    if pin is None:
        return None
    try:
        _require(type(pin) is dict and _digest(pin.get("manifest_sha256")), "Invalid review pin")
        _require(cfg["mobile_profile"] == "rbkairos-safety-d435f"
                 and (cfg["rover"]["nominal_v"], cfg["rover"]["nominal_ah"]) == (48, 58),
                 "Incompatible Safety pack")
        folder = Path(root) / "research/industrial/energy-evidence" / pin["manifest_sha256"]
        return _parse(folder, pin=pin)
    except (OSError, ValueError, KeyError, TypeError, csv.Error, RecursionError, RuntimeError, OverflowError) as exc:
        raise ValueError("Invalid reviewed energy evidence: " + str(exc)) from exc


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    try:
        print(json.dumps(dict(status="CANDIDATE_ONLY", evidence=inspect(args.folder)), allow_nan=False))
    except (OSError, ValueError) as exc:
        parser.exit(1, json.dumps(dict(status="REJECTED", reason=str(exc))) + "\n")


if __name__ == "__main__":
    main()
