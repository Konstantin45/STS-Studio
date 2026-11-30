"""Display evidence for physical qualification of an unchanged installed controller."""
import math
import zlib

from calibration.controller import GAIN_NAMES
from controller_evidence import assess
from controller_tracking import workload_issue


def project(receipt, metrics, center):
    """Use the same physical gates and recorded profile readbacks; never imply a commit."""
    if metrics.get("commissioning", {}).get("controller"):
        return None
    tuning = metrics.get("controller_tuning", {})
    pole = tuning.get("worst_discrete_pole")
    if (tuning.get("state") not in ("retained", "proposed")
            or type(pole) not in (int, float) or not math.isfinite(pole) or not 0 < pole < 1):
        return None
    try:
        base = bytes.fromhex(receipt["base"])
        generation = receipt["generation"]
        pairs = receipt["comparisons"]
        gains = dict(zip(GAIN_NAMES, base[2:5]))
        if (len(base) < 8 or not base[1] or type(generation) is not int
                or gains != tuning.get("baseline_gains")
                or tuning.get("candidate_gains") not in (None, gains)
                or set(pairs) != {"active", "candidate"}
                or any(len(pairs[key]) != 2 or assess(pairs[key])["state"] != "clear" for key in pairs)
                or workload_issue(pairs, center)):
            return None
        # These scopes perform exact live CRC/gain checks after ARM and verify
        # the original durable CRC, generation and released state on exit.
        profiles = metrics.get("measurement_profiles", {})
        capture_crc = None
        extended=any(endpoint.get('holding_required') for group in pairs.values() for pair in group for endpoint in pair.values())
        for name, leases in (("active", [1, 2] if extended else [1, 1]), ("candidate", [3] if extended else [2])):
            records = profiles.get("controller-" + name, [])
            if len(records) != len(leases):
                return None
            for record, count in zip(records, leases):
                if (record.get("restored") is not True or record.get("leases") != count
                        or record.get("generation") != generation
                        or record.get("base_crc32") != zlib.crc32(base)
                        or type(record.get("crc32")) is not int
                        or record.get("mode") != base[1]
                        or record.get("gains") != list(base[2:5])):
                    return None
                if capture_crc is None:
                    capture_crc = record["crc32"]
                if record["crc32"] != capture_crc:
                    return None
        from wizard_evidence import comparison_rows, tracking_plot
        from wizard_trials import standing
        chart = tracking_plot(pairs)
        if chart:
            chart["title"] = "Installed gains: repeated physical tracking"
            for curve in chart["series"]:
                curve["name"] = curve["name"].replace("Active", "Installed A").replace("Candidate", "Installed B")
        return dict(state="verified", generation=generation, gains=gains, pair_count=4,
                    reason="Installed gains passed four matched return pairs and profile readback.",
                    observations=comparison_rows(pairs), tracking_plot=chart,
                    trial_report=standing(receipt, center, installed_profile=capture_crc == zlib.crc32(base)))
    except (KeyError, TypeError, ValueError, IndexError, OverflowError):
        return None
