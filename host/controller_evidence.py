"""End-of-move evidence for the controller ABBA on the free shaft."""
import math
import statistics

import device


def resolved_effort_gap(previous, row, limit):
    """A 30–50 ms interval whose entire PWM history is known and below half the cap."""
    span = (row["tick"] - previous["tick"]) & device.MASK
    if not device.TICK_HZ * 30 // 1000 < span <= device.TICK_HZ // 20:
        return False
    before, after = previous["applied_pwm"], row["applied_pwm"]
    if 2 * max(abs(before), abs(after)) >= limit:
        return False
    edges = (row["pwm_seq"] - previous["pwm_seq"]) & device.MASK
    if edges == 0:
        return before == after and previous["pwm_tick"] == row["pwm_tick"]
    edge = (row["pwm_tick"] - previous["tick"]) & device.MASK
    return edges == 1 and before != after and 0 < edge <= span


def terminal_effort(rows, limit, goal, *, angles=None):
    """Two adjoining 100 ms windows. Count observed PWM reversals, not inferred PWM edges."""
    if not rows or limit < 1:
        raise ValueError("No controller effort window or effective PWM ceiling.")
    end = rows[-1]["tick"]
    tail = [r for r in rows if ((end-r["tick"]) & device.MASK) <= device.TICK_HZ//5]
    ticks = [r["tick"] for r in tail]
    gaps = [(b-a) & device.MASK for a,b in zip(ticks,ticks[1:])]
    if not gaps or sum(gaps) < .17*device.TICK_HZ or min(gaps) <= 0 or max(gaps) > .03*device.TICK_HZ:
        raise ValueError("Controller endpoints require both 100 ms windows, with gaps of at most 30 ms.")
    for prev,row in zip(tail,tail[1:]):
        changes = (row["pwm_seq"]-prev["pwm_seq"]) & device.MASK
        if (changes >= 1<<31 or
                (not changes and (row["applied_pwm"], row["pwm_tick"]) != (prev["applied_pwm"], prev["pwm_tick"])) or
                (changes and ((row["pwm_tick"]-prev["tick"]) & device.MASK) > ((row["tick"]-prev["tick"]) & device.MASK))):
            raise ValueError("The applied PWM change and its device timestamp do not agree.")
    windows = []
    for first in (True,False):
        window = [r for r in tail if (((end-r["tick"]) & device.MASK) >= device.TICK_HZ//10) == first]
        pwm = [r["applied_pwm"] for r in window]
        if len(pwm)<3 or any(abs(u)>limit for u in pwm):
            raise ValueError("Too few effort samples or the applied PWM exceeded its verified ceiling.")
        # Ignore small zero crossings; require a full high-effort cycle in each half.
        signs = [u>0 for u in pwm if 2*abs(u)>=limit]
        reversals = sum(a!=b for a,b in zip(signs,signs[1:]))
        windows.append(dict(samples=len(pwm),at_limit=sum(abs(u)==limit for u in pwm),
                            reversals=reversals,minimum=min(pwm),maximum=max(pwm)))
    hunting = all((w["at_limit"]>=2 and w["reversals"]>=2) or w["reversals"]>=4 for w in windows)
    pinned = all(w["at_limit"]*2>=w["samples"] for w in windows) and (
        all(w["minimum"]>0 for w in windows) or all(w["maximum"]<0 for w in windows))
    positions = angles[-len(tail):] if angles is not None else [r["native"] for r in tail]
    limited = pinned and max(positions)-min(positions)<=1 and abs(statistics.median(positions)-goal)>2
    return dict(state="hunting" if hunting else "limited" if limited else "clear",limit_pwm=limit,windows=windows)


def assess(pairs, *, expected_pairs=2):
    """A single sampled kick never disqualifies an otherwise settled return."""
    issues=[]
    missing=False
    for index,pair in enumerate(pairs,1):
        for side in ("above","below"):
            endpoint=pair.get(side,{})
            for leg in ("departure","return"):
                effort=endpoint.get("terminal_effort",{}).get(leg,{})
                windows=effort.get("windows",[])
                if (effort.get("state") not in ("clear","limited","hunting") or len(windows)!=2
                        or type(effort.get("limit_pwm")) is not int or effort["limit_pwm"]<=0
                        or not all(type(w.get("samples")) is int and w["samples"]>=3 and
                                   0<=w.get("at_limit",-1)<=w["samples"] and 0<=w.get("reversals",-1)<w["samples"]
                                   and -effort["limit_pwm"]<=w.get("minimum",-math.inf)<=w.get("maximum",math.inf)<=effort["limit_pwm"]
                                   for w in windows)):
                    missing=True
                elif effort["state"]!="clear":
                    issues.append(dict(pair=index,side=side,leg=leg,**effort))
            quiet=endpoint.get("quiet_ms")
            missing |= not (type(quiet) in (int,float) and math.isfinite(quiet) and quiet>=0
                            and type(endpoint.get("settled")) is bool and endpoint["settled"]==(quiet>=150))
    if len(pairs)!=expected_pairs or missing:
        return dict(state="unavailable",reason="Incomplete endpoint or applied PWM evidence.",issues=issues)
    for issue in sorted(issues,key=lambda i:i["state"]!="limited"):
        counts=issue["windows"]
        text=("high PWM repeatedly reversed in both 100 ms windows" if issue["state"]=="hunting" else
              "PWM held one sign at the ceiling and the shaft stayed short of the target")
        return dict(state=issue["state"],reason=(
            f"Pair {issue['pair']} from {issue['side']}, {issue['leg']}: {text}. "
            f"{sum(x['at_limit'] for x in counts)}/{sum(x['samples'] for x in counts)} readings at "
            f"{issue['limit_pwm']/10:g}% in the last 200 ms."),issues=issues)
    if not all(one["settled"] for pair in pairs for one in pair.values()):
        return dict(state="unsettled",reason="One or more approaches had less than 150 ms of quiet.",issues=[])
    return dict(state="clear",reason="All measured approaches settled without sustained effort at the limit.",issues=[])
