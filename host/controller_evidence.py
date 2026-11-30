"""End-of-move evidence for the controller ABBA on the free shaft."""
import math
import statistics

import device
from calibration_motion import ReturnSampleGap


SAMPLED_EFFORT_GAP_TICKS = device.TICK_HZ * 45 // 1000
EFFORT_SAMPLE_POLICY = "low_effort_45ms_windows_v1"


def resolved_effort_gap(previous, row, limit):
    """A 30–90 ms interval whose entire PWM history is known and below half the cap."""
    span = (row["tick"] - previous["tick"]) & device.MASK
    if not device.TICK_HZ * 30 // 1000 < span <= device.TICK_HZ * 90 // 1000:
        return False
    before, after = previous["applied_pwm"], row["applied_pwm"]
    if 2 * max(abs(before), abs(after)) >= limit:
        return False
    edges = (row["pwm_seq"] - previous["pwm_seq"]) & device.MASK
    if edges == 0:
        return before == after and previous["pwm_tick"] == row["pwm_tick"]
    edge = (row["pwm_tick"] - previous["tick"]) & device.MASK
    return edges == 1 and before != after and 0 < edge <= span


def effort_interval(previous, row, limit):
    """Classify supervision samples without reconstructing unobserved PWM edges."""
    gap=(row["tick"]-previous["tick"])&device.MASK
    changes=(row["pwm_seq"]-previous["pwm_seq"])&device.MASK
    if (not 0<gap<1<<31 or changes>=1<<31 or
            (not changes and (row["applied_pwm"],row["pwm_tick"])!=(previous["applied_pwm"],previous["pwm_tick"])) or
            (changes and ((row["pwm_tick"]-previous["tick"])&device.MASK)>gap)):
        raise ValueError("The applied PWM change and its device timestamp do not agree.")
    peak=max(abs(previous["applied_pwm"]),abs(row["applied_pwm"]))
    if peak>limit:
        raise ValueError("The applied PWM exceeded its verified ceiling.")
    if gap<=device.TICK_HZ*30//1000:
        return "sampled"
    if resolved_effort_gap(previous,row,limit):
        return "resolved"
    # The 25 ms planner schedule can delay a DS2 by a few ms. These are
    # sampled low-effort observations, not a recovered instantaneous waveform.
    # Each actual 100 ms window must still contain at least three samples.
    if gap<=SAMPLED_EFFORT_GAP_TICKS and 2*peak<limit:
        return "sampled_jitter"
    return "missing"


def terminal_effort(rows, limit, goal, *, angles=None):
    """Two adjoining 100 ms windows. Count observed PWM reversals, not inferred PWM edges."""
    if not rows or limit < 1:
        raise ValueError("No controller effort window or effective PWM ceiling.")
    end = rows[-1]["tick"]
    tail = [r for r in rows if ((end-r["tick"]) & device.MASK) <= device.TICK_HZ//5]
    # A device sample just before the window can bracket its left boundary.
    # Never count that earlier sample towards the observed PWM/reversal totals.
    evidence = tail
    span = (end-tail[0]["tick"]) & device.MASK
    if span < .17*device.TICK_HZ and len(tail)<len(rows):
        evidence = [rows[len(rows)-len(tail)-1], *tail]
    if any(abs(r["applied_pwm"])>limit for r in evidence):
        raise ValueError("The applied PWM exceeded its verified ceiling.")
    missing = []
    resolved = []
    jitter = []
    for prev,row in zip(evidence,evidence[1:]):
        gap = (row["tick"]-prev["tick"]) & device.MASK
        kind=effort_interval(prev,row,limit)
        if kind!="sampled":
            {"resolved":resolved,"sampled_jitter":jitter,"missing":missing}[kind].append(gap)
    if missing:
        raise ReturnSampleGap(f"The controller effort history is unresolved across {max(missing)/6000:.1f} ms.")
    if span<.17*device.TICK_HZ and evidence is tail:
        raise ReturnSampleGap("Controller endpoints require two observed 100 ms effort windows.")
    windows = []
    for first in (True,False):
        window = [r for r in tail if (((end-r["tick"]) & device.MASK) >= device.TICK_HZ//10) == first]
        pwm = [r["applied_pwm"] for r in window]
        if len(pwm)<3:
            raise ReturnSampleGap("Each 100 ms endpoint window needs at least three measured PWM samples.")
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
    return dict(state="hunting" if hunting else "limited" if limited else "clear",limit_pwm=limit,windows=windows,
                sample_policy=EFFORT_SAMPLE_POLICY,
                sampled_jitter_intervals=len(jitter),max_sampled_jitter_gap_ms=max(jitter,default=0)/6000,
                resolved_intervals=len(resolved),max_resolved_gap_ms=max(resolved,default=0)/6000)


def assess(pairs, *, expected_pairs=2):
    """A single sampled kick never disqualifies an otherwise settled return."""
    issues=[]
    holds=[]
    missing=False
    for index,pair in enumerate(pairs,1):
        for side in ("above","below"):
            endpoint=pair.get(side,{})
            if endpoint.get('holding_required'):
                hold=endpoint.get('holding',{})
                if (hold.get('method')!='motor_repeated_travel_4s_v1' or hold.get('state') not in ('clear','persistent','settling')
                        or not 4000<=hold.get('duration_ms',0)<=4250 or hold.get('owner_verified') is not True
                        or not hold.get('released') or not hold.get('rest_windows',[])
                        or hold['rest_windows'][-1].get('verified') is not True):
                    missing=True
                elif hold['state']!='clear':
                    holds.append(dict(kind='long_hold',pair=index,side=side,leg='hold',
                                      state='hunting' if hold['state']=='persistent' else 'unsettled',evidence=hold))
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
    if holds:
        for index,pair in enumerate(pairs,1):
            for side,endpoint in pair.items():
                if not endpoint['settled']:
                    holds.append(dict(kind='short_settling',pair=index,side=side,state='unsettled',quiet_ms=endpoint['quiet_ms']))
        if any(issue['kind']=='short_settling' for issue in holds):
            return dict(state='unsettled',reason='One or more approaches had less than 150 ms of quiet; extended holding also failed.',issues=holds)
        issue=holds[0]
        return dict(state=issue['state'],reason=f"Pair {issue['pair']}, extended holding: "+issue['evidence']['reason'],issues=holds)
    if not all(one["settled"] for pair in pairs for one in pair.values()):
        return dict(state="unsettled",reason="One or more approaches had less than 150 ms of quiet.",issues=[])
    return dict(state="clear",reason="All measured approaches settled without sustained effort at the limit.",issues=[])
