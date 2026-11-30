"""Uncertainty of paired inverse-dynamics errors across physical captures."""
import math

import numpy as np

from .drive import _blocks


METHOD="stratified_paired_capture_bootstrap_v1"
DRAWS=6000
SEED=6143


def _captures(recordings):
    """Keep split windows in their original acquisition; reject reused captures."""
    owned=set()
    proof=[]
    intervals=[]
    anchor=None
    for level,blocks in sorted(recordings.items()):
        for number,rows in enumerate(_blocks(blocks)):
            identities=set()
            errors=None
            previous=None
            for row in rows:
                stamp,count,position,sequence=(int(row[key]) for key in ("motor_tick","motor_sample_count","rotor","pwm_seq"))
                current_errors=tuple(int(row[key]) for key in ("motor_errors","output_errors"))
                if errors is not None and errors!=current_errors:
                    raise ValueError("Encoder errors changed inside an independent physical capture.")
                errors=current_errors
                if previous is not None:
                    dt=(stamp-previous[0])&0xffffffff
                    dc=(count-previous[1])&0xffffffff
                    if not ((dt==dc==0 and position==previous[2]) or
                            (0<dc<2**31 and 500*dc<=dt<=9000*dc)):
                        raise ValueError("The physical capture lacks advancing, consistent motor acquisition counters.")
                previous=stamp,count,position
                identities.add((stamp,count))
            if not identities or owned&identities:
                raise ValueError("Independent physical captures overlap in actual motor acquisitions.")
            owned.update(identities)
            first,last=rows[0],rows[-1]
            start,end=(int(row["motor_sample_count"]) for row in (first,last))
            if anchor is None: anchor=start
            low=((start-anchor+2**31)&0xffffffff)-2**31
            span=(end-start)&0xffffffff
            if not 0<span<2**31:
                raise ValueError("The physical capture has an invalid motor counter interval.")
            intervals.append((low,low+span,int(first["motor_tick"]),int(last["motor_tick"])))
            proof.append(dict(level=int(level),capture=number,acquisitions=len(identities),
                first_motor_count=start,last_motor_count=end,first_motor_tick=int(first["motor_tick"]),last_motor_tick=int(last["motor_tick"])))
    intervals.sort()
    for previous,current in zip(intervals,intervals[1:]):
        gap=current[0]-previous[1]
        ticks=(current[2]-previous[3])&0xffffffff
        if gap<=0 or not 0<ticks<2**31 or not 500*gap<=ticks<=9000*gap:
            raise ValueError("Physical capture acquisition intervals overlap or their counters and clocks disagree.")
    return proof


def capture_uncertainty(errors,levels,bands,recordings,*,verified_motor_counters,training_recordings):
    """Resample whole paired captures within each level; keep the original point score."""
    result=dict(method=METHOD,draws=DRAWS,seed=SEED,confidence=.95,
        sampling_unit="independently armed physical capture",state="unavailable",bands=[],capture_counts=[],
        limitation="Capture bootstrap describes repeat variability; two captures per duty do not establish physical benefit.")
    try:
        if not verified_motor_counters:
            raise ValueError("The original acquisition counters were not independently verified.")
        if set(training_recordings)!=set(recordings):
            raise ValueError("The independent passes do not cover the same physical duties.")
        _captures({level:[*_blocks(training_recordings[level]),*_blocks(rows)] for level,rows in recordings.items()})
        result["independent_training_pass"]=True
        result["captures"]=_captures(recordings)
        actual={(row["level"],row["capture"]) for row in result["captures"]}
        result["verified_motor_counters"]=True
        result["nonoverlapping_captures"]=True
        groups={}
        for level in levels:
            for sign in (-1,1):
                selected={capture:np.asarray(rows,dtype=float) for (duty,direction,capture),rows in errors.items()
                          if duty==level and direction==sign and len(rows)}
                if len(selected)<2:
                    raise ValueError(f"Signed PWM {sign*level} needs at least two independent physical captures.")
                if any((level,capture) not in actual for capture in selected):
                    raise ValueError("A scored group does not identify its original physical capture.")
                if any(values.ndim!=2 or values.shape[1]!=2 or not np.isfinite(values).all() for values in selected.values()):
                    raise ValueError("Non-finite paired capture errors.")
                groups[level,sign]=selected
                result["capture_counts"].append(dict(level=int(level),direction=sign,captures=len(selected),
                    windows=sum(len(values) for values in selected.values())))
        rng=np.random.default_rng(SEED)
        for band in bands:
            means=[]
            for level in levels:
                if not band["low"]<=level<=band["high"]:
                    continue
                values=list(groups[level,band["direction"]].values())
                square=np.array([np.square(value).sum(axis=0) for value in values])
                count=np.array([len(value) for value in values])
                chosen=rng.integers(0,len(values),size=(DRAWS,len(values)))
                # Windows from one recording always move together. Pool their
                # original counts, then retain _bands' equal PWM-level weight.
                means.append(square[chosen].sum(axis=1)/count[chosen].sum(axis=1)[:,None])
            rmse=np.sqrt(np.mean(means,axis=0))
            delta=rmse[:,0]-rmse[:,1]
            low,high=np.percentile(delta,[2.5,97.5])
            result["bands"].append(dict(low=band["low"],high=band["high"],direction=band["direction"],
                delta_rmse=band["candidate_rmse"]-band["baseline_rmse"],ci_low=float(low),ci_high=float(high),
                resampled_improvement_fraction=float(np.mean(delta<0))))
        result["state"]="measured"
    except (KeyError,TypeError,ValueError,ArithmeticError) as exc:
        result["reason"]=str(exc)
    return result


def supports_feedforward_trial(evidence,parameters):
    """An inconclusive independent estimate may nominate a reversible physical trial."""
    try:
        fit=evidence["fit_parameters"]
        cap=evidence["feedforward_cap"]
        if (not parameters or parameters!=dict(fit,feedforward_limit_pwm=cap)
                or evidence.get("model_qualified") is not True
                or evidence.get("model_validation")!="free_running_pwm"
                or any(type(value) is not int for value in parameters.values())
                or not 1<=fit["decay_q4"]<=8192 or not 1<=fit["input_gain_q4"]<=65535
                or not 1<=fit["speed_limit_counts_s"]<=4095
                or not 0<fit["pwm_min"]<fit["pwm_max"]<=250 or cap!=min(60,fit["pwm_max"])):
            return False
        uncertainty=evidence["capture_uncertainty"]
        if (uncertainty.get("method")!=METHOD or uncertainty.get("state")!="measured"
                or uncertainty.get("draws")!=DRAWS or uncertainty.get("seed")!=SEED or uncertainty.get("confidence")!=.95
                or uncertainty.get("verified_motor_counters") is not True or uncertainty.get("nonoverlapping_captures") is not True
                or uncertainty.get("independent_training_pass") is not True):
            return False
        counts=uncertainty["capture_counts"]
        captures=uncertainty["captures"]
        actual={(row["level"],row["capture"]) for row in captures}
        if len(actual)!=len(captures) or any(type(row["acquisitions"]) is not int or row["acquisitions"]<12 for row in captures):
            return False
        levels=sorted({row["level"] for row in counts})
        if (len(levels)<4 or [levels[0],levels[-1]]!=[fit["pwm_min"],fit["pwm_max"]]
                or len(counts)!=len(levels)*2 or {(row["level"],row["direction"]) for row in counts}!={(level,sign) for level in levels for sign in (-1,1)}
                or any(type(row["captures"]) is not int or not 2<=row["captures"]<=sum(level==row["level"] for level,_ in actual)
                       or row["windows"]<12 for row in counts)):
            return False
        bands=evidence["bands"]
        intervals=uncertainty["bands"]
        expected=[(int(group[0]),int(group[-1]),sign) for group in np.array_split(levels,3) for sign in (-1,1)]
        if len(bands)!=6 or len(intervals)!=6:
            return False
        inconclusive=False
        for band,interval,key in zip(bands,intervals,expected):
            if any(tuple(row[name] for name in ("low","high","direction"))!=key for row in (band,interval)):
                return False
            a,b,lo,hi=(band["candidate_rmse"],band["baseline_rmse"],interval["ci_low"],interval["ci_high"])
            if (not all(type(value) in (int,float) and math.isfinite(value) for value in (a,b,lo,hi))
                    or min(a,b)<0 or lo>hi or lo>0 or not math.isclose(interval["delta_rmse"],a-b,abs_tol=1e-12)):
                return False
            if a>=b:
                if not lo<=0<=hi:
                    return False
                inconclusive=True
        return inconclusive
    except (KeyError,TypeError,ValueError,ArithmeticError):
        return False
