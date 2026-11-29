"""Pose and steady-effort analysis for one joint and payload."""
from collections import defaultdict
import math
import numpy as np


def reference_profile(captures, *, margin_counts):
    if set(captures) != {"reference_a","reference_b","minimum","maximum"}:
        raise ValueError("Capture both reference poses and both travel endpoints")
    a,b=captures["reference_a"],captures["reference_b"]
    delta_counts=b["count"]-a["count"]
    delta_deg=b["angle_deg"]-a["angle_deg"]
    low=captures["minimum"]["count"]+margin_counts
    high=captures["maximum"]["count"]-margin_counts
    if captures["maximum"]["count"]-captures["minimum"]["count"]<64 or low>=high:
        raise ValueError("Travel endpoints must span at least 64 counts without crossing encoder zero")
    if not low<=min(a["count"],b["count"])<=max(a["count"],b["count"])<=high:
        raise ValueError("Reference poses must lie inside the usable mounted travel")
    if abs(delta_counts)<32 or not math.isfinite(delta_deg):
        raise ValueError("Reference poses must be distinctly separated")
    expected=abs(delta_counts)*360/4096
    # These are hand-placed reference poses on a 1:1 output-angle joint. Reject
    # a reversed wrap, unit mistake or coupling that needs a separate kinematic model.
    if abs(abs(delta_deg)-expected)>max(.5,.05*expected):
        raise ValueError("Known angles disagree with the STS output scale for a directly coupled joint")
    return dict(reference_count=a["count"],reference_deg=a["angle_deg"],
                direction=1 if delta_deg*delta_counts>0 else -1,min_count=low,max_count=high,
                margin_counts=margin_counts,second_reference_error_deg=abs(delta_deg)-expected)


def _number(row, key):
    val=float(row[key])
    if not math.isfinite(val):
        raise ValueError(f"Non-finite {key}")
    return val


def gravity_fit(rows):
    """Empirical PWM load model for a single rigid joint with fixed supporting poses."""
    grouped=defaultdict(lambda:defaultdict(list))
    loads=set()
    for r in rows:
        run,side=r["run"],r["approach"]
        if run not in ("train","test") or side not in ("below","above"):
            raise ValueError("Use train/test runs and below/above approaches")
        if abs(_number(r,"speed_deg_s"))>.1:
            raise ValueError("Gravity measurements require settled poses")
        payload=_number(r,"payload_kg")
        if payload<0:
            raise ValueError("Enter the known nonnegative payload mass in kilograms")
        loads.add(payload)
        grouped[(run,_number(r,"pose_deg"))][side].append(_number(r,"effort_pwm"))
    if len(loads)!=1 or any(set(sides)!={"below","above"} for sides in grouped.values()):
        raise ValueError("Use both approaches at each pose, with one fixed known payload")
    sets={run:sorted((angle,(np.mean(sides["above"])+np.mean(sides["below"]))/2)
                for (part,angle),sides in grouped.items() if run==part) for run in ("train","test")}
    if len(sets["train"])<5 or len(sets["test"])<3:
        raise ValueError("Measure five training and three independent comparison poses or more")
    train,y=np.asarray(sets["train"]).T
    test,observed=np.asarray(sets["test"]).T
    if np.intersect1d(train,test).size or min(test)<min(train) or max(test)>max(train):
        raise ValueError("Held-out poses must be distinct and within the qualified angle interval")
    def terms(degrees):
        q=np.radians(degrees)
        return np.column_stack((np.ones_like(q),np.sin(q),np.cos(q)))
    matrix=terms(train)
    cond=float(np.linalg.cond(matrix))
    if cond>50 or np.linalg.matrix_rank(matrix)<3:
        raise ValueError("These poses cannot distinguish a constant load from its sine/cosine variation")
    coeff=np.linalg.lstsq(matrix,y,rcond=None)[0]
    pred=terms(test)@coeff
    mse=lambda d:float(np.sqrt(np.mean(d*d)))
    constant=float(np.mean(y))
    candidate,base=mse(pred-observed),mse(constant-observed)
    return dict(payload_kg=loads.pop(),basis="constant,sin(q),cos(q)",coefficients_pwm=coeff.tolist(),
                training_range_deg=[float(min(train)),float(max(train))],comparison_pose_deg=test.tolist(),
                measured_pwm=observed.tolist(),predicted_pwm=pred.tolist(),constant_pwm=constant,
                condition_number=cond,constant_rmse=base,candidate_rmse=candidate,improves_constant=candidate<base,
                storage="host",qualification="one joint, fixed supporting poses and payload")


def velocity_fit(rows, *, active_gains=(0.,0.)):
    """Fit signed speed gains in each direction while accounting for directional friction."""
    if len(active_gains)!=2 or any(not math.isfinite(v) or v<0 for v in active_gains):
        raise ValueError("Supply nonnegative active gains in positive, negative order")
    by_sign=defaultdict(list)
    for r in rows:
        speed=_number(r,"velocity_counts_s")
        if not speed or r["run"] not in ("train","test"):
            raise ValueError("Expected a moving steady-state sample and train/test phase")
        s=1 if speed>0 else -1
        by_sign[(s,r["run"])].append((abs(speed),s*_number(r,"effort_pwm")))
    result={}
    for s,old in zip((1,-1),active_gains):
        train=by_sign[s,"train"]
        check=by_sign[s,"test"]
        if len({v for v,_ in train})<3 or len({v for v,_ in check})<2:
            raise ValueError("Each direction needs three training and two independent validation speeds")
        speed,effort=np.asarray(train).T
        v,y=np.asarray(check).T
        if min(v)<min(speed) or max(v)>max(speed):
            raise ValueError("Comparison speed lies outside the observed training range")
        gain,bias=np.polyfit(speed,effort,1)
        if gain<0:
            raise ValueError("Measured effort sign disagrees with velocity feedforward in this direction")
        predicted=gain*v+bias
        baseline=old*v+np.mean(effort-old*speed)
        result["positive" if s==1 else "negative"]=dict(gain_pwm_per_count_s=float(gain),friction_bias_pwm=float(bias),
            range_counts_s=[float(min(speed)),float(max(speed))],velocity_counts_s=(s*v).tolist(),
            measured_pwm=(s*y).tolist(),predicted_pwm=(s*predicted).tolist(),
            active_rmse=float(np.sqrt(np.mean((y-baseline)**2))),candidate_rmse=float(np.sqrt(np.mean((y-predicted)**2))))
    return dict(directions=result,storage="host",improves_both=all(x["candidate_rmse"]<x["active_rmse"] for x in result.values()))
