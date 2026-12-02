"""Pinned rotor generator with disjoint recorded sample validation.

The original lower/upper quartile branches are signal-value branches, not an
invented physical direction label. No alternate fit or table clipping occurs.
"""
import math
import statistics
import numpy as np

from diagnostics.servoproject_oracle.calibration import load
from servoproject_profile import _generated_table
from research.servoproject_sts.capture import source_tree,_definition,_compile


def _samples(rows):
    data=np.array(rows,dtype=float)
    if data.ndim!=2 or data.shape[1]!=4 or not np.isfinite(data).all():raise ValueError('Finite original four-column rotor rows are required.')
    bins=[[] for _ in range(64)]
    for i,row in enumerate(data):bins[int(round(row[3]/32))%64].append(i)
    return data,bins


def phase_samples(rows):
    return [len(indices) for indices in _samples(rows)[1]]


def fit(rows):
    data,bins=_samples(rows)
    # Both disjoint halves must support the source's 1/8..3/8 quartile slices.
    if any(len(indices)<16 for indices in bins):raise ValueError('Each rotor phase bin needs sixteen samples for disjoint original quartile fits.')
    train=sorted(i for indices in bins for i in indices[::2]);held=sorted(i for indices in bins for i in indices[1::2])
    tree,path=source_tree('MotorCoggingTorque.py');ns=vars(load()).copy()
    _compile([_definition(tree,'CoggingTorqueCalibrationGenerator')],ns,path)
    generator=ns['CoggingTorqueCalibrationGenerator']
    trained=generator(data[train].copy(),posRes=32)
    model=generator(data.copy(),posRes=32)
    force=_generated_table(trained.cogging,512,True,'force')
    friction=_generated_table(trained.reducedFriction,512,True,'friction')
    proof=dict(training_rows=train,held_out_rows=held,phase_samples=list(map(len,bins)),branches=[],
        prediction='Quantized saved force +/- reducedFriction envelopes; not inferred instantaneous motion direction.',
        phase_index='capture phase // 4: exact original 512-entry lookup, without interpolation')
    for side in ('lower','upper'):
        def branch(values):
            values=sorted(values);n=len(values)
            return values[n//8:n*3//8] if side=='lower' else values[-n*3//8:-n//8]
        constant=float(np.mean([v for values in trained.samplesList for v in branch(values)]))
        sign=-1 if side=='lower' else 1
        # Source low/high filtered names can swap their residual branches.
        # Validate the exported map envelopes, using train-only quantized tables.
        original=proposed=count=0
        for indices in bins:
            ordered=sorted(indices[1::2],key=lambda i:data[i,2]);n=len(ordered)
            selected=ordered[n//8:n*3//8] if side=='lower' else ordered[-n*3//8:-n//8]
            for row in selected:
                value=data[row,2]
                # MT14//8 in capture and MT14//4 in firmware select the same entry.
                index=(int(data[row,3])%2048)//4
                prediction=force[index]+sign*friction[index]
                original+=(value-constant)**2;proposed+=(value-prediction)**2;count+=1
        if not count or not math.isfinite(proposed) or not proposed<original:
            raise ValueError('Original rotor '+side+' curve does not improve the disjoint held-out samples over its constant branch.')
        proof['branches'].append(dict(branch=side,samples=count,baseline_rms=math.sqrt(original/count),candidate_rms=math.sqrt(proposed/count)))
    return model,proof


def plot_experiments(bundle,rows,experiments):
    """Keep independent device-clock segments separate in the original time plots."""
    if len(experiments)<2:return bundle
    for plot in bundle['plots']:
        if plot['id'] not in ('servoproject-rotor-2','servoproject-rotor-3'):continue
        series=[]
        for original in plot['series']:
            for experiment in experiments:
                start=experiment['row_start'];end=start+experiment['row_count']
                series.append(dict(original,x=[row[0]-rows[start][0] for row in rows[start:end]],
                    y=original['y'][start:end],label=f"{original['label']} · experiment {experiment['number']} (level 0)"))
        plot['series']=series
    bundle['time_axis']='Independent complete experiments: each time series uses its own recorded device-relative time; segments are not joined.'
    return bundle


def compare_returns(baseline,candidate,*,report=None):
    """Report relative return changes; these Studio guidelines do not gate map acceptance."""
    if report is None:report={}
    checks=[];failures=[]
    report.update(baseline=baseline,candidate=candidate,checks=checks,result='incomplete',informational=True)
    if len(baseline)<3 or len(candidate)<3:raise ValueError('Three baseline and candidate return runs are required.')
    for key,quantum in [('motor_rms_rad',2*math.pi/4096/32),('output_gap_rad',2*math.pi/4096),('output_scatter_rad',2*math.pi/4096)]:
        a=[r[key] for r in baseline];b=[r[key] for r in candidate]
        if any(not math.isfinite(v) or v<0 for v in a+b):raise ValueError('Finite measured return statistics are required.')
        spread=max(a)-min(a);candidate_spread=max(b)-min(b)
        allowance_quanta=2 if key=='motor_rms_rad' else 1
        allowance=allowance_quanta*quantum
        bound=statistics.median(a)+spread+allowance
        check=dict(metric=key,baseline=a,candidate=b,baseline_median=statistics.median(a),
                   candidate_median=statistics.median(b),baseline_spread=spread,candidate_spread=candidate_spread,
                   encoder_quantum=quantum,allowance_quanta=allowance_quanta,allowance_rad=allowance,
                   observed_median_change_rad=statistics.median(b)-statistics.median(a),
                   upper_bound=bound,spread_upper_bound=spread+2*quantum)
        checks.append(check)
        check.update(median_passed=statistics.median(b)<=bound,spread_passed=candidate_spread<=spread+2*quantum)
        if not check['median_passed']:
            failures.append(f"Rotor candidate exceeds the {key} guideline: median {check['candidate_median']:.9g} rad exceeds {bound:.9g} rad (baseline median {check['baseline_median']:.9g}, spread {spread:.9g}, allowance {allowance:.9g} rad / {allowance_quanta} encoder quanta).")
        if not check['spread_passed']:
            failures.append(f'Rotor candidate increases {key} variability: spread {candidate_spread:.9g} rad exceeds {spread+2*quantum:.9g} rad (baseline spread {spread:.9g}, twice encoder quantum {2*quantum:.9g}).')
    report.update(passed=not failures,assessment='exceeded' if failures else 'within_limits',
                  reason=' '.join(failures),
                  result='Return assessment is informational; measured changes do not gate map acceptance.')
    return report
