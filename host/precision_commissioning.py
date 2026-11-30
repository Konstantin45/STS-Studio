"""Identify optional controls from independent measurements, then test each in isolation."""
import csv
from itertools import groupby
import math
import zlib

import measurement_profile
import profile_transactions as profiles
from calibration_step_control import _read_record
from drive_resume import RUN_ID


FEATURE_BITS = {"observer":16, "trajectory_feedforward":32, "backlash":64}
ACTIVITY = {"observer":3, "trajectory_feedforward":12, "backlash":48}
LOAD_RECIPE = ("Run Output map with a constant-radius pulley at two different measured masses. "
               "For each mass record both load directions and both independent sweeps. "
               "Then select Backlash with the pulley and one of those masses.")


def _load_condition(payload):
    condition=bytearray(payload)
    condition[7]&=~(4|64)
    condition[272:400]=bytes(128)
    return bytes(condition)


def _load_sources(run):
    """Only commissioning records from this connected UID and unchanged measurement condition."""
    from calibration.backlash import identify_backlash
    root=run.directory.parent.resolve()
    payload=bytes.fromhex(run.active['payload_hex'])
    basis=run.metrics.get('commissioning_basis')
    if not basis:
        return dict(state='retained',reason='The firmware and native sensor frame could not be verified.',source_runs=[])
    conf=run.sensor_conf()
    captures={}
    for source in sorted(root.glob('*/loaded-output.json'),key=lambda f:f.stat().st_mtime_ns,reverse=True):
        folder=source.parent.resolve()
        if folder.parent!=root or not RUN_ID.fullmatch(folder.name):
            continue
        try:
            final=_read_record(folder,'result.json')
            report=_read_record(folder,'loaded-output.json')
            before=_read_record(folder,'active-before.json')
            after=_read_record(folder,'active-after.json')
            capture=bytes.fromhex(report['capture_profile_hex'])
            initial=bytes.fromhex(before['payload_hex'])
            saved=bytes.fromhex(after['payload_hex'])
            schema=max(capture[0],payload[0])
            effort=report['effort']
            mass=report['mass_g']
            radius=report['pulley_radius_mm']
            moment=mass*radius*9.80665e-6
            final_read=final['metrics']['device_readback']
            phases=report['confirmations']
            if (final['id']!=run.node or final['uid']!=run.uid or final['run_id']!=folder.name
                    or final['fixture']!='constant_torque' or final['state']!='completed'
                    or report['uid']!=run.uid or report['output_zero']!=run.output_zero or report['sensor_conf']!=conf
                    or any(p['id']!=run.node or p['uid']!=run.uid for p in (before,after))
                    or zlib.crc32(initial)!=before['crc32'] or zlib.crc32(saved)!=after['crc32']
                    or _load_condition(initial)!=capture or final_read['generation']!=after['generation']
                    or report['basis']!=basis or final['metrics'].get('commissioning_basis')!=basis
                    or capture[7]&(4|64) or profiles.convert(capture,schema)!=_load_condition(profiles.convert(payload,schema))
                    or not all(effort[f'{part}_{leg}']['passed'] is True for part in ('training','holdout')
                               for leg in ('ascending','descending'))
                    or [x['phase'] for x in phases]!=['positive','negative','remove'] or any(x['uid']!=run.uid for x in phases)
                    or [x['torque_sign'] for x in phases]!=[1,-1,0] or not report.get('verified_leases')
                    or report['load_removed'] is not True or final_read.get('purpose')!='final'
                    or [final_read.get(k) for k in ('torque','lock','alarm')]!=[0,1,0]
                    or not 0<moment or not math.isclose(moment,report['nominal_torque_nm'])):
                continue
            if any(math.isclose(moment,existing) for existing in captures):
                continue
            file=(folder/'loaded-output-records.csv').resolve(strict=True)
            if file.parent!=folder:
                continue
            repeats=([],[])
            with file.open(newline='',encoding='utf8') as stream:
                for row in csv.DictReader(stream):
                    sign,repeat=int(row['load_sign']),int(row['repeat'])
                    if sign not in (-1,1) or repeat not in (0,1) or not math.isclose(float(row['nominal_torque_nm']),moment*sign):
                        raise ValueError('Unexpected load sign, magnitude or repeat.')
                    sample={k:int(row[k]) for k in ('segment','tick','motor_tick','rotor','output_tick','output_raw','applied_pwm')}
                    if row.get('motor_raw'):
                        sample['motor_raw']=int(row['motor_raw'])
                    if row.get('observer_tick'):
                        for key in ('observer_tick','observer_applied_pwm','observer_in_domain','observer_saturated'):
                            sample[key]=int(row[key])
                        sample['disturbance_pwm']=float(row['disturbance_pwm'])
                    repeats[repeat].append(dict(sample,source_run=folder.name,leg=row['leg'],load_sign=sign,
                                                repeat=repeat,nominal_torque_nm=moment*sign))
            if all(repeats):
                captures[moment]=(folder.name,repeats)
        except (OSError,ValueError,KeyError,IndexError,TypeError,csv.Error):
            continue
    ids=[source for source,_ in captures.values()]
    if len(ids)<2:
        return dict(state='retained',reason=f'{len(ids)} compatible calibrated load magnitude(s) available. '+LOAD_RECIPE,source_runs=ids)
    split=[[r for _,groups in captures.values() for r in groups[index]] for index in (0,1)]
    return dict(identify_backlash(*split),source_runs=ids,load_magnitudes_nm=list(captures))


def _drive_proposal(run,key):
    record=run.metrics.get('precision_identification',{})
    source=run.id
    if not record:
        basis=run.metrics.get('prerequisite_source',{})
        source=basis.get('model_run_id',basis.get('run_id',''))
        if RUN_ID.fullmatch(source):
            folder=(run.directory.parent/source).resolve()
            if folder.parent==run.directory.parent.resolve():
                try:
                    record=_read_record(folder,'precision-identification.json')
                except (OSError,ValueError):
                    pass
    if (not record or record.get('uid')!=run.uid or record.get('run_id')!=source
            or not record.get('basis') or record['basis']!=run.metrics.get('commissioning_basis')):
        return dict(state='retained',reason='Start calibration from Preflight to record two comparable motor passes on this servo.')
    return dict(record['proposals'][key],source_runs=[source])


def _accepted_observer(run,base):
    root=run.directory.parent.resolve()
    basis=run.metrics.get('commissioning_basis')
    if not basis:
        return False
    for file in root.glob('*/observer-comparison.json'):
        folder=file.parent.resolve()
        if folder.parent!=root or not RUN_ID.fullmatch(folder.name):
            continue
        try:
            fit=_read_record(folder,'observer-qualification.json')
            if folder!=run.directory:
                archived=_read_record(folder,'result.json')
                if archived['id']!=run.node or archived['uid']!=run.uid or archived['run_id']!=folder.name:
                    continue
                previous_basis=archived['metrics']['commissioning_basis']
            else:
                if folder.name!=run.id or run.metrics.get('commissioning',{}).get('observer',{}).get('accepted') is not True:
                    continue
                previous_basis=basis
            event=_read_record(folder,'observer-comparison.json')
            current=bytes.fromhex(event['stored'])
            from precision_trials import verified_receipt
            if (previous_basis==basis and fit.get('state')=='verified' and fit.get('activity_passed') is True
                    and verified_receipt(event,fit,'observer')
                    and event.get('accepted') is True and event['stored']==event['proposed']
                    and current[7]&16 and current[1:6]==base[1:6]
                    and all(current[part]==base[part] for part in (slice(424,430),slice(432,434),slice(440,446)))):
                return True
        except (ValueError,KeyError,OSError,TypeError,IndexError):
            continue
    return False


def qualify(run,key):
    from calibration_workflow import _save
    from commissioning import checkpoint
    base=bytes.fromhex(run.active['payload_hex'])
    report=run.metrics[key]={}
    try:
        if not run.active.get(key):
            report.update(state='skipped',reason='The connected firmware does not advertise this correction.')
            return
        if not base[1] or not base[7]&1 or (key=='backlash' and not base[7]&16):
            feature='observer' if key=='backlash' and base[7]&1 else 'motor-position controller'
            report.update(state='retained',reason=f'The {feature} must pass its prior test and be active on this servo.')
            return
        if key=='trajectory_feedforward' and base[7]&2:
            report.update(state='retained',reason='Velocity feedforward is already active. Disable that correction before comparing trajectory feedforward.')
            return
        report.update(_load_sources(run) if key=='backlash' else _drive_proposal(run,key))
        report['fit_reason']=report['reason']
        report['fit_state']=report['state']
        if key in ('observer','trajectory_feedforward') and report['fit_state']=='trial_only':
            if run.fixture!='bare':
                report.update(state='retained',reason='A temporary precision comparison requires the free-shaft fixture.')
                return
            if key=='observer':
                from calibration.precision import supports_sparse_observer_trial as supported
            else:
                from calibration.feedforward import supports_feedforward_trial as supported
            if not supported(report.get('validation',{}),report.get('parameters')):
                report.update(state='retained',reason='The independent motor evidence does not support a temporary precision comparison.')
                return
        elif report['state']!='proposed':
            report['state']='retained'
            return
        if not report.get('parameters'):
            report['state']='retained'
            return
        if key=='backlash':
            import loaded_output
            if not _accepted_observer(run,base):
                report.update(state='retained',reason='The active observer has no matching successful on-servo comparison. Start calibration at Gains before testing backlash.')
                return
            if not run.args.get('loaded_backlash'):
                report.update(state='retained',reason='A clearance estimate is ready. Select Backlash with the constant-torque pulley for the directional comparison.')
                return
            geometry=loaded_output.fixture(run.args)
            if not any(math.isclose(m,geometry['nominal_torque_nm']) for m in report['load_magnitudes_nm']):
                report.update(state='retained',reason='Use a load magnitude recorded in the verified output-map sweeps.')
                return
            report.update(geometry,confirmations=[],load_removed=False)
        try:
            candidate=profiles.with_precision_feature(base,key,report['parameters'])
        except ValueError as exc:
            report.update(state='retained',reason=str(exc))
            return
        if base==candidate:
            report.update(state='retained',reason='The saved profile already has these measured parameters.')
            return
        if key in ('observer','trajectory_feedforward'):
            from precision_trials import plan
            try:
                report['workload_matrix']=plan(run,report['parameters'])
            except ValueError as exc:
                report.update(state='retained',reason=str(exc))
                return
        from calibration_center import prepare_stage
        prepare_stage(run,key)
        accepted=checkpoint(run,key,candidate)
        if run.active['uid']!=run.uid or bytes.fromhex(run.active['payload_hex'])!=(candidate if accepted else base):
            raise ValueError('The final profile differs from the physically compared setting.')
        report.update(state='verified' if accepted else 'retained',generation=run.active['generation'],
                      reason=run.metrics['commissioning'][key]['reason'])
    finally:
        _save(run.directory/(key+'-qualification.json'),report)


def _pairs(run,key,base,candidate,suffix):
    results={'active':[],'candidate':[]}
    activity=run.metrics[key].setdefault('activity',{})
    order=enumerate(('active','candidate','candidate','active'))
    for name,group in groupby(order,key=lambda it:it[1]):
        payload=candidate if name=='candidate' else base
        with measurement_profile.using(run,payload,f'{key}-{suffix}{name}'):
            for i,_ in group:
                case=getattr(run,'precision_workload',None)
                matrix=run.metrics[key].get('workload_matrix')
                offset=4*matrix['cases'].index(case) if case and matrix else 0
                total=4*len(matrix['cases']) if case and matrix else 4
                context=f"{case['speed_counts_s']} counts/s, {case['amplitude_counts']} counts: " if case else ''
                run.progress('compare',offset+i,total,f'{context}{name.title()} profile: return pair {i+1}')
                label=f'compare-{key}-{suffix}{i+1}-{name}'
                results[name].append(run.recorded_returns(label,i>=2,False))
                source=run.metrics['accepted_return_recordings'][label]
                flags=run.metrics['precision_activity'][source]
                wanted=ACTIVITY[key] if payload[7]&FEATURE_BITS[key] else 0
                activity[label]=dict(recording=source,flags=flags,required=wanted,passed=flags&ACTIVITY[key]==wanted)
                if getattr(run,'precision_workload',None) is not None:
                    returns=run.metrics.get('precision_return_activity',{}).get(source,{})
                    activity[label].update(profile=name,ordinal=i+1,returns=returns,
                        passed=set(returns)=={'above','below'} and all(row['passed'] for row in returns.values()))
                if key in ('observer','trajectory_feedforward') and run.metrics[key].get('fit_state')=='trial_only':
                    from controller_evidence import assess
                    pair=results[name][-1]
                    health=assess([pair],expected_pairs=1)
                    if health['state']!='clear':
                        run.metrics[key]['trial_stop']=f"{name.title()} return pair {i+1}: {health['reason']}"
                        return results
    return results


def _load_effort(comparisons):
    """Qualify opposing external loads at the same native goal under each controller."""
    evidence=[]
    for profile in ('active','candidate'):
        for side in ('below','above'):
            groups=[[r[side].get('holding_pwm') for r in comparisons[phase][profile]]
                    for phase in ('positive','negative')]
            valid=all(len(g)==2 and all(type(v) in (int,float) and math.isfinite(v) for v in g) for g in groups)
            resolved=valid and min(groups[1])-max(groups[0])>=max(1,*(max(g)-min(g) for g in groups))
            evidence.append(dict(profile=profile,side=side,positive_pwm=groups[0],negative_pwm=groups[1],passed=resolved))
    return evidence


def compare(run,key,candidate):
    base=bytes.fromhex(run.active['payload_hex'])
    report=run.metrics[key]
    if key!='backlash' and report.get('workload_matrix'):
        from calibration_workflow import _save
        from precision_trials import workload,assess_case,aggregate,coverage
        matrix=report['workload_matrix']
        matrix['results']=[]
        runs={'active':[],'candidate':[]}
        try:
            for case in matrix['cases']:
                prior=set(report.get('activity',{}))
                with workload(run,matrix,case):
                    observed=_pairs(run,key,base,candidate,case['id']+'-')
                activity={label:row for label,row in report['activity'].items() if label not in prior}
                assessment=assess_case(run,key,observed,activity)
                measured=coverage(case,observed) if len(observed.get('candidate',[]))==2 else {}
                if measured and not all(row['commanded_speed_covered'] for row in measured.values()):
                    assessment=dict(outcome='inconclusive',reason='The measured planner did not cover the commanded workload speed.',retry_eligible=False,effort_issues=[])
                matrix['results'].append(dict(case=dict(case),comparisons=observed,activity=activity,
                    coverage=measured,assessment=assessment))
                if not runs['active']:
                    runs=observed  # Keep the original comparison-shaped diagnostics for existing consumers.
                matrix['assessment']=aggregate(matrix)
                _save(run.directory/(key+'-workloads.json'),matrix)
                if assessment['outcome'] in ('rejected','inconclusive'):
                    break
        finally:
            matrix['assessment']=aggregate(matrix)
            _save(run.directory/(key+'-workloads.json'),matrix)
    elif key!='backlash':
        runs=_pairs(run,key,base,candidate,'')
    else:
        from loaded_output import wait_load
        from calibration_workflow import matched_rejection
        report['directional_comparisons']={}
        problems=[]
        for phase in ('positive','negative'):
            wait_load(run,phase,report,artifact='backlash-qualification.json')
            runs=_pairs(run,key,base,candidate,phase+'-')
            report['directional_comparisons'][phase]=runs
            failure=matched_rejection(run,runs,key+'-'+phase)
            if failure:
                problems.append(phase+' load: '+failure)
        wait_load(run,'remove',report,artifact='backlash-qualification.json')
        report['load_removed']=True
        report['directional_effort']=_load_effort(report['directional_comparisons'])
        if not all(r['passed'] for r in report['directional_effort']):
            problems.append('The repeated holding PWM did not distinguish the two applied loads at the same target.')
        report['load_comparison_issue']=' '.join(problems)
    report['activity_passed']=not report.get('trial_stop') and all(row['passed'] for row in report['activity'].values())
    return runs
