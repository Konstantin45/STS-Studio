"""Matched loaded holds; change one internal setting and restore the full profile."""
import math
import statistics
import servoproject_archive as archive
import servoproject_profile as profile
import servoproject_slot as slot


def conditions(gains):
    return [(name,dict(gains,**update)) for name,update in (
        ('Baseline before',{}),
        ('Velocity response +20%',dict(velocity_speed=min(1020,round(gains['velocity_speed']*1.2/4)*4))),
        ('Inertia margin +0.5',dict(inertia=min(1+255/128,gains['inertia']+.5))),
        ('Baseline after',{}))]


def measure(run,report,p):
    from servoproject_manual import _lever
    rt=run.runtime;before=dict(rt.current);native=bytes(rt.native)
    center=report['fixture'].get('comparison_center_deg')
    if center is not None:center=math.radians(center)
    archive.durable_bytes(run.directory/'gain-study-before.bin',slot.encode(before['body'],native49=native,generation=before['generation']))
    report.update(gain_study=True,profile_restore_verified=False,trials=[],
        gain_activation='Complete profile and exact original ARM setup, reboot, full readback.',
        assessment='Matched holding comparison; not a load-step or absolute accuracy measurement.')
    try:
        selected=conditions(p['initial_gains'])
        confirmation=report['fixture'].get('gain_confirmation',False)
        if confirmation:
            index={'baseline':0,'velocity':1,'inertia':2}[report['fixture'].get('gain_confirmation_condition','velocity')]
            name,gains=selected[index];selected=[(name+' · 30 s holds',gains)]
        for name,gains in selected:
            rt.released()
            candidate=profile.decode(before['body'][:profile.BODY_BYTES]);candidate['initial_gains']=gains
            body=profile.encode(candidate)
            if body!=rt.current['body'][:profile.BODY_BYTES]:rt.save(body,'lever-study-'+name,native49=native)
            expected=rt.current['body'];rt.snapshot()
            if rt.current['body']!=expected or rt.native!=native:raise ValueError('Loaded study profile readback differs.')
            trial=dict(kind='lever_load',uid=run.uid,condition=name,fixture=report['fixture'],
                gains=gains,profile_generation=rt.current['generation'],profile_body_crc32=rt.current['body_crc32'],
                profile_changed=True,complete=False,assessment=report['assessment'])
            report['trials'].append(trial)
            run.progress('lever_load',None,message=name+' · holding comparison',fraction=0)
            _lever(run,trial,candidate,center_rad=center,approaches=(1,-1),hold_seconds=30. if confirmation else 8.,
                recenter_max_deg=report['fixture'].get('recenter_max_deg',2.))
            if center is None:center=trial['center_rad']
            trial['complete']=True
            archive.durable_json(run.directory/'manual-measurement.json',report)
    finally:
        rt.released()
        if rt.install_pending:
            run.metrics['restoration_required']='Interrupted gain write; restore gain-study-before.bin before motion.'
        else:
            try:
                if rt.current['body']!=before['body']:rt.save(before['body'][:profile.BODY_BYTES],'lever-study-restore',native49=native)
                rt.snapshot()
                if rt.current['body']!=before['body'] or rt.native!=native:raise ValueError('Original loaded-study profile not restored.')
                report.update(profile_restore_verified=True,profile_changed=False,restored_generation=rt.current['generation'])
            except Exception as error:
                run.metrics['restoration_required']=str(error)
                raise


def plots(report):
    from servoproject_manual import plot_bundle
    combined={};offset=0.
    for trial in report.get('trials',[]):
        bundle=plot_bundle(trial);end=0.
        for plot in bundle['plots']:
            target=combined.setdefault(plot['title'],dict(plot,series=[]))
            for series in plot['series']:
                x=series['x'];end=max([end,*[v for v in x if v is not None]])
                target['series'].append(dict(series,label=trial['condition']+' · '+series['label'],
                    x=[None if v is None else v+offset for v in x]))
        offset+=end+1.
    return dict(schema=1,stage='lever_load',upstream_revision=profile.REVISION,plots=list(combined.values()),
        time_axis='Device acquisition time within each condition; separate epochs after reboot, displayed with a 1 s separator. Reboot downtime omitted.')


def presentation(report):
    from servoproject_manual import signed_delta
    rows=[]
    for trial in report.get('trials',[]):
        for hold in trial.get('holds',[]):
            samples=hold.get('rows',[])
            if not samples:continue
            raw=[s['receipt'] for s in samples];motor=[signed_delta(r['motor_unwrapped'],raw[0]['motor_unwrapped'],2**32)*360/16384/345 for r in raw]
            duty=[r['physical_pwm']/10 for r in raw];errors=[math.degrees(s['output_position_rad']-s['commanded_target_rad']) for s in samples]
            rows.append([[trial['condition'],''],['Centre' if hold['at_center'] else 'Side',f"Approach {hold['approach']:+d}"],
                [f'{max(motor)-min(motor):.4f}',''],[str(hold.get('raw_output_span_counts','—')),''],
                [f'{statistics.median(errors):.4f}',''],[f'{max(duty)-min(duty):.1f}','']])
    bare=report['fixture']['type']=='bare'
    return dict(id='lever_load',title='Free-shaft gain confirmation' if bare else 'Lever + weight · gain comparison',state='recorded',
        uid=report['uid'],profile_generation=report['profile_generation'],profile_body_crc32=report['profile_body_crc32'],
        fixture=report['fixture'],plot_artifact=report.get('plot_artifact'),
        facts=[['Fixture','Bare shaft' if bare else f"{report['fixture']['load_mass_g']} g / {report['fixture']['lever_distance_mm']} mm"],
               ['Original profile restored','Yes' if report.get('profile_restore_verified') else 'Not confirmed'],
               *[[t['condition']+' · velocity / inertia / outer',f"{t['gains']['velocity_speed']} / {t['gains']['inertia']:g} / {t['gains']['outer_speed']}"] for t in report.get('trials',[])]],
        trial_report=dict(title='Matched holding windows',columns=['Condition','Hold','Motor / 345 span (°)',
            'Raw output span (counts)','Fused error median (°)','PWM span (%)'],rows=rows,
            note='Motor / 345 includes gear motion and is not actual output travel. Fused error is not independent mechanical accuracy. '+report['assessment']))
