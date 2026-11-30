"""Stationary motor and output measurements under verified torque release."""
import drive_range
import encoder_health
import encoder_positioning as entry


def resolved_rest_gap(previous, row):
    """Check a transport interval during an already released observation of both shafts."""
    delta=drive_range.delta
    keys=("tick","pwm_seq","pwm_tick","applied_pwm","motor_tick","output_tick",
          "motor_sample_count","output_sample_count","motor_errors","output_errors")
    if any(r.get(k) is None or r[k]=="" for r in (previous,row) for k in keys):
        return False
    if not 0 < delta(int(row["tick"]),int(previous["tick"])) <= 270_000:
        return False
    if int(previous["applied_pwm"]) or int(row["applied_pwm"]) or any(
            int(previous[k])!=int(row[k]) for k in ("pwm_seq","pwm_tick")):
        return False
    for axis in ("motor","output"):
        stamp=axis+"_tick"
        counter=axis+"_sample_count"
        errors=axis+"_errors"
        if (int(previous[errors])!=int(row[errors])
                or not 0<delta(int(row[stamp]),int(previous[stamp]))<=270_000
                or delta(int(row[counter]),int(previous[counter]))<=0
                or any(not 0<=delta(int(r["tick"]),int(r[stamp]))<=60_000 for r in (previous,row))):
            return False
    return True


def stationary_window(run,label,detail,noise,previous=None,*,arrival=None):
    # Long coast may need more than one observation; no commands are sent while waiting.
    observations=detail.setdefault("rest_windows",[])
    for attempt in range(1,10):
        rows=encoder_health.rest_frames(run,f"{label}-rest-{attempt}",.42)
        if not rows:
            raise ValueError("No released device samples before calibration.")
        entry.same_release(previous or rows[0],rows)
        if arrival:
            stopped=arrival["released_stop"]["stop_tick"]
            for row in rows:
                if (any(drive_range.delta(row[k],stopped)<=0 for k in ("motor_tick","output_tick"))
                        or abs(drive_range.delta(row["rotor"],arrival["motor_ticks"]))>
                        entry.EXCURSION_COUNTS*drive_range.MOTOR_COUNTS_PER_OUTPUT_COUNT
                        or abs(encoder_health.difference(row["output_raw"],arrival["output_raw"],4096))>entry.EXCURSION_COUNTS):
                    raise ValueError("The released sensors predate the positioning STOP or exceeded its coast allowance.")
        previous=rows[-1]
        band=entry.observed_band(run,rows)
        checks={axis:encoder_health.stationary(rows,axis) for axis in ("motor","output")}
        state=run.arm().read(40,27)
        if len(state)!=27 or state[0] or state[15]!=1 or state[25]:
            raise ValueError("Torque, settings lock or alarm changed during stationary preparation.")
        motor=[drive_range.delta(r["rotor"],rows[0]["rotor"]) for r in rows]
        raw=[drive_range.canonical_output(run,r["output_raw"]) for r in rows]
        ev=dict(motor_span=max(motor)-min(motor),output_span=max(raw)-min(raw),motor_limit=noise,band=band,
                moving=state[26],pending=state[24],start_tick=rows[0]["tick"],end_tick=rows[-1]["tick"])
        observations.append(ev)
        ev['acquisition']=checks
        for axis in checks:
            if checks[axis]["state"]=="fault" and checks[axis].get('issue')!='stale_samples':
                raise ValueError(checks[axis]["reason"])
            ticks=[r[axis+"_tick"] for r in rows]
            ev[axis+"_ms"]=drive_range.delta(ticks[-1],ticks[0])/6000
            ev[axis+"_max_gap_ms"]=max((drive_range.delta(b,a)/6000 for a,b in zip(ticks,ticks[1:])),default=0)
        unobserved=any(max(drive_range.delta(b[k],a[k]) for k in ("tick","motor_tick","output_tick"))>180_000
                       and not resolved_rest_gap(a,b) for a,b in zip(rows,rows[1:]))
        if (any(checks[axis]["state"]!="ok" or ev[axis+"_ms"]<400 for axis in checks) or unobserved
                or ev["motor_span"]>noise or ev["output_span"]>1 or state[24] or state[26]):
            continue
        expected={k:rows[-1][k] for k in ("motor_errors","output_errors")}
        try:
            bracket=drive_range.confirm_quiet_frame(run,label,rows[-1],noise,expected_errors=expected)
        except drive_range.SparseRegisterRead as exc:
            ev["readback_gap"]=str(exc)
            continue
        ev.update(verified=True,register_native=bracket["register_native"],raw_output=rows[-1]["output_raw"],
                  rotor=rows[-1]["rotor"],motor_tick=rows[-1]["motor_tick"],output_tick=rows[-1]["output_tick"],
                  errors=expected,pwm_seq=rows[-1]["pwm_seq"],pwm_tick=rows[-1]["pwm_tick"])
        return rows,[*band,bracket["register_native"],*bracket["canonical"]]
    raise ValueError("Both released shafts must stay still for 400 ms, with fresh readings and no pending motion.")
