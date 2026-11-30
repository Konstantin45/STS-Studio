"""Make room for the first direct encoder pulse on the unloaded board-1 servo."""
import struct

import device
import drive_range
import encoder_health
from bare_sweep import verify_released_rest
from calibration.analysis import LOW_RATE_PLANNER_BUILDS
from calibration_motion import Motion
from encoder_direct import EXCURSION_COUNTS, checked_output


LABEL="encoder-prepare-position"
RESERVE=EXCURSION_COUNTS+1  # Include either adjacent AS code at the next independent ARM.


def observed_band(run,rows):
    positions=[checked_output(run,row) for row in rows]
    return [min(min(positions),min(r["native"] for r in rows)),
            max(max(positions),max(r["native"] for r in rows))]


def quiet_handoff(run,tail,quiet,noise):
    previous=tail[-1]
    same_release(previous,quiet)
    drive_range.start_evidence(quiet,noise)
    drive_range.released_position(quiet)
    # Each passive capture has its own R56 origin. Only the saved AS frame
    # measures continuous motion across captures; the two local bounds stay enforced.
    raw_positions=[checked_output(run,r) for r in (*tail,*quiet)]
    if (max(abs(drive_range.delta(r["rotor"],previous["rotor"])) for r in quiet)>noise
            or max(raw_positions)-min(raw_positions)>1):
        raise ValueError("The released shaft changed position before the inward preparation.")


def same_release(first,rows):
    previous=first
    for row in rows:
        if (row["applied_pwm"] or row["pwm_tick"]!=first["pwm_tick"] or row["pwm_seq"]!=first["pwm_seq"]
                or any(row[k]!=first[k] for k in ("motor_errors","output_errors"))
                or row["motor_raw"]!=row["rotor"]%16384):
            raise ValueError("PWM, encoder phase or acquisition errors changed during released encoder positioning.")
        if drive_range.delta(row["tick"],previous["tick"])<0:
            raise ValueError("Device clock restarted during released encoder positioning.")
        for axis,key in (("motor","rotor"),("output","output_raw")):
            clock,count=axis+"_tick",axis+"_sample_count"
            dt=drive_range.delta(row[clock],previous[clock])
            dn=drive_range.delta(row[count],previous[count])
            if dt<0 or dn<0 or (dt==0)!=(dn==0) or (dt==0 and row[key]!=previous[key]):
                raise ValueError(f"The {axis} clock or sample counter changed inconsistently during positioning.")
        previous=row


def known_position_planner(run):
    ident=run.metrics.get("rotor_firmware_identity",{})
    return (ident.get("build_id") in LOW_RATE_PLANNER_BUILDS and ident.get("id")==run.node
            and ident.get("run_id")==run.id and ident.get("uid")==run.uid and
            [ident.get(k) for k in ("board","motor","output","timed","clock")]==[1,1,2,2,device.TICK_HZ])


class EntryMotion(Motion):
    # The preparatory command ends at the first evidenced inward arrival.
    # Final rest is measured after STOP; a PID target error has no role here.
    release_on_entry=True

    def observe(self,row):
        position=checked_output(self.run,row)
        if self.start is None:
            drive_range.checked_direct_start(self.run,self,self.quiet,row,self.noise,self.segment,
                                            expected_errors=self.expected_errors)
            self.detail["armed_start"]=self.run.metrics["last_pwm_start_check"].copy()
            if struct.unpack_from("<HH",self.last_guard_ack[0],28)!=(self.run.lo,self.run.hi):
                raise ValueError("The positioning lease did not confirm the prepared travel limits.")
            self.start=row
            self.base=position
            self.direction=1 if self.target>position else -1
            self.detail["direction"]=self.direction
        rotor=drive_range.delta(row["rotor"],self.start["rotor"])/drive_range.MOTOR_COUNTS_PER_OUTPUT_COUNT
        if (row["rotor"]%16384!=row["motor_raw"] or not self.run.lo<=self.base+rotor<=self.run.hi
                or self.direction*rotor < -1 or self.direction*(position-self.base)<-1):
            raise ValueError("A shaft moved outward or exceeded the approved travel during inward positioning.")
        pwm=abs(row["applied_pwm"])
        if pwm>self.ceiling:
            raise ValueError("Measured PWM exceeded the encoder positioning limit.")
        self.detail["peak_pwm"]=max(self.detail.get("peak_pwm",0),pwm)
        if pwm<self.ceiling:
            self.at_limit=None
        elif self.at_limit is None:
            self.at_limit=row
        elif drive_range.delta(row["tick"],self.at_limit["tick"])>=900_000:
            old=self.at_limit
            if (self.direction*(position-checked_output(self.run,old))<2 or
                    self.direction*drive_range.delta(row["rotor"],old["rotor"])<drive_range.MOTOR_COUNTS_PER_OUTPUT_COUNT or
                    any(drive_range.delta(row[k],old[k])<840_000 for k in ("motor_tick","output_tick"))):
                raise ValueError("The positioning drive stayed at its effort limit for 150 ms without "
                                 "resolved inward progress on both encoders.")
            self.at_limit=row

    def settled(self,rows,goal):
        self.settle_failure="Both shafts did not move inward into the usable encoder start area."
        if len(rows)<2:
            return False
        a,b=rows[-2:]
        if any(not 0<drive_range.delta(b[k],a[k])<=180_000 for k in ("motor_tick","output_tick")):
            return False
        for row in (a,b):
            pos=checked_output(self.run,row)
            rotor=drive_range.delta(row["rotor"],self.start["rotor"])/drive_range.MOTOR_COUNTS_PER_OUTPUT_COUNT
            points=(pos,row["native"],self.base+rotor)
            if (self.direction*(pos-self.base)<2 or self.direction*rotor<1
                    or min(points)<self.entry_area[0] or max(points)>self.entry_area[1]):
                return False
        self.endpoint=dict(tick=b["tick"],bracket_ticks=0,lease_native=b["native"],output_raw=b["output_raw"],motor_ticks=b["rotor"])
        return True


def prepare(run,report,frames):
    """At most one profile-verified POSITION lease, wholly outside the direct measurement."""
    detail=report["positioning"]=dict(state="checking",approved_counts=[run.lo,run.hi],required_reserve_counts=RESERVE)
    same_release(frames[0],frames)
    end=frames[-1]["tick"]
    tail=[r for r in frames if 0<=drive_range.delta(end,r["tick"])<=600_000]
    band=observed_band(run,tail)
    detail.update(released_counts=band,initial_motor_ticks=frames[-1]["rotor"],initial_output_raw=frames[-1]["output_raw"])
    if min(band[0]-run.lo,run.hi-band[1])>=RESERVE:
        detail["state"]="already_in_range"
        return None
    if not known_position_planner(run):
        raise ValueError("Inward positioning requires a verified build supporting low-speed guarded moves. "
                         "Release the shaft inside the approved encoder start area before retrying.")
    if not run.lo+RESERVE<=run.center<=run.hi-RESERVE or run.hi-run.lo>256:
        raise ValueError("The approved local travel has no usable inward encoder positioning target.")
    if not run.session.devices[run.node].get("as5600_diagnostics") or report["sensors"]["output"].get("status",0)&0x38!=0x20:
        raise ValueError("Inward positioning needs a fresh AS5600 magnet and field check.")
    detail["field_before"]={k:report["sensors"]["output"][k] for k in ("status","agc","magnitude","conf")}
    initial=frames[-1]
    setup=run.measurement_setup
    if (not setup or setup["label"]!="encoder_positioning" or setup["base"]!=setup["payload"]
            or setup["direct_pwm_only"] or run.tx is not None):
        raise ValueError("Inward positioning needs its own verified saved-profile lease.")
    start=checked_output(run,initial)
    goal=start+max(-32,min(32,run.center-start))
    detail.update(goal_counts=goal,pwm_ceiling=min(run.cap,60),generation=setup["generation"],crc32=setup["crc32"])
    run.progress("encoders",0,3,"Moving the unloaded shaft inward to make room for both encoder directions")
    half_arc=min(run.center-run.lo,run.hi-run.center)
    margin=max(RESERVE,min(2*EXCURSION_COUNTS,half_arc//2))
    detail["positioning_reserve_counts"]=margin
    return position_leg(run,detail,tail,goal,(run.lo+margin,run.hi-margin),LABEL,drive_range.start_noise_limit(run.metrics))


def position_leg(run,detail,tail,goal,area,label,noise,*,settling_extension_s=0):
    """One inward command with a verified release and quiet rest at the achieved position."""
    if not run.lo<=area[0]<=goal<=area[1]<=run.hi or run.hi-run.lo>256:
        raise ValueError("The next positioning area or goal is outside the bounded lease.")
    original_cap=run.cap
    setup=run.measurement_setup
    expected={k:tail[-1][k] for k in ("motor_errors","output_errors")}
    try:
        quiet=encoder_health.rest_frames(run,label+"-start",.12)
        quiet_handoff(run,tail,quiet,noise)
        quiet[-1]["native_bracket"]=drive_range.confirm_quiet_frame(run,label,quiet[-1],noise,expected_errors=expected)
        run.cap=detail["pwm_ceiling"]
        guard=EntryMotion(run,run.stream)
        guard.detail,guard.quiet,guard.noise=detail,quiet,noise
        guard.start=guard.at_limit=None
        guard.entry_area,guard.target,guard.expected_errors=area,goal,expected
        guard.ceiling=min(run.cap,10*setup["base"][5]) if setup["base"][1] else run.cap
        with guard:
            guard.errors=expected
            guard.move(goal,32,label,guard.observe,settling_extension_s=settling_extension_s)
        detail["arrival"]=guard.endpoint
        stopped=verify_released_rest(guard,guard.endpoint,label,coast_limit=EXCURSION_COUNTS,
                                     observe=lambda _,row:guard.observe(row))
        detail["state"]="released"
        return stopped[-1]
    finally:
        run.cap=original_cap


def new_reference(run,report,stopped):
    detail=report["positioning"]
    frames=encoder_health.checked_rest(run,report,"encoder-health-rest-after-position",recovery=stopped)
    same_release(stopped,frames)
    noise=drive_range.start_noise_limit(run.metrics)
    if (not 0<drive_range.delta(frames[0]["tick"],stopped["tick"])<=device.TICK_HZ
            or any(abs(drive_range.delta(r["rotor"],stopped["rotor"]))>noise
                   or abs(checked_output(run,r)-checked_output(run,stopped))>1 for r in frames)):
        raise ValueError("The verified released pose changed before the new encoder baseline.")
    arrival=detail["arrival"]
    if any(abs(drive_range.delta(r["rotor"],arrival["motor_ticks"]))>
           EXCURSION_COUNTS*drive_range.MOTOR_COUNTS_PER_OUTPUT_COUNT
           or abs(encoder_health.difference(r["output_raw"],stopped["output_raw"],4096)
                  +stopped["native"]-arrival["lease_native"])>EXCURSION_COUNTS for r in frames):
        raise ValueError("The shaft exceeded its coast allowance after the positioning stop.")
    band=observed_band(run,frames)
    last=frames[-1]
    bracket=drive_range.confirm_quiet_frame(run,LABEL+"-end",last,noise,
                                           expected_errors={k:stopped[k] for k in ("motor_errors","output_errors")})
    positions=[*band,bracket["register_native"],*bracket["canonical"]]
    if min(min(positions)-run.lo,run.hi-max(positions))<RESERVE:
        raise ValueError(f"Released encoder start {min(positions)} to {max(positions)} lacks {RESERVE} counts of reserve.")
    encoder_health.check_magnet(run,report)
    detail.update(state="verified",final_counts=band,register_native=bracket["register_native"],
                  final_motor_ticks=last["rotor"],final_output_raw=last["output_raw"],final_tick=last["tick"],
                  baseline_samples=len(frames),final_frame=bracket)
    return frames
