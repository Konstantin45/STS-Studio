"""Motor-referenced bare-shaft travel, followed by a measured torque-off stop."""
import json
import struct
import time

import device
from calibration_motion import Motion
from drive_range import delta, start_noise_limit
from guided_calibration import record_recovery
from loaded_output_sweep import LoadedOutputSweep, MOTOR_TICKS_PER_OUTPUT_COUNT


def verify_released_rest(guard, endpoint, label, *, pulse_status=None, coast_limit=2, initial=(), observe=None, stage="encoders"):
    from released_condition import resolved_rest_gap
    status=guard.release_receipt if pulse_status is None else pulse_status
    reason=1 if pulse_status is None else 2
    if (not status or len(status)!=32 or status[:4]!=b"SM\1\0" or struct.unpack_from("<IH",status,4)!=(guard.token,guard.seq)
            or status[10:12]!=bytes((4,reason))):
        raise ValueError("Bare-shaft rest requires the verified stop of the original lease.")
    motor_limit=start_noise_limit(guard.run.metrics)
    proof=endpoint["released_stop"]=dict(motor_rest_limit=motor_limit,coast_output_limit=coast_limit,
                                         coast_motor_limit=coast_limit*MOTOR_TICKS_PER_OUTPUT_COUNT)
    deadline=time.monotonic()+3
    tail=[]
    pwm=None
    previous=None
    stop=int.from_bytes(status[24:28],"little")
    bracket=(endpoint["tick"]+endpoint["bracket_ticks"])&device.MASK if pulse_status is None else stop
    proof.update(stop_tick=stop,arrival_tick=bracket,token=guard.token,sequence=guard.seq,rest_window_restarts=0)
    proof["arrival_to_stop_ms"]=delta(stop,bracket)/6000
    if not 0<=delta(stop,bracket)<=300_000:
        raise ValueError("The explicit stop was not within 50 ms of the verified motor arrival.")
    pending=iter(initial)
    while time.monotonic()<deadline:
        row=next(pending,None)
        if row is None:row=guard.sample(label+"-release","",0)
        if observe is not None:observe(guard,row)
        elapsed=delta(row["tick"],stop)
        if not 0<=elapsed<=3*device.TICK_HZ:
            break
        if previous is None:
            proof["stop_to_first_sample_ms"]=elapsed/6000
            if elapsed>300_000:
                raise ValueError("The bare-shaft stop was not observed within 50 ms of release.")
        if row["applied_pwm"] or (pwm is not None and pwm!=(row["pwm_seq"],row["pwm_tick"])):
            raise ValueError("PWM changed after releasing the bare-shaft leg.")
        pwm=row["pwm_seq"],row["pwm_tick"]
        ticks=row["motor_tick"],row["output_tick"]
        if (delta(row["tick"],bracket)<=0 or
                any(not 0<=delta(row["tick"],axis)<=60_000 for axis in ticks)):
            raise ValueError("Stale encoder observation after releasing the bare-shaft leg.")
        if previous is not None:
            gaps=[delta(t,previous[key]) for t,key in zip(ticks,("motor_tick","output_tick"))]
            if min(gaps)<0:
                raise ValueError("Encoder clock reversed after releasing the bare-shaft leg.")
            proof["max_sample_gap_ms"]=max(proof.get("max_sample_gap_ms",0),max(gaps)/6000)
            if max(gaps)>90_000:
                if resolved_rest_gap(previous,row):
                    proof["resolved_intervals"]=proof.get("resolved_intervals",0)+1
                else:
                    tail.clear()
                    proof["rest_window_restarts"]+=1
                    proof["max_unresolved_gap_ms"]=max(proof.get("max_unresolved_gap_ms",0),max(gaps)/6000)
        previous=row
        output_travel=abs(row["native"]-endpoint["lease_native"])
        motor_travel=abs(delta(row["rotor"],endpoint["motor_ticks"]))
        proof.update(peak_coast_output=max(output_travel,proof.get("peak_coast_output",0)),
                     peak_coast_motor=max(motor_travel,proof.get("peak_coast_motor",0)))
        if output_travel>coast_limit or motor_travel>coast_limit*MOTOR_TICKS_PER_OUTPUT_COUNT:
            raise ValueError(f"The released shaft coasted outside its {coast_limit}-count travel allowance.")
        if min(delta(axis,stop) for axis in ticks)<0:
            continue  # A fresh packet can still contain the last acquisition before STOP.
        if "stop_to_first_pair_ms" not in proof:
            proof["stop_to_first_pair_ms"]=max(delta(axis,stop) for axis in ticks)/6000
            if proof["stop_to_first_pair_ms"]>50:
                raise ValueError("The first post-STOP encoder pair arrived more than 50 ms after release.")
        tail.append(row)
        tail=[r for r in tail if 0<=delta(row["tick"],r["tick"])<=1_200_000]
        motor=[delta(r["rotor"],tail[0]["rotor"]) for r in tail]
        output=[r["native"] for r in tail]
        duration=min(delta(tick,tail[0][axis]) for tick,axis in zip(ticks,("motor_tick","output_tick")))
        distinct=min(len({r[axis] for r in tail}) for axis in ("motor_tick","output_tick"))
        proof.update(motor_span=max(motor)-min(motor),output_span=max(output)-min(output),
                     window_ms=duration/6000,distinct_samples=distinct)
        if distinct>=5 and duration>=900_000 and proof["motor_span"]<=motor_limit and proof["output_span"]<=1:
            if guard.read(40,1)!=b"\0":
                raise ValueError("Torque was enabled during the bare-shaft stop check.")
            proof["stop_to_rest_ms"]=elapsed/6000
            if proof["rest_window_restarts"]:
                record_recovery(guard.run.metrics,stage,
                    f"{label}: an encoder interval of {proof['max_unresolved_gap_ms']:.1f} ms lacked continuous released observations.",
                    f"A fresh {duration/6000:.0f} ms window confirmed both shafts at rest with torque off.")
            return tail
    raise ValueError("Both released shafts did not demonstrate 150 ms of rest within three seconds.")


class BareSweep(LoadedOutputSweep):
    defer_sample_archive = True
    # Read the bias override along with token, sequence and state in one A5.
    position_status_size = 33
    next_start = None
    record_rotor = False
    stage = "rotor"

    def __enter__(self):
        if self.run.fixture!="bare":
            raise ValueError("A bare-shaft sweep requires the unloaded fixture.")
        self.endpoint=None
        return super().__enter__()

    def move(self,goal,speed,label,observe=None,*,settling_extension_s=0):
        if self.endpoint is not None:
            raise ValueError("Each bare-shaft leg needs a separate released lease.")
        self.leg=label
        self.launch=None
        def sample(row):
            if self.launch is None:
                self.launch=(row["native"],row["rotor"])
            if observe:
                observe(row)
        return Motion.move(self,goal,speed,label,sample,settling_extension_s=settling_extension_s)

    def _arrival_tracking(self):
        if self.next_start is None:
            return super()._arrival_tracking()
        proof=self.endpoint
        lo,hi=self.next_start
        goal=proof["goal"]
        if not self.run.lo<=lo<=goal<=hi<=self.run.hi:
            raise ValueError("The next start area is outside the armed range.")
        origin,motor_origin=self.launch
        output=proof["lease_native"]-origin
        motor=delta(proof["motor_ticks"],motor_origin)
        scale=MOTOR_TICKS_PER_OUTPUT_COUNT
        motor_position=goal-proof["motor_error"]/scale
        proof.update(next_start_counts=[lo,hi],start_output=origin,start_motor=motor_origin,
                     output_travel_counts=output,motor_travel_ticks=motor,
                     motor_position_from_planner=motor_position)
        if not lo<=proof["lease_native"]<=hi or not lo<=proof["present"]<=hi:
            return self._reject(f"The measured output must reach the next start area ({lo}–{hi} counts).")
        if not self.run.lo<=motor_position<=self.run.hi:
            return self._reject("Motor tracking fell outside the armed path.")
        direction=(goal>origin)-(goal<origin)
        if self.record_rotor:
            # One full MT6701 turn and the >3 native counts removed at both ends.
            if direction*output<20 or direction*motor<16384+8*scale:
                return self._reject("The rotor leg needs a measured full motor turn between the end margins.")
        if not lo<=origin<=hi:
            if direction*output<=0 or direction*motor<=0:
                return self._reject("The two shafts did not advance towards the next start area.")
        # Retain the established 345:1 geometry bounds, allowing one AS5600
        # count of uncertainty at each end. Sub-code repositioning can be quiet.
        size=abs(output)
        if (abs(motor)>1.40*(size+2)*scale or
                (size>=2 and motor*(1 if output>0 else -1)<.60*(size-2)*scale)):
            return self._reject("Motor and output travel disagree with the measured gear ratio.")
        return True

    def _arrival_motion(self,window,positions,travel):
        # The planner, motor tracking, saturation, health, independent clocks
        # and physical limits have already passed the common sweep checks.
        span=self.endpoint["motor_span"]
        out=self.endpoint["output_span"]
        path=sum(abs(b-a) for a,b in zip(travel,travel[1:]))
        backwards=(path-abs(travel[-1]-travel[0]))//2
        self.endpoint.update(reverse_motor_travel=backwards,peak_abs_pwm=max(abs(r["applied_pwm"]) for r in window))
        scale=MOTOR_TICKS_PER_OUTPUT_COUNT
        if self.endpoint["peak_abs_pwm"]>=self.run.cap:
            return self._reject("Drive reached the lease ceiling during arrival.","effort_saturation")
        if out>2 or span>2*scale or backwards>scale:
            return self._reject(f"Motion at arrival spans {out} output counts and {span} motor ticks, "
                                f"with {backwards} motor ticks of reversal.","shaft_motion")
        self.endpoint.update(arrived=True,accepted=False,reason="Awaiting measured torque-off stop.")
        return True

    def _released_rest(self):
        tail=verify_released_rest(self,self.endpoint,self.leg,stage=self.stage)
        if self.next_start is not None:
            lo,hi=self.next_start
            native=self.read(56,2)
            if len(native)!=2:
                raise ValueError("Missing released native output position.")
            pos=int.from_bytes(native,"little")
            self.endpoint["released_native"]=pos
            if not lo<=pos<=hi or any(not lo<=row["native"]<=hi for row in tail):
                raise ValueError(f"The released shaft is outside the next start area ({lo}–{hi} counts).")
        return tail

    def __exit__(self,*exc):
        try:
            super().__exit__(*exc)
            if exc[0] is None and self.endpoint is not None:
                if not self.endpoint.get("arrived"):
                    raise ValueError("Bare-shaft arrival was not confirmed.")
                self._released_rest()
                self.endpoint.update(accepted=True,reason="Planner arrival and torque-off stop verified.")
        except Exception as error:
            from acquisition_recovery import AcquisitionInterrupted
            receipt=self.release_receipt
            # The normal Motion exit already released this lease. A sensor
            # fault in the following rest window still discards the whole leg;
            # carry its existing STOP into the separate recovery barrier.
            if (isinstance(error,AcquisitionInterrupted) and error.release_proof is None
                    and receipt and len(receipt)==32 and receipt[:4]==b"SM\1\0" and receipt[10]==4
                    and struct.unpack_from("<IH",receipt,4)==(self.token,self.seq)):
                error.release_proof=receipt
            if self.endpoint is not None:
                self.endpoint.update(accepted=False,error=str(error))
            raise
        finally:
            self.flush_samples()
            if self.endpoint is not None:
                if exc[1] is not None:
                    self.endpoint.update(accepted=False,error=str(exc[1]))
                self.endpoint.update(segment=self.leg)
                self.run.metrics["last_sweep_endpoint"]=self.endpoint
                with (self.run.directory/"sweep-endpoints.jsonl").open("a",encoding="utf8") as stream:
                    stream.write(json.dumps(self.endpoint)+"\n")
