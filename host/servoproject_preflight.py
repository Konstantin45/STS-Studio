"""Released source preparation using Studio's existing exclusive session lock.

These synchronous boundary operations neither ARM nor start a capture worker.
HTTP/motion dispatch is deliberately absent until the live supervisor exists.
"""
from contextlib import contextmanager
from dataclasses import asdict
import hashlib

try:
    from . import device, servoproject_archive as archive, servoproject_image as image, servoproject_slot as slot
    from .servoproject_bootstrap import bootstrap_profile
    from .servoproject_discovery import read_source
    from .servoproject_endpoint import STSProfileEndpoint
except ImportError:
    import device
    import servoproject_archive as archive
    import servoproject_image as image
    import servoproject_slot as slot
    from servoproject_bootstrap import bootstrap_profile
    from servoproject_discovery import read_source
    from servoproject_endpoint import STSProfileEndpoint


@contextmanager
def _owned(session,node,expected_uid):
    if (type(node) is not int or not 0<=node<=253 or not isinstance(expected_uid,str)
            or len(expected_uid)!=24 or len(bytes.fromhex(expected_uid))!=12):
        raise ValueError('Select an addressed servo and its exact physical UID.')
    uid=bytes.fromhex(expected_uid).hex()
    with session.lock:
        run=getattr(session,'calibration_run',None)
        if (session.serial is None or session.selected!=node or session.scanning
                or session.closed.is_set() or session.maintenance.get('state')=='running'
                or (run is not None and run.thread.is_alive())
                or (getattr(session,'updater',None) is not None and session.updater.is_alive())):
            raise ValueError('Source preparation requires the idle selected connection.')
        yield session.serial,uid


def _inspect(port,node,uid,setup_calculator=None):
    discovery=read_source(device.read_registers,port,node)
    if discovery['uid']!=uid or not discovery['source_profile']['available']:
        raise ValueError('The selected UID does not expose the required SP4 profile endpoint.')
    endpoint=STSProfileEndpoint(port,node,uid)
    # Native status positions used here are shared by both applications; no
    # legacy speed/load/current interpretation enters this preparation path.
    control=device.read_registers(port,node,40,38,allow_alarm_status=True)
    if len(control)!=38 or control[0]!=0 or control[25]:
        raise ValueError('Source preparation requires released torque and no native alarm.')
    status,raw,native=archive.snapshot(endpoint,uid)
    if native[5]!=node:
        raise ValueError('Native settings no longer identify the addressed servo.')
    numerical_valid=False;recorded_mask=None;error=None
    if status.valid:
        try:
            body=slot.decode(raw)['body']
            decoded=image.validate_model(body[:4844])
            recorded_mask=decoded['provenance']['stage_mask']
            if len(body)==4892 and setup_calculator is None:
                numerical_valid=None;error='Base model is valid; exact loaded setup verification requires the pinned ARM calculator.'
            else:
                image.validate_model(body,setup_calculator);numerical_valid=True
        except ValueError as reason:
            error=str(reason)  # Unusable old bytes remain archivable/replacable.
    return endpoint,dict(id=node,uid=uid,source_firmware=discovery['source_firmware'],
        source_profile=dict(asdict(status),numerical_valid=numerical_valid,numerical_error=error,
                            recorded_stage_mask=recorded_mask,raw_sha256=hashlib.sha256(raw).hexdigest()),
        native49_hex=native.hex(),native_sha256=hashlib.sha256(native).hexdigest(),
        native_limits=[int.from_bytes(native[9:11],'little'),int.from_bytes(native[11:13],'little')],
        native_pwm_cap=int.from_bytes(control[8:10],'little'),torque=control[0],lock=control[15],alarm=control[25],
        source_calibration=discovery['source_calibration'],state='released_preflight_complete',
        calibration_state='uncalibrated' if recorded_mask==0 or not status.valid else 'not_qualified',
        sensor_health='unmeasured',as5600_configuration='unavailable',cadence='unmeasured',
        accepted_for_hardware=False)


def inspect(session,*,node,expected_uid,setup_calculator=None):
    """Read identity, complete slot, settings and released state; no erase/motion."""
    with _owned(session,node,expected_uid) as (port,uid):
        return _inspect(port,node,uid,setup_calculator)[1]


def prepare_neutral(session,*,node,expected_uid,archives,maximum_velocity,chain_id,
                    output_direction,pwm_invert,native49,application,provisioner,
                    recovery_generation=None,setup_calculator=None):
    """Install one archived, numerically checked, explicitly uncalibrated body.

    Every call is a new explicit full replacement. Nothing retries an uncertain
    erase/write, grants a motion lease or restores old maps/gains. The caller
    supplies native settings and an explicit external whole-image provisioner.
    """
    body,provenance=bootstrap_profile(maximum_velocity=maximum_velocity,chain_id=chain_id,
                                     output_direction=output_direction,pwm_invert=pwm_invert)
    if isinstance(application,image.Application) and application.model_bytes!=len(body):
        if setup_calculator is None:
            raise ValueError('A loaded model requires the pinned ARM setup calculator.')
        setup=setup_calculator(body)
        body+=slot._bytes(setup,48,'loaded setup')
    image.prepare_bundle(application,body,native49=native49,generation=1,setup_calculator=setup_calculator)
    # Build/validate even before acquiring the connection or reading identity.
    with _owned(session,node,expected_uid) as (port,uid):
        endpoint,before=_inspect(port,node,uid,setup_calculator)
        receipt=archive.replace_profile(endpoint,body,expected_uid=uid,archives=archives,
            native49=native49,application=application,provisioner=provisioner,
            recovery_generation=recovery_generation,setup_calculator=setup_calculator)
        return dict(state='prepared_uncalibrated',uid=uid,id=node,preflight=before,
                    bootstrap=provenance,write=receipt,accepted_for_hardware=False,
                    source_calibration=before['source_calibration'])
