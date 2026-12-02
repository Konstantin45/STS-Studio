"""Explicit PV1 helper deployment. No hardware action occurs on import."""
import argparse
from dataclasses import dataclass
import hashlib
import json
from pathlib import Path
import struct
import time

try:
    from . import device, servo_update, servoproject_archive as transactions, servoproject_image as image
    from . import servoproject_slot as slot
    from .servoproject_endpoint import STSProfileEndpoint,APPLICATION_BAUD,require_source_baud
except ImportError:
    import device, servo_update, servoproject_archive as transactions, servoproject_image as image
    import servoproject_slot as slot
    from servoproject_endpoint import STSProfileEndpoint,APPLICATION_BAUD,require_source_baud

PV_STATUS=struct.Struct('<4s12s16s12sBBHIIII')
FLASH_BYTES=32768


def digest(raw):return hashlib.sha256(raw).hexdigest()


def encrypt(raw):
    # Reuse the checked-in firmware encryption tool, never invent another cipher.
    try:
        from firmware.tools.encrypt import encrypt_firmware
    except (ImportError,SystemExit) as error:
        raise ValueError('Firmware encryption requires pycryptodome; install requirements-provisioner.txt.') from error
    return encrypt_firmware(raw)


def read_range(read,start,count):
    chunks=[]
    for offset in range(start,start+count,120):
        size=min(120,start+count-offset);part=read(offset,size)
        if len(part)!=size:raise OSError('Incomplete flash window readback.')
        chunks.append(part)
    return b''.join(chunks)


@dataclass(frozen=True)
class Helper:
    raw: bytes
    encoded: bytes
    manifest: dict

    @classmethod
    def load(cls,directory):
        directory=Path(directory)
        raw=(directory/'provisioner.bin').read_bytes();encoded=(directory/'provisioner.enc').read_bytes()
        manifest=json.loads((directory/'manifest.json').read_text(encoding='utf-8'))
        image.validate_boot(raw)
        if (not 0<len(raw)<=image.APP_BYTES or len(raw)%64 or len(encoded)!=len(raw)
                or manifest['padded_bytes']!=len(raw) or type(manifest['read_only']) is not bool
                or manifest['artifacts']['provisioner.bin']!=digest(raw)
                or manifest['artifacts']['provisioner.enc']!=digest(encoded)
                or encoded!=encrypt(raw) or len(bytes.fromhex(manifest['expected_uid']))!=12
                or len(manifest['expected_uid'])!=24 or len(bytes.fromhex(manifest['build_id']))!=16
                or len(manifest['build_id'])!=32
                or manifest['destination']!=[0x08006400,0x08007800]
                or manifest['bootloader_preserved']!=[0x08007800,0x08008000]):
            raise ValueError('PV1 helper manifest, image or encryption mismatch.')
        return cls(raw,encoded,manifest)

    def bind(self,uid,raw_slot=None,*,probe=False):
        m=self.manifest
        if (m['expected_uid']!=uid or (raw_slot is None)!=m['read_only']
                or m['slot_sha256']!=digest(raw_slot if raw_slot is not None else b'\xff'*5120)
                or (probe and (m.get('preservation_probe') is not True or len(self.raw)!=image.APP_BYTES))):
            raise ValueError('Helper is not bound to this UID, slot or exact-0x6400 read-only probe.')


class PV1:
    def __init__(self,port,uid):
        require_source_baud(port)
        self.port,self.uid=port,uid

    def status(self,helper=None):
        raw=device.read_registers(self.port,1,0xa0,64,allow_alarm_status=True)
        if len(raw)!=64:raise ValueError('Incomplete PV1 identity.')
        magic,uid,build,expected,result,read_only,reserved,wanted,observed,generation,base=PV_STATUS.unpack(raw)
        if (magic!=b'PV1\0' or uid.hex()!=self.uid or expected.hex()!=self.uid or reserved
                or read_only not in (0,1) or result not in range(1,7) or base!=0x08006400):
            raise ValueError('Unexpected PV1 helper identity or layout.')
        if helper and (build.hex()!=helper.manifest['build_id'] or bool(read_only)!=helper.manifest['read_only']):
            raise ValueError('PV1 readback differs from the installed helper artifact.')
        return dict(uid=uid.hex(),build_id=build.hex(),result=result,read_only=bool(read_only),
                    expected_crc32=wanted,observed_crc32=observed,generation=generation)

    def read_flash(self,offset,count):
        if (type(offset) is not int or type(count) is not int or not 1<=count<=120
                or not 0<=offset<=FLASH_BYTES-count):raise ValueError('PV1 flash window is outside the device.')
        device.send_write_ack(self.port,1,0xa1,struct.pack('<HB',offset,count),allow_alarm_status=True)
        raw=device.read_registers(self.port,1,0xa2,count,allow_alarm_status=True)
        if len(raw)!=count:raise OSError('Incomplete PV1 flash readback.')
        return raw


def await_identity(read,timeout=5.0):
    deadline=time.monotonic()+timeout
    while True:
        try:return read()
        except (OSError,ValueError):
            if time.monotonic()>=deadline:raise
            time.sleep(.025)  # Read-only discovery; never retransmit the install.


def transfer_once(port,node,encoded,progress=None):
    try:return servo_update.transfer(port,node,encoded,progress)
    except servo_update.MissingFinalAck:
        return None  # Only subsequent complete readback can resolve this last ACK.


def require_page_witnesses(raw):
    if len(raw)!=slot.SLOT_BYTES or any(raw[offset:offset+1024]==b'\xff'*1024 for offset in range(0,5120,1024)):
        raise ValueError('Preservation evidence needs non-erased bytes in each of the five raw slot pages.')


def load_preservation(path,uid):
    value=json.loads(Path(path).read_text(encoding='utf-8'))
    if value.get('format')!='sp4-loader-preservation-v1' or value.get('uid')!=uid:
        raise ValueError('Explicit physical loader preservation evidence is required for this UID.')
    before=bytes.fromhex(value['before_flash_hex']);after=bytes.fromhex(value['after_flash_hex'])
    transferred=bytes.fromhex(value['transferred_application_hex'])
    probe=value['helper_manifest'];status=value['helper_status']
    if (len(before)!=FLASH_BYTES or len(after)!=FLASH_BYTES or len(transferred)!=image.APP_BYTES
            or value['transport']!='native-uart-500000-64-byte' or value['blocks']!=400
            or digest(before)!=value['before_sha256'] or digest(after)!=value['after_sha256']
            or digest(transferred)!=value['application_sha256'] or after[:image.APP_BYTES]!=transferred
            or before[:image.APP_BYTES]==transferred or before[image.APP_BYTES:]!=after[image.APP_BYTES:]
            or digest(before[image.IMAGE_BYTES:])!=value['loader_sha256']
            or probe['read_only'] is not True or probe['preservation_probe'] is not True
            or probe['expected_uid']!=uid or probe['padded_bytes']!=image.APP_BYTES
            or probe['artifacts']['provisioner.bin']!=digest(transferred)
            or status['read_only'] is not True or status['result']!=1
            or status['uid']!=uid or status['build_id']!=probe['build_id']):
        raise ValueError('Preservation evidence does not prove this loader retains the complete slot/boot region.')
    image.validate_boot(transferred);require_page_witnesses(before[image.APP_BYTES:image.IMAGE_BYTES])
    return value


def probe_preservation(port,helper,uid,path):
    """Explicit destructive probe from an already installed PV1 helper, never an automatic save prerequisite."""
    helper.bind(uid,probe=True)
    connection=PV1(port,uid);connection.status()
    before=read_range(connection.read_flash,0,FLASH_BYTES)
    require_page_witnesses(before[image.APP_BYTES:image.IMAGE_BYTES])
    if before[:image.APP_BYTES]==helper.raw:raise ValueError('Use a different helper image for a meaningful preservation probe.')
    path=Path(path)
    if path.exists():raise FileExistsError(path)
    pending=path.with_suffix(path.suffix+'.pending.json')
    transactions.durable_json(pending,dict(format='sp4-preservation-probe-intent-v1',uid=uid,
        before_flash_hex=before.hex(),before_sha256=digest(before),helper=helper.manifest,phase='before_probe'))
    acknowledged=transfer_once(port,1,helper.encoded)
    port.baudrate=1000000
    status=await_identity(lambda:connection.status(helper))
    if not status['read_only'] or status['result']!=1:raise ValueError('Probe did not boot read-only.')
    after=read_range(connection.read_flash,0,FLASH_BYTES)
    value=dict(format='sp4-loader-preservation-v1',uid=uid,transport='native-uart-500000-64-byte',blocks=400,
        before_flash_hex=before.hex(),after_flash_hex=after.hex(),transferred_application_hex=helper.raw.hex(),
        before_sha256=digest(before),after_sha256=digest(after),application_sha256=digest(helper.raw),
        loader_sha256=digest(before[image.IMAGE_BYTES:]),helper_manifest=helper.manifest,
        helper_status=status,acknowledged_blocks=acknowledged)
    # Check the complete result before publishing a positive proof artifact.
    candidate=path.with_suffix(path.suffix+'.candidate.json')
    transactions.durable_json(candidate,value)
    load_preservation(candidate,uid)
    transactions.durable_json(path,value)
    return value


class PV1Provisioner:
    def __init__(self,endpoint,helper,preservation,*,progress=None,setup_calculator=None):
        self.endpoint,self.helper,self.preservation=endpoint,helper,preservation
        self.progress=progress
        self.setup_calculator=setup_calculator

    def install(self,bundle,*,expected_uid,archive:dict):
        decoded=slot.decode(bundle.raw_slot)
        image.prepare_bundle(bundle.application,decoded['body'],native49=decoded['native49'],
                             generation=decoded['generation'],setup_calculator=self.setup_calculator)
        self.helper.bind(expected_uid,bundle.raw_slot)
        proof=load_preservation(self.preservation,expected_uid)
        encoded=encrypt(bundle.application.padded)
        # The only accepted application extent is exactly400 native64-byte blocks.
        if len(encoded)!=image.APP_BYTES:raise ValueError('Encoded application has the wrong extent.')
        saved_path=Path(archive['path']);saved_bytes=saved_path.read_bytes()
        if digest(saved_bytes)!=archive['sha256']:raise ValueError('Before-archive receipt failed disk readback.')
        saved=json.loads(saved_bytes)
        if saved.get('format')!='sp4-pc-archive-v1' or saved['status']['uid']!=expected_uid:
            raise ValueError('An archive for this physical source device is required.')
        endpoint=self.endpoint;endpoint.assert_released()
        if (endpoint.identity()['uid']!=expected_uid
                or endpoint.read_application().hex()!=saved['application_hex']
                or read_range(endpoint.read,0,slot.SLOT_BYTES).hex()!=saved['raw_hex']
                or endpoint.native_settings().hex()!=saved['native49_hex']):
            raise ValueError('Current application/slot/settings no longer match the before-archive.')
        boot=read_range(endpoint.read_flash,image.IMAGE_BYTES,FLASH_BYTES-image.IMAGE_BYTES)
        if digest(boot)!=proof['loader_sha256']:raise ValueError('Resident loader differs from the preservation evidence.')
        state=dict(format='sp4-pv1-install-v1',uid=expected_uid,before_archive=archive,helper=self.helper.manifest,
                   preservation_sha256=digest(Path(self.preservation).read_bytes()),boot_hex=boot.hex(),
                   boot_sha256=digest(boot),image_sha256=bundle.sha256,phase='helper_pending')
        journal=saved_path.with_suffix('.pv1.json')
        def save(phase):
            state['phase']=phase
            transactions.durable_json(journal,state)
        save('helper_pending')
        port=endpoint.port
        try:
            state['helper_acknowledged_blocks']=transfer_once(port,endpoint.node,self.helper.encoded,self.progress)
            save('helper_transferred')
            port.baudrate=1000000
            helper=PV1(port,expected_uid)
            status=await_identity(lambda:helper.status(self.helper))
            wanted_crc=struct.unpack_from('<I',bundle.raw_slot,slot.CRC_OFFSET)[0]
            generation=slot.decode(bundle.raw_slot)['generation']
            if (status['read_only'] or status['result'] not in (4,5) or status['generation']!=generation
                    or status['expected_crc32']!=wanted_crc or status['observed_crc32']!=wanted_crc
                    or read_range(helper.read_flash,0,len(self.helper.raw))!=self.helper.raw
                    or read_range(helper.read_flash,image.APP_BYTES,slot.SLOT_BYTES)!=bundle.raw_slot
                    or read_range(helper.read_flash,image.IMAGE_BYTES,len(boot))!=boot):
                raise ValueError('Helper application, committed slot or bootloader readback differs.')
            save('main_pending')
            state['main_acknowledged_blocks']=transfer_once(port,1,encoded,self.progress)
            save('main_transferred')
            native=slot.decode(bundle.raw_slot)['native49'];port.baudrate=APPLICATION_BAUD
            installed=STSProfileEndpoint(port,native[5],expected_uid)
            identity=await_identity(installed.identity)
            if (identity['build_id']!=bundle.application.build_id
                    or installed.read_application()!=bundle.application.padded
                    or read_range(installed.read,0,slot.SLOT_BYTES)!=bundle.raw_slot
                    or read_range(installed.read_flash,image.IMAGE_BYTES,len(boot))!=boot):
                raise ValueError('Final application/slot/boot readback differs; no install was replayed.')
            installed.assert_released();save('verified_complete')
            return installed
        except Exception as error:
            state['error']=transactions.error_record(error)
            try:save('interrupted_'+state['phase'])
            except Exception as journal_error:
                error.add_note('Could not record interrupted PV1 install: '+repr(journal_error))
            raise


def main(argv=None):
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port',required=True);parser.add_argument('--uid',required=True)
    parser.add_argument('--baud',type=int,choices=(APPLICATION_BAUD,),default=APPLICATION_BAUD,
                        help='Fixed source/helper application baud; loader transfer still uses 500000')
    parser.add_argument('--isolated',action='store_true',required=True,help='Confirm only the intended servo is connected')
    sub=parser.add_subparsers(dest='command',required=True)
    dump=sub.add_parser('dump-helper');dump.add_argument('output',type=Path)
    probe=sub.add_parser('probe-preservation');probe.add_argument('--helper',type=Path,required=True);probe.add_argument('output',type=Path)
    save=sub.add_parser('save');save.add_argument('--node',type=int,required=True)
    save.add_argument('--helper',type=Path,required=True);save.add_argument('--preservation',type=Path,required=True)
    save.add_argument('--application',type=Path,required=True);save.add_argument('--build-id',required=True)
    save.add_argument('--model-bytes',type=int,choices=slot.MODEL_BYTES,required=True)
    save.add_argument('--slot',type=Path,required=True);save.add_argument('--archives',type=Path,required=True)
    save.add_argument('--recover-invalid',action='store_true');save.add_argument('--setup-calculator',type=Path)
    args=parser.parse_args(argv)
    uid=bytes.fromhex(args.uid)
    if len(uid)!=12 or len(args.uid)!=24:parser.error('UID must contain exactly24 hex characters')
    uid=uid.hex();helper=None;calculator=None
    if args.command!='dump-helper':helper=Helper.load(args.helper)
    if args.command=='probe-preservation':helper.bind(uid,probe=True)
    if args.command=='save':
        decoded=slot.decode(args.slot.read_bytes())
        app=image.Application(args.application.read_bytes(),args.build_id,args.model_bytes)
        if args.setup_calculator:
            try:from .servoproject_setup import calculator as load_calculator
            except ImportError:from servoproject_setup import calculator as load_calculator
            calculator=load_calculator(args.setup_calculator)
        bundle=image.prepare_bundle(app,decoded['body'],native49=decoded['native49'],
                                    generation=decoded['generation'],setup_calculator=calculator)
        helper.bind(uid,bundle.raw_slot);load_preservation(args.preservation,uid)
        archives=transactions.ArchiveStore(args.archives)
        if not 0<=args.node<=253:parser.error('Choose an addressed node0..253')
    port=device.open_port(args.port,args.baud)
    try:
        if args.command=='dump-helper':
            if args.output.exists():raise FileExistsError(args.output)
            connection=PV1(port,uid);status=connection.status()
            raw=read_range(connection.read_flash,0,FLASH_BYTES)
            transactions.durable_json(args.output,dict(format='pv1-flash-dump-v1',uid=uid,status=status,
                flash_hex=raw.hex(),sha256=digest(raw)))
            result=dict(path=str(args.output),sha256=digest(raw))
        elif args.command=='probe-preservation':
            proof=probe_preservation(port,helper,uid,args.output)
            result=dict(path=str(args.output),loader_sha256=proof['loader_sha256'])
        else:
            endpoint=STSProfileEndpoint(port,args.node,uid)
            provisioner=PV1Provisioner(endpoint,helper,args.preservation,setup_calculator=calculator)
            result=transactions.replace_profile(endpoint,decoded['body'],native49=decoded['native49'],application=app,
                provisioner=provisioner,expected_uid=uid,archives=archives,setup_calculator=calculator,
                recovery_generation=decoded['generation'] if args.recover_invalid else None)
        print(json.dumps(result,indent=2))
        return result
    finally:port.close()


if __name__=='__main__':main()
