"""Append Overview samples off the serial thread; preserve both acquisition clocks."""
import json
import queue
import re
import threading
import time
import uuid
from datetime import datetime, timezone

from angle_reference import command_origin


ACTIVE = ('recording', 'saving')
NAME = re.compile(r'charts-\d{8}T\d{6}Z-[a-f0-9]{8}\.jsonl')


def goal_degrees(overview, reference=None):
    goal = overview.get('goal_position')
    if (overview.get('mode') != 0 or overview.get('torque') != 1 or
            type(goal) is not int or not 0 <= goal < 4096):
        return None
    origin = command_origin(reference) if reference else 0
    assigned = reference.get('angle_degrees', 0) if reference else 0
    return ((goal-origin)*360/4096 + assigned) % 360


def plotted_point(point, frame, reference):
    result = list(point)
    if reference:
        assigned = reference.get('angle_degrees', 0)
        output = reference['counts']*360/4096 if frame == 'servo' else reference.get('sensor_degrees')
        if result[3] is not None and output is not None:
            result[3] += assigned-output
    return result


class Recording:
    def __init__(self, root, metadata, capacity=8192):
        self.root = root
        self.started = time.monotonic()
        self.started_utc = datetime.now(timezone.utc)
        self.name = f'charts-{self.started_utc:%Y%m%dT%H%M%SZ}-{uuid.uuid4().hex[:8]}.jsonl'
        self.path = root/self.name
        self.ids = [dev['id'] for dev in metadata['devices']]
        self.metadata = metadata
        self.pending = queue.Queue(capacity)
        self.stopping = threading.Event()
        self.done = threading.Event()
        self.state, self.reason, self.error = 'recording', '', ''
        self.samples, self.by_id = 0, dict.fromkeys(self.ids, 0)
        self.ended = None
        self.worker = threading.Thread(target=self.write, name='chart-recording', daemon=True)
        self.worker.start()

    def status(self):
        return dict(state=self.state, name=self.name, path=str(self.path), ids=self.ids,
                    started_at=self.started_utc.isoformat(), elapsed_s=max(0, (self.ended or time.monotonic())-self.started),
                    samples=self.samples, samples_by_id=dict(self.by_id), reason=self.reason, error=self.error)

    def append(self, sample):
        if sample['id'] not in self.by_id or self.stopping.is_set():
            return
        try:
            self.pending.put_nowait(sample)
        except queue.Full:
            self.error = 'Recording stopped because disk writing could not keep up. Earlier samples were preserved.'
            self.stop('Writer queue full')

    def stop(self, reason='Stopped by user'):
        if not self.stopping.is_set():
            self.reason, self.state = reason, 'saving'
            self.ended = time.monotonic()
            self.stopping.set()

    def remember(self):
        temporary = self.root/'latest.tmp'
        temporary.write_text(json.dumps(self.status(), ensure_ascii=False), encoding='utf8')
        temporary.replace(self.root/'latest.json')

    def write(self):
        try:
            self.root.mkdir(parents=True, exist_ok=True)
            with self.path.open('x', encoding='utf8', buffering=65536) as stream:
                def emit(value):
                    stream.write(json.dumps(value, ensure_ascii=False, allow_nan=False, separators=(',', ':'))+'\n')
                emit(dict(type='start', format='sts-studio-chart-recording', schema=1,
                          started_at=self.started_utc.isoformat(), **self.metadata))
                stream.flush()
                self.remember()
                flushed = time.monotonic()
                while not self.stopping.is_set() or not self.pending.empty():
                    try:
                        sample = self.pending.get(timeout=.1)
                    except queue.Empty:
                        continue
                    sample['type'] = 'sample'
                    sample['host_elapsed_s'] = sample.pop('received')-self.started
                    sample['plotted_point'] = plotted_point(sample['point'], sample['output_frame'], sample['reference'])
                    feedback = sample.get('overview', {})
                    sent = goal_degrees(feedback, sample['reference']) if sample['output_frame'] == 'servo' else None
                    sample['sent_deg'] = sent
                    sample['target_deg'] = (sent+feedback.get('request_residual_deg', 0)) % 360 if sent is not None else None
                    emit(sample)
                    self.samples += 1
                    self.by_id[sample['id']] += 1
                    if time.monotonic()-flushed >= 1:
                        stream.flush()
                        flushed = time.monotonic()
                footer = self.status()
                footer.update(type='end', state='incomplete' if self.error else 'saved', complete=not bool(self.error))
                emit(footer)
            self.state = 'incomplete' if self.error else 'saved'
        except Exception as exc:
            self.error = f'Recording could not be completed: {exc}'
            self.state = 'failed'
            self.ended = self.ended or time.monotonic()
            self.stopping.set()
        finally:
            try:
                self.remember()
            except OSError:
                pass
            self.done.set()


class Recorder:
    def __init__(self, root):
        self.root, self.current = root, None
        try:
            self.previous = json.loads((root/'latest.json').read_text(encoding='utf8'))
            if not isinstance(self.previous, dict) or not NAME.fullmatch(self.previous.get('name', '')):
                self.previous = {}
            elif self.previous.get('state') in ACTIVE:
                self.previous.update(state='incomplete', error='Studio closed before the recording was finalized. Available samples are retained.')
        except (OSError, ValueError, TypeError):
            self.previous = {}

    def status(self):
        return self.current.status() if self.current else self.previous or dict(state='idle')

    def start(self, metadata):
        if not self.current or self.current.done.is_set():
            self.current = Recording(self.root, metadata)
        return self.status()

    def stop(self, reason='Stopped by user', name=None):
        if self.current and (name is None or name == self.current.name):
            self.current.stop(reason)
        return self.status()

    def append(self, dev, monitor, raw, details, received, reference):
        active = self.current
        if not active or active.stopping.is_set():
            return
        preview = monitor['output_preview']
        trace = preview or monitor['trace']
        if not trace.points:
            return
        point = trace.points[-1]
        frame = 'servo' if preview or monitor['trace'].output_frames[-1] is not None else 'sensor'
        # Only detached, bounded snapshots enter the queue. Serialization and
        # file operations are performed exclusively by the writer thread.
        active.append(dict(id=dev['id'], received=received, capture_id=trace.capture_id,
                           time_basis='host_receipt' if preview else 'device', output_frame=frame,
                           point=point, raw_packet=raw, reference=dict(reference) if reference else None,
                           overview=dict(monitor['overview']), details=dict(details)))

    def download_path(self, name):
        if not isinstance(name, str) or not NAME.fullmatch(name):
            raise ValueError('Invalid recording filename.')
        if self.current and self.current.name == name and not self.current.done.is_set():
            raise ValueError('Stop recording and wait for saving before downloading.')
        return self.root/name

    def close(self):
        self.stop('Studio closed')
        if self.current:
            self.current.worker.join(timeout=5)
