"""Immutable plot files produced by an offline analysis PROCESS, not a bus owner.

Only the small reference enters wizard state. HTTP serves the already serialized
bytes and never dispatches a hardware command or decodes the large JSON tree.
"""
import hashlib
import json
import os
from pathlib import Path
import re
import tempfile


MAX_BYTES = 64 * 1024 * 1024
STAGES = {'drive', 'rotor', 'output_map', 'returns', 'fixed_output', 'lever_load', 'stop_contact'}


def artifact_root():
    base = os.environ.get('STS_STUDIO_HOME') or os.environ.get('LOCALAPPDATA') or Path.home()/'.local'/'share'
    return Path(base)/'sts-studio'/'source-plots'


def _hex(value, count):
    return isinstance(value, str) and re.fullmatch('[0-9a-f]{'+str(count)+'}', value) is not None


def reference(stage, item):
    """Validate only bounded identity metadata; never open or project plot data."""
    if (not isinstance(item, dict) or item.get('kind') != 'source_plot_artifact'
            or item.get('schema') != 1 or stage not in STAGES or item.get('stage') != stage
            or not _hex(item.get('id'), 64) or not _hex(item.get('uid'), 24)
            or not _hex(item.get('run_id'), 32) or type(item.get('plot_count')) is not int
            or not 1 <= item['plot_count'] <= 32):
        return None
    return {key: item[key] for key in ('kind', 'schema', 'id', 'uid', 'run_id', 'stage', 'plot_count')}


def _path(root, identity):
    if not _hex(identity, 64): raise ValueError('Invalid plot artifact ID.')
    root = Path(root).resolve()
    path = root/(identity+'.json')
    if path.resolve().parent != root: raise ValueError('Plot artifact escapes its storage directory.')
    return path


def read_bytes(identity, *, root=None):
    """The authenticated HTTP route uses this, outside the hardware command queue."""
    path = _path(root or artifact_root(), identity)
    if not 0 < path.stat().st_size <= MAX_BYTES: raise ValueError('Invalid plot artifact size.')
    with path.open('rb') as stream:
        body = stream.read(MAX_BYTES+1)
    if len(body) > MAX_BYTES or hashlib.sha256(body).hexdigest() != identity:
        raise ValueError('Plot artifact hash does not match.')
    return body


def publish(bundle, *, uid, run_id, stage, root=None):
    """Run after capture in an analysis process. Returns a small stage reference.

    JSON encoding can hold the Python GIL for hundreds of milliseconds. Moving
    this function to another thread in a process that renews motion leases is
    insufficient; use the offline CLI or a separate analysis process.
    """
    try:
        from .servoproject_plots import stage_plots
    except ImportError:
        from servoproject_plots import stage_plots
    if not _hex(uid, 24) or not _hex(run_id, 32) or stage not in STAGES:
        raise ValueError('Bind plots to a physical UID, run and source stage.')
    plots = stage_plots(stage, bundle)
    if not plots: raise ValueError('No matching source plots to publish.')
    payload = dict(schema=1, uid=uid, run_id=run_id, stage=stage, plots=plots)
    body = json.dumps(payload, ensure_ascii=False, separators=(',', ':'), allow_nan=False).encode('utf-8')
    if len(body) > MAX_BYTES: raise ValueError('Plot artifact exceeds the delivery limit.')
    identity = hashlib.sha256(body).hexdigest()
    root = Path(root or artifact_root()); root.mkdir(parents=True, exist_ok=True)
    destination = _path(root, identity)
    if destination.exists():
        if read_bytes(identity, root=root) != body: raise ValueError('Conflicting immutable plot artifact.')
    else:
        descriptor, temporary = tempfile.mkstemp(prefix='.plot-', suffix='.tmp', dir=root)
        try:
            with os.fdopen(descriptor, 'wb') as stream:
                stream.write(body); stream.flush(); os.fsync(stream.fileno())
            os.replace(temporary, destination)
        finally:
            Path(temporary).unlink(missing_ok=True)
    return dict(kind='source_plot_artifact', schema=1, id=identity, uid=uid,
                run_id=run_id, stage=stage, plot_count=len(plots))


def main():
    import argparse
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--source', type=Path, required=True)
    parser.add_argument('--uid', required=True)
    parser.add_argument('--run', required=True)
    parser.add_argument('--stage', choices=sorted(STAGES), required=True)
    parser.add_argument('--root', type=Path)
    args = parser.parse_args()
    artifact = json.loads(args.source.read_text(encoding='utf-8'))
    bundle = artifact if artifact.get('stage') == args.stage else artifact['plots']
    print(json.dumps(publish(bundle, uid=args.uid, run_id=args.run, stage=args.stage, root=args.root)))


if __name__ == '__main__': main()
