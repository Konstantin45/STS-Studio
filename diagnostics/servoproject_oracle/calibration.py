"""Run immutable upstream numerical definitions without importing its GTK GUI.

The original definitions are compiled from their original AST, not translated.
Source fingerprints reject accidental changes. See upstream/LICENSE.txt and
manifest.json for Adam Backstrom's ServoProject attribution/revision.
"""
import ast
import hashlib
import math
from pathlib import Path
import re
from types import SimpleNamespace
import warnings

import numpy as np
import scipy
import scipy.signal

REVISION = '7a80c914be54e71f6d608ed3854188e269883d7c'
SOURCES = {
    'Helper.py': '8116d29e6c3f83a74cdbf4645f46cd74bf9684197aa63b9b67130b0ce47404bc',
    'SystemIdentification.py': '43d9b841bf47250c1d75b250a7a1749ae47e5d422a04fb3a8b424d4476f38e87',
}
HELPERS = {
    'median','meanIgnoringNan','calcSpikeResistantAvarage','fftFilter',
    'intArrayToString','printAsEigenInit','sign','getConfigClassString',
    'setConfigClassString','PwmNonlinearityConfigHandler','PiecewiseLinearFunction',
}
SYSTEM = {
    'discToContA','discToContB','highPassFilter','lowPassFilter','calcMedian',
    'fitPolynome','renderPolynome','getMinPolynomeRepFrom','getPolynomeFrom',
    'findPwmChangeDelay','calcVelFromPos','calcParamsAndPwmLists',
    'SystemIdentificationObject','KalmanFilter','ServoModel',
}


class NumpyCompatibility:
    """Only the moved warning-class name; no numerical functions are replaced."""
    def __getattr__(self, name):
        if name == 'RankWarning':
            return np.exceptions.RankWarning if hasattr(np,'exceptions') else np.RankWarning
        return getattr(np,name)


def load(directory=None):
    folder=Path(directory) if directory else Path(__file__).with_name('upstream')
    namespace=dict(np=NumpyCompatibility(), scipy=scipy, math=math, warnings=warnings, re=re)
    provenance={}
    for name,names in (('Helper.py',HELPERS),('SystemIdentification.py',SYSTEM)):
        path=folder/name
        text=path.read_text(encoding='utf-8')
        digest=hashlib.sha256(text.encode('utf-8')).hexdigest()
        if digest!=SOURCES[name]:
            raise ValueError(f'Unrecognized upstream source: {name} ({digest}).')
        tree=ast.parse(text,filename=str(path))
        selected=[n for n in tree.body if isinstance(n,(ast.FunctionDef,ast.ClassDef)) and n.name in names]
        if {n.name for n in selected} != names:
            raise ValueError(f'Incomplete upstream numerical definitions in {name}.')
        exec(compile(ast.Module(body=selected,type_ignores=[]),str(path),'exec'),namespace)
        provenance[name]=dict(sha256_lf=digest,definitions={n.name:[n.lineno,n.end_lineno]for n in selected})
    return SimpleNamespace(**namespace,revision=REVISION,source=provenance)


def identify(recording,additional_recordings=(),*,upstream=None):
    """Original primary/additional-record API; independent recordings stay apart.

    Columns are nominal time, output-referred main-encoder position, signed PWM,
    acquisition time. The upstream friction objective uses only the PRIMARY
    recording. This adapter neither concatenates re-armed blocks nor replaces
    that objective with Studio's level-balanced variant.
    """
    source=upstream or load()
    def data(value):
        result=np.array(value,dtype=float,copy=True)
        if result.ndim!=2 or result.shape[1]!=4 or len(result)<8 or not np.isfinite(result).all():
            raise ValueError('Supply a finite, nonempty four-column upstream recording.')
        # The original wall-time column can contain transport outliers (even
        # its own reference fixture has one reversal). Its timing polynomial
        # and PWM masking must see those values unchanged. Device-clock
        # monotonicity belongs to the separate STS acquisition adapter.
        return result
    return source.SystemIdentificationObject(data(recording),additionalData=[data(x)for x in additional_recordings])


def generate(system,cycle_time_s,*,upstream=None):
    """Original ServoModel matrices, polynomial observer gain and PWM generator.

    No limiting, Riccati substitution, coast refit or acceptance decision. A
    singular/invalid input remains an explicit failure of this source contract.
    """
    source=upstream or load()
    if not math.isfinite(cycle_time_s) or cycle_time_s<=0:
        raise ValueError('A positive control period is required.')
    model=source.ServoModel(cycle_time_s,system)
    return dict(upstream_revision=source.revision,numpy=np.__version__,scipy=scipy.__version__,
                control_period_s=cycle_time_s,A=model.kalmanFilter.aMat.tolist(),
                B=model.kalmanFilter.bMat.tolist(),A_inverse=model.kalmanFilter.aMatInv.tolist(),
                observer_gain_polynomial=model.kalmanFilter.polyK.tolist(),
                friction=model.friction,reduced_friction=model.reducedFriction,
                current_model=[model.pwmToStallCurrent,model.backEmfCurrent],
                linearization=model.pwmNonlinearityComp.pwmCompLookUp,
                cpp=model.getGeneratedModel(),source=source.source)


def main():
    import argparse
    from contextlib import redirect_stdout
    import io
    import json
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input',type=Path,required=True,help='Original four-column recording; never synthesized across ARM epochs.')
    parser.add_argument('--additional',type=Path,action='append',default=[])
    parser.add_argument('--period',type=float,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--artifact-uid', help='Physical UID owning the separately served plot artifact.')
    parser.add_argument('--artifact-run', help='Run ID owning the separately served plot artifact.')
    parser.add_argument('--artifact-root',type=Path)
    args=parser.parse_args()
    if bool(args.artifact_uid) != bool(args.artifact_run):
        parser.error('--artifact-uid and --artifact-run must be supplied together.')
    source=load();messages=io.StringIO()
    with redirect_stdout(messages):
        system=identify(np.loadtxt(args.input),[np.loadtxt(p)for p in args.additional],upstream=source)
        artifact=generate(system,args.period,upstream=source)
        from .plot_export import export_plots
        artifact['plots']=export_plots('drive',system)
    artifact.update(model_parameters=system.servoModelParameters,
                    inputs=[dict(path=str(p.resolve()),sha256=hashlib.sha256(p.read_bytes()).hexdigest())
                            for p in [args.input,*args.additional]],
                    primary_friction_objective='unchanged upstream: testData[0] only',
                    upstream_console=messages.getvalue(),accepted_for_hardware=False)
    if args.artifact_uid:
        from host.calibration_plot_artifacts import publish
        artifact['plot_artifact']=publish(artifact['plots'], uid=args.artifact_uid,
            run_id=args.artifact_run, stage='drive', root=args.artifact_root)
    args.output.parent.mkdir(parents=True,exist_ok=True)
    def encode(x):
        if isinstance(x,np.ndarray):return x.tolist()
        if isinstance(x,np.generic):return x.item()
        raise TypeError(type(x).__name__)
    args.output.write_text(json.dumps(artifact,default=encode,indent=2)+'\n',encoding='utf-8')
    print(json.dumps(dict(output=str(args.output.resolve()),revision=REVISION,
                         parameters=list(map(float,system.servoModelParameters[:4])),
                         pwm_table_entries=len(artifact['linearization']),accepted_for_hardware=False,
                         plot_artifact=artifact.get('plot_artifact'))))


if __name__=='__main__':main()
