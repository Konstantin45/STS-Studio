"""One complete re-recording of an interrupted encoder or sensor experiment."""
from copy import deepcopy
from contextlib import contextmanager

from acquisition_recovery import AcquisitionInterrupted, geometry, recover
from calibration_attempts import AcquisitionIncomplete


@contextmanager
def expected_epoch(run,epoch):
    previous=getattr(run,'acquisition_experiment_epoch',None)
    if epoch is not None:
        errors=epoch.get('errors',{})
        if (epoch.get('verified') is not True or not epoch.get('id') or
                any(type(errors.get(key)) is not int or not 0<=errors[key]<=0xffffffff
                    for key in ('motor_errors','output_errors'))):
            raise ValueError('The repeated experiment has no verified acquisition counter baseline.')
        run.acquisition_experiment_epoch=dict(id=epoch['id'],errors={key:errors[key]
            for key in ('motor_errors','output_errors')})
    try:
        yield
    finally:
        if previous is None:
            run.__dict__.pop('acquisition_experiment_epoch',None)
        else:
            run.acquisition_experiment_epoch=previous


def check_epoch(run,errors,label):
    epoch=getattr(run,'acquisition_experiment_epoch',None)
    if epoch is not None and errors!=epoch['errors']:
        raise AcquisitionIncomplete(f'Encoder acquisition counters changed after the verified recovery during {label}: '
                                    f"{epoch['errors']} to {errors}. The complete repeated experiment is incomplete.")


def sample_offset(run):
    stream=getattr(run,'stream',None)
    if stream is None:
        return None
    stream.flush()
    return stream.tell()


def repeat(run,key,report_key,operation,*,before_retry=None,recover_attempt=None):
    from calibration_workflow import _save
    attempts=run.metrics.setdefault('acquisition_experiments',{}).setdefault(key,[])
    frozen=geometry(run)
    epoch=None
    for number in (1,2):
        if geometry(run)!=frozen:
            raise ValueError('The complete experiment geometry changed before its next attempt.')
        start=sample_offset(run)
        try:
            with expected_epoch(run,epoch):
                result=operation()
        except AcquisitionIncomplete as error:
            report=deepcopy(run.metrics.get(report_key,{}))
            entry=dict(attempt=number,state='incomplete',reason=str(error),report=report,
                       samples=dict(file='samples.csv',start=start,end=sample_offset(run)))
            attempts.append(entry)
            _save(run.directory/f'{key}-attempt-{number}.json',entry)
            if number==2 or not isinstance(error,AcquisitionInterrupted):
                raise
            if geometry(run)!=frozen:
                raise ValueError('The complete experiment geometry changed after the interrupted attempt.') from error
            if before_retry is not None:
                before_retry(report,entry)
            setup=getattr(run,'measurement_setup',None)
            expected=setup['payload'] if setup else bytes.fromhex(run.active['payload_hex'])
            epoch=(recover_attempt or recover)(run,error,f'{key}-experiment-{number}',expected_profile=expected)
            entry['recovery_epoch']=epoch['id']
            _save(run.directory/f'{key}-attempt-{number}.json',entry)
            run.progress(key,0,3 if key=='encoders' else 4,
                         'A sensor acquisition was interrupted. Repeating the complete experiment.',retry=True)
        else:
            if attempts:
                entry=dict(attempt=number,state='recorded',report=deepcopy(run.metrics.get(report_key,{})),
                           samples=dict(file='samples.csv',start=start,end=sample_offset(run)))
                attempts.append(entry)
                _save(run.directory/f'{key}-attempt-{number}.json',entry)
            return result
