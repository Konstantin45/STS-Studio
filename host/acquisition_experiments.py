"""One complete re-recording of an interrupted encoder or sensor experiment."""
from copy import deepcopy

from acquisition_recovery import AcquisitionInterrupted, geometry, recover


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
    for number in (1,2):
        if geometry(run)!=frozen:
            raise ValueError('The complete experiment geometry changed before its next attempt.')
        start=sample_offset(run)
        try:
            result=operation()
        except AcquisitionInterrupted as error:
            report=deepcopy(run.metrics.get(report_key,{}))
            entry=dict(attempt=number,state='incomplete',reason=str(error),report=report,
                       samples=dict(file='samples.csv',start=start,end=sample_offset(run)))
            attempts.append(entry)
            _save(run.directory/f'{key}-attempt-{number}.json',entry)
            if number==2:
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
