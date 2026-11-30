"""Explicit physical qualification for fits whose offline holdout stays inconclusive."""
import hashlib
import json


METHOD = 'accepted_physical_matrix_v1'


def _digest(matrix):
    return hashlib.sha256(json.dumps(matrix,sort_keys=True,separators=(',',':'),allow_nan=False).encode()).hexdigest()


def checkpoint_proof(key, receipt, report):
    """Only a verified commit of the complete accepted physical matrix earns this route."""
    from precision_trials import verified_receipt
    if (key not in ('observer','trajectory_feedforward') or report.get('fit_state')!='trial_only'
            or report.get('activity_passed') is not True or receipt.get('accepted') is not True
            or not receipt.get('proposed') or receipt.get('stored')!=receipt['proposed']
            or receipt.get('stored')==receipt.get('base')
            or type(receipt.get('base_generation')) is not int or type(receipt.get('generation')) is not int
            or receipt['generation']!=receipt['base_generation']+1
            or not receipt.get('workload_matrix') or not verified_receipt(receipt,report,key)):
        return None
    return dict(method=METHOD,stage=key,generation=receipt['generation'],
                workload_count=len(receipt['workload_matrix']['cases']),
                matrix_sha256=_digest(receipt['workload_matrix']))


def displayed_proof(key, event, report):
    """Bind the compact checkpoint proof to the unchanged measured matrix and readback."""
    proof=event.get('physical_trial_qualification')
    matrix=report.get('workload_matrix')
    try:
        if (not isinstance(proof,dict) or proof.get('method')!=METHOD or proof.get('stage')!=key
                or key not in ('observer','trajectory_feedforward')
                or report.get('fit_state')!='trial_only' or report.get('state')!='verified'
                or report.get('activity_passed') is not True or event.get('accepted') is not True
                or type(event.get('generation')) is not int or type(event.get('base_generation')) is not int
                or event['generation']!=event['base_generation']+1
                or proof.get('generation')!=event['generation'] or report.get('generation')!=event['generation']
                or matrix['assessment']['outcome']!='accepted'
                or not 2<=proof['workload_count']==len(matrix['cases'])<=3
                or proof.get('matrix_sha256')!=_digest(matrix)):
            return None
        return proof
    except (TypeError,KeyError,ValueError):
        return None
