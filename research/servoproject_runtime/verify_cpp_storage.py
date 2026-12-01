"""Compare the literal C++ storage adaptation with the independent ARM oracle."""
from pathlib import Path
import argparse
import json
import sys


def verify(oracle_repository, original, candidate):
    sys.path.insert(0, str(oracle_repository.resolve()))
    from diagnostics.servoproject_oracle.compare_port import compare
    result = compare(original, candidate)
    result['storage_only'] = True
    result['not_full_application'] = True
    (candidate/'comparison.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(dict(passed=result['passed'], histories=len(result['suites']),
        values=sum(s['compared_values'] for s in result['suites']),
        differences=[d for s in result['suites'] for d in s['first_differences']][:4]), indent=2))
    if not result['passed']:
        raise SystemExit(1)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('oracle_repository', type=Path)
    parser.add_argument('original', type=Path)
    parser.add_argument('candidate', type=Path)
    args=parser.parse_args()
    verify(args.oracle_repository, args.original, args.candidate)
