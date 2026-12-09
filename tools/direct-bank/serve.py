"""One bounded receiver request, supplied on stdin. No model or path from clients."""
import json
import os
import sys

os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('MKL_NUM_THREADS', '1')
from inference import predict

if sys.argv[1:] not in ([], ['--forecast']):
    sys.exit(2)

try:
    result = predict(json.load(sys.stdin), forecast=bool(sys.argv[1:]))
except ValueError:
    sys.exit(2)
result.setdefault('model', 'Direct-H33')
result['device'] = os.getenv('ECHOMAP_DEVICE', 'cpu')
json.dump(result, sys.stdout, allow_nan=False, separators=(',', ':'))
