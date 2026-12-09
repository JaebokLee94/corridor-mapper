"""One bounded receiver request, supplied on stdin. No model or path from clients."""
import json
import os
import sys

os.environ.setdefault('OMP_NUM_THREADS', '1')
os.environ.setdefault('OPENBLAS_NUM_THREADS', '1')
os.environ.setdefault('MKL_NUM_THREADS', '1')
from inference import predict

try:
    result = predict(json.load(sys.stdin))
except ValueError:
    sys.exit(2)
result.update(device=os.getenv('ECHOMAP_DEVICE', 'cpu'), model='Direct-H33')
json.dump(result, sys.stdout, allow_nan=False, separators=(',', ':'))
