"""Frozen inference modules extracted from Direct-Bank-H200.zip."""
from functools import lru_cache
from pathlib import Path
import hashlib
import io
import json
import os
import torch

ROOT = Path(__file__).resolve().parent
LOCK = json.loads((ROOT / 'manifest.json').read_bytes())
DEVICE = os.getenv('ECHOMAP_DEVICE', 'cpu')
if DEVICE not in ('cpu', 'cuda'):
    raise ValueError('ECHOMAP_DEVICE must be cpu or cuda')
if DEVICE == 'cuda':
    torch.backends.cudnn.allow_tf32 = False
    torch.backends.cuda.matmul.allow_tf32 = False

@lru_cache(None)
def load_weights(name):
    """Load only the fixed, verified checkpoints shipped with this receiver."""
    expected = LOCK['weights'][name]
    data = (ROOT / name).read_bytes()
    if hashlib.sha256(data).hexdigest() != expected:
        raise ValueError('Changed checkpoint: ' + name)
    return torch.load(io.BytesIO(data), map_location='cpu', weights_only=True)
