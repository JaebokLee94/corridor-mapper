"""Exact cross-correlation for the frozen per-echo networks on macOS."""
import sys
from torch import nn
from torch.nn import functional as F


class EchoConv(nn.Conv1d):
    def forward(self, x):
        if x.is_cuda or sys.platform != 'darwin':
            return super().forward(x)
        # macOS native dilated Conv1d spends most of the run in scalar kernels.
        # Each row contains the C x K sampled window for one output site.
        assert self.stride == (1,) and self.groups == 1 and self.padding_mode == 'zeros'
        k, d, pad = self.kernel_size[0], self.dilation[0], self.padding[0]
        if pad:
            x = F.pad(x, (pad, pad))
        rows = x.unfold(2, 1 + (k - 1) * d, 1)[..., ::d]
        rows = rows.transpose(1, 2).flatten(2)
        return F.linear(rows, self.weight.flatten(1), self.bias).transpose(1, 2)
