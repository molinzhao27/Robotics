"""Several GPUs, one training run.

Each GPU sees its own share of a batch. Averages have to be taken over the whole batch, or eight
GPUs with 16 desks each would learn from 16 desks at a time, eight times over. With one GPU
everything here does nothing.
"""

from __future__ import annotations

import contextlib
import os
import signal
import socket
import time
import warnings
from datetime import timedelta

import torch
import torch.distributed as dist
from torch.multiprocessing import get_context

_alone = False


def size():
    return dist.get_world_size() if dist.is_initialized() and not _alone else 1


def rank():
    return dist.get_rank() if dist.is_initialized() else 0


@contextlib.contextmanager
def alone():
    """Inside this, every GPU minds its own numbers."""
    global _alone
    before, _alone = _alone, True
    try:
        yield
    finally:
        _alone = before


class _Total(torch.autograd.Function):
    @staticmethod
    def forward(ctx, x, alike):
        ctx.alike, x = alike, x.clone()
        dist.all_reduce(x)
        return x

    @staticmethod
    def backward(ctx, g):
        if ctx.alike:
            return g * dist.get_world_size(), None
        g = g.clone()
        dist.all_reduce(g)
        return g, None


def total(x, alike=False):
    """Sum of x over all GPUs. Gradients flow back to every one of them.

    alike: every GPU does the very same thing with the sum, so they needn't compare gradients.
    """
    return _Total.apply(x, alike) if size() > 1 else x


def average(x):
    return total(x) / size()


def gather(rows):
    """Every GPU's list of tensors, joined, on every GPU."""
    if size() == 1:
        return rows
    out = [None] * size()
    dist.all_gather_object(out, [r.float().cpu() for r in rows])
    return [r for part in out for r in part]


def _member(work, args, i, n, port):
    os.environ |= {"MASTER_ADDR": "127.0.0.1", "MASTER_PORT": str(port)}
    warnings.filterwarnings("ignore", message=".*(broadcast_buffers|strides do not match).*")
    gpu = torch.cuda.is_available()
    if gpu:
        torch.cuda.set_device(i)
    # Long, because the others wait while the first one uploads a checkpoint.
    dist.init_process_group("nccl" if gpu else "gloo", rank=i, world_size=n,
                            timeout=timedelta(minutes=30))
    try:
        work(*args)
    finally:
        dist.destroy_process_group()


def launch(work, args, n):
    """Run work(*args) on n GPUs of this machine. Returns the first exit code that isn't 0.

    A SIGTERM is passed on, and everyone gets the time they need to save.
    """
    with socket.socket() as s:
        s.bind(("127.0.0.1", 0))
        port = s.getsockname()[1]
    ctx = get_context("spawn")
    team = [ctx.Process(target=_member, args=(work, args, i, n, port)) for i in range(n)]
    told = []
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, lambda *_: told.append(1))
    for p in team:
        p.start()
    passed_on = False
    while any(p.is_alive() for p in team):
        crashed = any(p.exitcode not in (None, 0, 143) for p in team)
        if told and not passed_on:
            passed_on = True
            for p in team:
                if p.is_alive():
                    p.terminate()
        if crashed:  # the others would wait for it for ever
            time.sleep(5)
            for p in team:
                p.kill()
        time.sleep(0.2)
    codes = [p.exitcode for p in team]
    return next((c for c in codes if c > 0), min(codes))
