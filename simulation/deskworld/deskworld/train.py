"""Train the controller. Safe to interrupt: run the same command and it carries on.

    uv run --group train python -m deskworld.train DATA --out runs/main
    ... --gpus 8 --batch 128  one run on eight GPUs, 16 desks on each. --batch is always the total
    ... --no-predict          the same model without the JEPA part
    ... --eyes dino           frozen DINOv2 eyes
    ... --remote ezgh:molin-colab/deskworld/runs/main     keep checkpoints and logs there

Every line of log.jsonl is one report. What to look for on the desks kept aside (`check`):

    aim_mm, aim_95       fingertip to the asked-for key, error in mm. Has to be under 2 and 4
    aim_near_mm          the same with the fingertip within 4 cm of the key
    variety              how many independent things set one desk's summary apart from another's.
                         Close to 1 is a collapse, and then `ahead` means nothing
    ahead                error of the predicted summary next to assuming nothing changes. Under 1
    ahead_tip_mm         where it thinks the fingertip will be after 1.6 s, error in mm
    ahead_tip_wrong_mm   the same when told someone else's moves. Has to be much worse
"""

from __future__ import annotations

import argparse
import copy
import json
import math
import multiprocessing
import os
import signal
import subprocess
import time
from dataclasses import asdict
from pathlib import Path

import numpy as np
import torch
import torch.distributed as dist
import torch.nn.functional as F
from torch.nn.parallel import DistributedDataParallel
from torch.utils.data import DataLoader, Sampler

from . import STAMP, team
from .data import MOMENTS, Windows
from .env import NO_KEY
from .model import FINE, MM, PLAY, STEP, Config, Controller

WEIGHTS = dict(policy=1.0, predict=1.0, facts=1.0, ahead_facts=0.5, undo=0.1, one_eye=0.2,
               repeat=0.05)
RANDOM_KEYS = 8  # extra keys to find per picture: the laptop's pose gives away where all are


# ---- batches


class Endless(Sampler):
    """Random windows for ever. Batch number `start` is the same whether or not we restarted, and
    however many GPUs share it."""

    def __init__(self, n, batch, start, seed):
        self.n, self.batch, self.start, self.seed = n, batch, start, seed
        self.mine = slice(team.rank(), None, team.size())

    def __iter__(self):
        step = self.start
        while True:
            yield from np.random.default_rng([self.seed, step]).integers(
                self.n, size=self.batch)[self.mine].tolist()
            step += 1


def quiet(_):
    """Loader workers leave a SIGTERM to the program they work for, which has to save first."""
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    signal.signal(signal.SIGINT, signal.SIG_IGN)


def to_device(b, device, jitter=False):
    b = {k: v.to(device, non_blocking=True) for k, v in b.items()}
    x = b["images"].permute(0, 1, 2, 5, 3, 4).float() / 255
    if jitter:  # colours only, the same for all moments of a view. Shifting would move the keys.
        n, views = len(x), x.shape[2]
        r = lambda low, high, *s: torch.empty(  # noqa: E731
            n, 1, views, *s, 1, 1, device=device).uniform_(low, high)
        x = x * r(0.7, 1.3, 1) * r(0.9, 1.1, 3)
        grey = x.mean(3, keepdim=True)
        x = grey + (x - grey) * r(0.5, 1.5, 1)
        middle = x.mean((3, 4, 5), keepdim=True)
        x = (middle + (x - middle) * r(0.7, 1.3, 1)).clamp(0, 1)
    b["images"] = x
    return b


def moment(b, m):
    """The encoder's inputs at moment m: one number, or one per row."""
    rows = torch.arange(len(b["step"]), device=b["step"].device)
    return {k: b[k][rows, m] for k in ("images", "crop", "proprio", "last_key", "key_age")}


# ---- losses


def masked(x, mask):
    """Average where mask is set. With several GPUs, their average is the whole batch's."""
    mask = mask.float().expand_as(x)
    return (x * mask).sum() * team.size() / team.total(mask.sum()).clamp(min=1)


def near(a, b):
    return F.smooth_l1_loss(a.float(), b, beta=0.1, reduction="none")


def facts_loss(model, z, b, m, keys):
    """Read a summary for moment m back into millimetres and compare."""
    rows = torch.arange(len(z), device=z.device)
    at = lambda k: b[f"label_{k}"][rows, m]  # noqa: E731
    real, f = b["moment_mask"][rows, m][:, None], model.facts(z, keys)
    mac = at("mac")
    turn = torch.deg2rad(mac[:, 2:])
    spot, facing = f["mac"].split(2, -1)
    offset = (model.key_xyz(mac, keys) - at("poke")[:, None]) / FINE
    # Being 1 mm off matters next to the key, not half a desk away.
    close = 1 / (1 + offset[..., :2].norm(dim=-1, keepdim=True) / 2)
    flags = lambda k: F.binary_cross_entropy_with_logits(  # noqa: E731
        f[k].float(), at(k).float(), reduction="none")
    return (masked(near(f["offset"] / FINE, offset) * close, real[:, None])
            + masked(near(f["poke"] / MM, at("poke") / MM), real)
            + masked(near(f["tip"] / MM, at("tip") / MM), real)
            + masked(near(spot / MM, mac[:, :2] / MM), real)
            + masked(near(facing, torch.cat([turn.cos(), turn.sin()], -1)), real)
            + masked(near(f["objects"] / MM, at("objects") / MM),
                     (at("exists")[:, 2:] & real)[..., None])
            + masked(flags("contact"), real) + masked(flags("holding"), real))


def repeat_loss(z):
    """No two numbers of a summary should say the same thing."""
    z = z.float().transpose(0, 1)
    z = z - team.average(z.mean(1, keepdim=True))
    with torch.autocast(z.device.type, enabled=False):
        cov = team.total(z.transpose(1, 2) @ z, alike=True) / (z.shape[1] * team.size() - 1)
    return (cov.pow(2).sum((1, 2)) - cov.diagonal(dim1=1, dim2=2).pow(2).sum(1)).mean(
        ) / z.shape[-1]


def variety(z):
    """How many independent things (N, dim) summaries tell desks apart by."""
    z = z.float() - z.float().mean(0)
    cov = z.T @ z
    return (cov.trace() ** 2 / cov.pow(2).sum()).item()


def find_keys(b, extra):
    n, device = len(b["step"]), b["step"].device
    goal, some = b["goal_key"], torch.randint(NO_KEY, (n, extra + 1), device=device)
    return torch.cat([torch.where(goal < NO_KEY, goal, some[:, 0])[:, None], some[:, 1:]], 1)


class Losses(torch.nn.Module):
    """Lets several GPUs share `losses`: they average gradients after a call of this."""

    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, b):
        return losses(self.model, b)


def losses(model, b):
    n, device, out = len(b["step"]), b["step"].device, {}
    now = moment(b, 0)
    seen = model.encoder.see(now["images"], now["crop"])
    readings = now["proprio"], now["last_key"], now["key_age"]
    z = model.encoder.fuse(seen, *readings)
    keys = find_keys(b, RANDOM_KEYS)

    # Copy the script, on episodes where it worked. In loose play there is nothing to copy.
    t, noise = torch.rand(n, device=device), torch.randn_like(b["expert"])
    mixed = noise + t[:, None, None] * (b["expert"] - noise)
    flow = model.policy(mixed, t, model.policy.context(z, b)).float()
    teach = b["expert_mask"] & (b["episode_success"] & (b["goal_task"] != PLAY))[:, None]
    out["policy"] = masked((flow - (b["expert"] - noise)).pow(2), teach[..., None])

    # One later moment also gets trained on; the rest only serve as targets.
    later = torch.randint(1, len(MOMENTS), (n,), device=device)
    z_later = model.encode(moment(b, later))
    out["facts"] = (facts_loss(model, z, b, torch.zeros_like(later), keys)
                    + facts_loss(model, z_later, b, later, keys)) / 2
    steps = (torch.arange(b["action"].shape[1], device=device) < later[:, None] * STEP)[..., None]
    moved = (b["action"] * steps).sum(1) / STEP
    pair = torch.cat([z.mean(1), z_later.mean(1), F.one_hot(later - 1, len(MOMENTS) - 1)], -1)
    out["undo"] = masked(near(model.undo(pair), moved),
                         b["moment_mask"].gather(1, later[:, None]))

    # One camera alone should tell the same story as both.
    keep = torch.ones(n, 2, dtype=torch.bool, device=device)
    keep[torch.arange(n, device=device), torch.randint(2, (n,), device=device)] = False
    out["one_eye"] = near(model.encoder.fuse(seen, *readings, keep), z.detach().float()).mean()
    out["repeat"] = (repeat_loss(z) + repeat_loss(z_later)) / 2

    if model.predictor:
        ahead, target, real = look_ahead(model, z, b)
        out["predict"] = predict_error(ahead, target, z, real)
        k = torch.randint(1, len(MOMENTS), (n,), device=device)
        out["ahead_facts"] = facts_loss(model, ahead[torch.arange(n, device=device), k - 1], b, k,
                                        keys)
    return out


def look_ahead(model, z, b):
    """(predicted summaries, real ones, which are real) for the four later moments."""
    with torch.no_grad():
        target = torch.stack([model.encode(moment(b, m)) for m in range(1, len(MOMENTS))], 1)
    return model.predictor.roll(z, b["past_action"], b["action"]), target, b["moment_mask"][:, 1:]


def predict_error(ahead, target, z, real):
    """Squared error, as a share of how much really changed."""
    real = real[..., None, None]
    changed = team.average(masked((target.float() - z.detach().float()[:, None]).pow(2), real))
    return masked((ahead.float() - target.float()).pow(2), real) / (changed.detach() + 1e-3)


# ---- checking


@torch.no_grad()
def check(model, loader, cast, device):
    """Every GPU takes a share of the desks; the numbers are over all of them."""
    model.eval()
    dice = torch.get_rng_state(), torch.cuda.get_rng_state() if device == "cuda" else None
    torch.manual_seed(0)  # the same noise at every check
    aim, close, thing, tip, wrong, ahead_error, copied, lively = ([] for _ in range(8))
    for b in loader:
        b = to_device(b, device)
        with cast(), team.alone():
            z = model.encode(moment(b, 0))
            lively.append(z.mean(1))
            keys = find_keys(b, 0)
            f = model.facts(z, keys)
            true = model.key_xyz(b["label_mac"][:, 0], keys)[:, 0] - b["label_poke"][:, 0]
            miss = (f["offset"][:, 0] - true)[:, :2].norm(dim=-1)
            asked = b["goal_key"] < NO_KEY
            aim.append(miss[asked])
            close.append(miss[asked & (true[:, :2].norm(dim=-1) < 40)])
            there = b["label_exists"][:, 0, 2:]
            thing.append((f["objects"] - b["label_objects"][:, 0]).norm(dim=-1)[there])
            plan = model.policy.sample(model.policy.context(z, b))
            teach = b["expert_mask"] & (b["episode_success"] & (b["goal_task"] != PLAY))[:, None]
            copied.append((plan - b["expert"]).abs().mean(-1)[teach])
            if model.predictor:
                ahead, target, real = look_ahead(model, z, b)
                ahead_error.append(predict_error(ahead, target, z, real)[None])
                other = model.predictor.roll(z, b["past_action"], b["action"].roll(1, 0))
                whole, end = real[:, -1], b["label_poke"][:, -1]
                for made, into in ((ahead, tip), (other, wrong)):
                    got = model.facts(made[:, -1], keys)["poke"]
                    into.append((got - end).norm(dim=-1)[whole])
    torch.set_rng_state(dice[0])
    if device == "cuda":
        torch.cuda.set_rng_state(dice[1])
    aim, close, thing, tip, wrong, ahead_error, copied, lively = map(
        team.gather, (aim, close, thing, tip, wrong, ahead_error, copied, lively))
    mid = lambda rows, q=0.5: (  # noqa: E731
        round(torch.cat(rows).float().quantile(q).item(), 3) if rows and len(torch.cat(rows))
        else None)
    return dict(aim_mm=mid(aim), aim_95=mid(aim, 0.95), aim_near_mm=mid(close),
                aim_near_95=mid(close, 0.95), object_mm=mid(thing), policy_off=mid(copied),
                ahead=mid(ahead_error), ahead_tip_mm=mid(tip), ahead_tip_wrong_mm=mid(wrong), variety=round(variety(torch.cat(lively)), 1))


# ---- the run


class Run:
    """Files of one run, here and in cloud storage. A checkpoint is never half written."""

    def __init__(self, out, remote):
        self.out, self.remote, self.first = Path(out).expanduser(), remote, team.rank() == 0
        self.out.mkdir(parents=True, exist_ok=True)
        if self.first and remote and not (self.out / "last.pt").exists():
            subprocess.run(["rclone", "copy", remote, self.out, "--include", "{last.pt,log.jsonl}"],
                           check=True)
        team.total(torch.zeros(1, device="cuda" if torch.cuda.is_available() else "cpu"))  # wait

    def resume(self, device):
        path = self.out / "last.pt"
        return torch.load(path, map_location=device, weights_only=True) if path.exists() else None

    def save(self, state):
        if not self.first:
            return
        part = self.out / "last.part"
        torch.save(state, part)
        os.replace(part, self.out / "last.pt")
        self.push("last.pt", "log.jsonl")

    def push(self, *names):
        for name in names if self.remote else ():
            done = subprocess.run(["rclone", "copyto", self.out / name, f"{self.remote}/{name}"])
            if done.returncode:
                print(f"could not upload {name}; the next save tries again", flush=True)

    def log(self, **row):
        if not self.first:
            return
        with open(self.out / "log.jsonl", "a") as f:
            f.write(json.dumps(row) + "\n")
        print(json.dumps(row), flush=True)


def precision(device):
    """(autocast maker, needs loss scaling). Older GPUs such as the 2080 Ti have no fast bf16."""
    if device != "cuda":
        return lambda: torch.autocast("cpu", enabled=False), False
    good = torch.cuda.is_bf16_supported(including_emulation=False)
    kind = torch.bfloat16 if good else torch.float16
    return lambda: torch.autocast("cuda", kind), not good


def load(path, device="cpu"):
    """The averaged weights of a checkpoint, ready to drive."""
    state = torch.load(path, map_location=device, weights_only=True)
    if state["arm"] != STAMP["arm"]:
        print("warning: trained with another version of the arm")
    model = Controller(Config(**state["config"])).to(device).eval()
    model.load_state_dict(state["average"])
    return model


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("data")
    p.add_argument("--out", required=True)
    p.add_argument("--remote")
    p.add_argument("--eyes", default="resnet", choices=["resnet", "dino"])
    p.add_argument("--no-predict", action="store_true")
    p.add_argument("--steps", type=int, default=60_000)
    p.add_argument("--batch", type=int, default=64, help="over all GPUs together")
    p.add_argument("--gpus", type=int, default=1)
    p.add_argument("--lr", type=float, default=3e-4)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--workers", type=int, default=4, help="loading data, per GPU")
    p.add_argument("--check-every", type=int, default=2000)
    p.add_argument("--save-minutes", type=float, default=15)
    a = p.parse_args()
    if a.batch % a.gpus:
        p.error(f"--batch {a.batch} doesn't split evenly over {a.gpus} GPUs")
    there = torch.cuda.device_count()
    if a.gpus > 1 and 0 < there < a.gpus:
        p.error(f"--gpus {a.gpus}, but only {there} here")
    if a.gpus > 1:
        raise SystemExit(team.launch(train, (a,), a.gpus))
    train(a)


def train(a):
    try:
        train_until_done_or_told(a)
    finally:  # the loader workers ignore polite requests (see `quiet`), and Python would wait for them
        signal.signal(signal.SIGCHLD, signal.SIG_DFL)
        for p in multiprocessing.active_children():
            p.kill()


def train_until_done_or_told(a):
    device = ("cuda" if torch.cuda.is_available()
              else "mps" if torch.backends.mps.is_available() and team.size() == 1 else "cpu")
    torch.manual_seed(a.seed)
    torch.backends.cuda.matmul.allow_tf32 = torch.backends.cudnn.allow_tf32 = True
    run = Run(a.out, a.remote)
    state = run.resume(device)
    config = Config(eyes=a.eyes, predict=not a.no_predict)
    if state and (state["config"], state["seed"]) != (asdict(config), a.seed):
        raise SystemExit(f"{a.out} holds a run with other settings: {state['config']}")

    if state is None and team.size() > 1:  # download the eyes once, then all read that copy
        if team.rank() == 0:
            Controller(config, pretrained=True)
        dist.barrier()
    model = Controller(config, pretrained=state is None).to(device)
    eyes = {id(p) for p in model.encoder.eyes.net.parameters()}
    learn = [p for p in model.parameters() if p.requires_grad]
    groups = [dict(params=[p for p in learn if id(p) in eyes and p.ndim > 1], weight_decay=0.01),
              dict(params=[p for p in learn if id(p) not in eyes and p.ndim > 1],
                   weight_decay=0.01),
              dict(params=[p for p in learn if p.ndim < 2], weight_decay=0.0)]
    scale = [0.3, 1.0, 1.0]  # the eyes already know something, so change them more gently
    optimizer = torch.optim.AdamW([g for g in groups if g["params"]], lr=a.lr, betas=(0.9, 0.95),
                                  fused=device == "cuda")
    scale = [s for s, g in zip(scale, groups) if g["params"]]
    average = copy.deepcopy(model).eval().requires_grad_(False)
    cast, scaling = precision(device)
    scaler = torch.amp.GradScaler(enabled=scaling)
    step = 0
    if state:
        model.load_state_dict(state["model"])
        average.load_state_dict(state["average"])
        optimizer.load_state_dict(state["optimizer"])
        scaler.load_state_dict(state["scaler"])
        step = state["step"]
    del state
    learner = Losses(model)
    if team.size() > 1:
        learner = DistributedDataParallel(
            learner, device_ids=[torch.cuda.current_device()] if device == "cuda" else None,
            broadcast_buffers=False, gradient_as_bucket_view=True)
    # From here on every GPU needs dice of its own.
    torch.manual_seed(1_000_003 * a.seed + 1009 * step + team.rank())

    train, kept = Windows(a.data, part="train"), Windows(a.data, part="check", stride=5)
    options = dict(num_workers=a.workers, pin_memory=device == "cuda",
                   persistent_workers=a.workers > 0, worker_init_fn=quiet)
    share = a.batch // team.size()
    batches = iter(DataLoader(train, share, sampler=Endless(len(train), a.batch, step, a.seed),
                              **options))
    pick = np.random.default_rng(0).permutation(len(kept))[:2048]
    pick = pick[team.rank() :: team.size()].tolist()
    checks = DataLoader(torch.utils.data.Subset(kept, pick), share, **options)
    size = sum(p.numel() for p in learn) / 1e6
    if team.rank() == 0:
        print(f"{size:.1f}M weights to train, {len(train)} windows, {len(kept)} kept aside, "
              f"on {team.size()} x {device}, from step {step}", flush=True)

    def snapshot():
        return dict(model=model.state_dict(), average=average.state_dict(), step=step,
                    optimizer=optimizer.state_dict(), scaler=scaler.state_dict(), seed=a.seed,
                    config=asdict(config), arm=STAMP["arm"])

    slow, fast = ([v for v in m.state_dict().values() if v.is_floating_point()]
                  for m in (average, model))
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))  # the cluster wants its GPU back
    saved = clock = time.time()
    sums, seen, waited = {}, 0, 0.0
    while step < a.steps:
        # All GPUs have to stop at the same step. Asking takes a moment, so not every time.
        if step % 5 == 0 and team.total(torch.tensor(float(len(stop)), device=device)) > 0:
            stop.append(1)
            break
        rate = a.lr * min(1, (step + 1) / 1000) * (0.02 + 0.98 * (
            1 + math.cos(math.pi * step / a.steps)) / 2)
        for g, s in zip(optimizer.param_groups, scale):
            g["lr"] = rate * s
        t = time.time()
        b = next(batches)
        waited += time.time() - t
        b = to_device(b, device, jitter=True)
        with cast():
            parts = learner(b)
            loss = sum(WEIGHTS[k] * v for k, v in parts.items())
        optimizer.zero_grad(set_to_none=True)
        scaler.scale(loss).backward()
        scaler.unscale_(optimizer)
        norm = torch.nn.utils.clip_grad_norm_(learn, 1.0)
        if scaling or torch.isfinite(norm):  # the scaler skips bad steps by itself
            scaler.step(optimizer)
        scaler.update()
        step += 1
        with torch.no_grad():
            keep = min(0.999, step / (step + 10))
            torch._foreach_lerp_(slow, fast, 1 - keep)
        for k, v in (parts | {"norm": norm}).items():
            sums[k] = sums.get(k, 0) + v.detach()
        seen += 1
        if step % 100 == 0 or step == a.steps:
            means = {k: round((team.average(v) / seen).item(), 4) for k, v in sums.items()}
            took = time.time() - clock
            gb = torch.cuda.max_memory_allocated() / 1e9 if device == "cuda" else 0
            run.log(step=step, **means, per_second=round(seen * a.batch / took, 1),
                    waiting=round(waited / took, 2), gpu_gb=round(gb, 1))
            sums, seen, waited, clock = {}, 0, 0.0, time.time()
        if step % a.check_every == 0 or step == a.steps:
            run.log(step=step, check=check(average, checks, cast, device))
            clock = time.time()
        if time.time() - saved > a.save_minutes * 60:
            run.save(snapshot())
            saved = clock = time.time()
    run.save(snapshot())
    if team.rank() == 0:
        print("interrupted; the same command carries on" if step < a.steps else "done", flush=True)
    if step < a.steps:
        raise SystemExit(143)


if __name__ == "__main__":
    main()
