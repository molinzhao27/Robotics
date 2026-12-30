"""The controller: pictures and joint readings in, the next 16 small tool moves out.

Four parts, trained together:

    Encoder     four pictures and the arm's own readings -> a short summary of the desk
    Predictor   summary + moves -> the summary a moment later (this is the JEPA part)
    Facts       summary -> millimetres: fingertip, objects, laptop, any key you name
    Policy      summary + goal -> 16 moves, different ones each time it is asked

Facts can also be read from a *predicted* summary. That is how `Controller.act` compares moves the
arm hasn't made yet.
"""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np
import timm
import torch
import torch.nn.functional as F
from timm.layers import freeze_batch_norm_2d
from torch import nn

from . import team
from .data import CHUNK, PAST, QUARTERS
from .env import CONTACTS, FRAME, KEY_NAMES, KIND_NAMES, NO_KEY, NO_OBJECT, TASKS, VIEW
from .scene import DECK_TOP, KEYS

STEP = CHUNK // QUARTERS
MM = 100.0  # positions are learned in units of 10 cm from the middle of the arm's reach
MIDDLE = (280.0, 0.0, 50.0)
FINE = 20.0  # fingertip-to-key offsets in units of 2 cm, because they have to be exact
PRESS, MOVE, PLAY = (TASKS.index(t) for t in ("press", "move", "play"))


@dataclass
class Config:
    eyes: str = "resnet"  # or "dino": frozen DINOv2, a comparison
    predict: bool = True  # False: no JEPA, a comparison
    dim: int = 320
    slots: int = 24
    heads: int = 8
    depth: int = 4
    views: int = 4  # front, front_tip, side, side_tip


# ---- building blocks


class Attend(nn.Module):
    def __init__(self, dim, heads):
        super().__init__()
        self.heads = heads
        self.q, self.kv, self.out = nn.Linear(dim, dim), nn.Linear(dim, 2 * dim), nn.Linear(dim, dim)

    def forward(self, x, y, keep=None):
        q, k, v = (t.unflatten(-1, (self.heads, -1)).transpose(1, 2)
                   for t in (self.q(x), *self.kv(y).chunk(2, -1)))
        mask = None if keep is None else keep[:, None, None]
        return self.out(F.scaled_dot_product_attention(q, k, v, mask).transpose(1, 2).flatten(2))


class Block(nn.Module):
    """Look at the context, compare notes, think."""

    def __init__(self, dim, heads, talk=True):
        super().__init__()
        self.norms = nn.ModuleList(nn.LayerNorm(dim) for _ in range(4))
        if not talk:
            self.norms[2] = nn.Identity()
        self.look = Attend(dim, heads)
        self.talk = Attend(dim, heads) if talk else None
        self.think = mlp(dim, 4 * dim, dim)

    def forward(self, x, context, keep=None):
        x = x + self.look(self.norms[0](x), self.norms[1](context), keep)
        if self.talk:
            y = self.norms[2](x)
            x = x + self.talk(y, y)
        return x + self.think(self.norms[3](x))


class Stack(nn.ModuleList):
    def __init__(self, c, depth, talk=True):
        super().__init__(Block(c.dim, c.heads, talk) for _ in range(depth))

    def forward(self, x, context, keep=None):
        for b in self:
            x = b(x, context, keep)
        return x


def mlp(a, b, c):
    return nn.Sequential(nn.Linear(a, b), nn.GELU(), nn.Linear(b, c))


def learned(*shape):
    return nn.Parameter(torch.randn(shape) * 0.02)


def waves(x, octaves=6):
    """Fractions of a picture -> sines and cosines, so small differences stay visible."""
    x = x[..., None] * torch.pi * 2.0 ** torch.arange(octaves, device=x.device)
    return torch.cat([x.sin(), x.cos()], -1).flatten(-2)


class Even(nn.Module):
    """Centre and scale every number of a summary across the desks in a batch, on all GPUs.

    Otherwise training finds a shortcut, called collapse: give all desks the same summary, and
    predicting it is easy. Scaling each summary by itself doesn't prevent that.
    """

    def __init__(self, *shape):
        super().__init__()
        self.register_buffer("mean", torch.zeros(shape))
        self.register_buffer("var", torch.ones(shape))

    def forward(self, z, remember=True):
        z, mean, var = z.float(), self.mean, self.var
        if self.training:
            n = len(z) * team.size()
            mean = team.average(z.mean(0))
            var = team.total(((z - mean) ** 2).sum(0)) / (n - 1)
            if remember:
                self.mean.lerp_(mean.detach(), 0.1)
                self.var.lerp_(var.detach(), 0.1)
        return (z - mean) / (var + 1e-4).sqrt()


# ---- eyes: pictures (N, 3, 224, 224) -> (N, side * side, dim)


class ResNet(nn.Module):
    """ResNet-18, starting from ImageNet weights. One token per 16 pixels."""

    side = VIEW // 16

    def __init__(self, dim, pretrained):
        super().__init__()
        self.net = freeze_batch_norm_2d(timm.create_model(
            "resnet18.tv_in1k", pretrained=pretrained, features_only=True, out_indices=(3, 4)))
        self.fine, self.coarse = nn.Conv2d(256, dim, 1), nn.Conv2d(512, dim, 1)

    def forward(self, x):
        fine, coarse = self.net(x)
        x = self.fine(fine) + F.interpolate(self.coarse(coarse), scale_factor=2.0)
        return x.flatten(2).transpose(1, 2)


class Dino(nn.Module):
    """DINOv2 small, never trained further. Only the layer after it learns."""

    side = VIEW // 14

    def __init__(self, dim, pretrained):
        super().__init__()
        self.net = timm.create_model("vit_small_patch14_dinov2.lvd142m", pretrained=pretrained,
                                     img_size=VIEW, num_classes=0).requires_grad_(False)
        self.out = nn.Linear(self.net.embed_dim, dim)

    def forward(self, x):
        with torch.no_grad():
            x = self.net.forward_features(x)[:, self.net.num_prefix_tokens:]
        return self.out(x)


# ---- the four parts


class Encoder(nn.Module):
    def __init__(self, c, pretrained):
        super().__init__()
        self.eyes = {"resnet": ResNet, "dino": Dino}[c.eyes](c.dim, pretrained)
        self.view = learned(c.views, c.dim)
        self.place = mlp(48, c.dim, c.dim)
        self.body = mlp(30, c.dim, c.dim)
        self.typed, self.age = nn.Embedding(NO_KEY + 1, c.dim), nn.Linear(1, c.dim)
        self.slots, self.stack = learned(c.slots, c.dim), Stack(c, c.depth)
        self.even = Even(c.slots, c.dim)
        self.register_buffer("mean", torch.tensor([0.485, 0.456, 0.406])[:, None, None], False)
        self.register_buffer("std", torch.tensor([0.229, 0.224, 0.225])[:, None, None], False)
        mid = (torch.arange(self.eyes.side) + 0.5) / self.eyes.side
        grid = torch.stack(torch.meshgrid(mid, mid, indexing="xy"), -1).flatten(0, 1)
        self.register_buffer("grid", grid, False)

    def see(self, images, crop):
        """(N, 4, 3, 224, 224) from 0 to 1, crops (N, 2, 2) -> (N, 4, tokens, dim)."""
        x = self.eyes(((images - self.mean) / self.std).flatten(0, 1))
        x = x.unflatten(0, images.shape[:2])
        # Where each token sits in the camera's whole frame, and in its own picture.
        here = self.grid.expand(len(crop), 2, -1, -1)
        zoomed = crop[:, :, None] + self.grid * VIEW / FRAME
        frame = torch.stack([here, zoomed], 2).flatten(1, 2)
        spot = self.place(torch.cat([waves(frame), waves(self.grid).expand(*frame.shape[:3], -1)], -1))
        return x + spot + self.view[:, None]

    def fuse(self, seen, proprio, last_key, key_age, keep=None):
        """keep (N, cameras) leaves a camera out, both its pictures."""
        body = torch.stack([self.body(proprio), self.typed(last_key) + self.age(key_age / 5)], 1)
        n, views, tokens = seen.shape[:3]
        if keep is not None:
            per_view = keep.repeat_interleave(2, 1)[:, :, None].expand(n, views, tokens)
            keep = torch.cat([per_view.flatten(1), keep.new_ones(n, 2)], 1)
        context = torch.cat([seen.flatten(1, 2), body], 1)
        return self.even(self.stack(self.slots.expand(n, -1, -1), context, keep), keep is None)


class Predictor(nn.Module):
    """What a quarter of a chunk of moves changes. Remembers the last second of moves."""

    def __init__(self, c):
        super().__init__()
        self.move, self.when = nn.Linear(6, c.dim), learned(PAST + STEP, c.dim)
        self.stack, self.out = Stack(c, c.depth), nn.Linear(c.dim, c.dim)
        nn.init.zeros_(self.out.weight)
        nn.init.zeros_(self.out.bias)

    def forward(self, z, moves):
        """moves (N, 14, 6): ten already made, then the four to imagine."""
        return z + self.out(self.stack(z, self.move(moves) + self.when)).float()

    def roll(self, z, past, action):
        """All four quarters, each from the one before: (N, 4, slots, dim)."""
        moves, out = torch.cat([past, action], 1), []
        for k in range(QUARTERS):
            z = self(z, moves[:, k * STEP : k * STEP + PAST + STEP])
            out.append(z)
        return torch.stack(out, 1)


class Facts(nn.Module):
    sizes = dict(poke=3, tip=3, objects=3 * NO_OBJECT, mac=4, contact=len(CONTACTS), holding=1)

    def __init__(self, c):
        super().__init__()
        self.ask, self.key = learned(len(self.sizes), c.dim), nn.Embedding(NO_KEY, c.dim)
        self.stack = Stack(c, 2, talk=False)
        self.out = nn.ModuleDict({k: nn.Linear(c.dim, n) for k, n in self.sizes.items()})
        self.offset = nn.Linear(c.dim, 3)
        self.register_buffer("middle", torch.tensor(MIDDLE), False)

    def forward(self, z, keys):
        """keys (N, K): which keys to find. Desk mm; `offset` runs from the pressing fingertip to
        each key. `mac` is x, y and the cosine and sine of its turn; the last two are odds."""
        n = len(z)
        x = torch.cat([self.ask.expand(n, -1, -1), self.key(keys)], 1)
        x = self.stack(x, z)
        out = {k: self.out[k](x[:, i]).float() for i, k in enumerate(self.sizes)}
        out["objects"] = out["objects"].unflatten(-1, (NO_OBJECT, 3))
        for k in ("poke", "tip", "objects"):
            out[k] = out[k] * MM + self.middle
        spot, turn = out["mac"].split(2, -1)
        out["mac"] = torch.cat([spot * MM + self.middle[:2], turn], -1)
        return out | {"offset": self.offset(x[:, len(self.sizes):]).float() * FINE}


class Policy(nn.Module):
    """Starts from noise and is told, in ten small steps, which way real moves lie."""

    def __init__(self, c):
        super().__init__()
        self.task, self.key = nn.Embedding(len(TASKS), c.dim), nn.Embedding(NO_KEY + 1, c.dim)
        self.object = nn.Embedding(len(KIND_NAMES) + 1, c.dim)
        self.spot = mlp(2 + 48, c.dim, c.dim)
        self.past, self.before = nn.Linear(6, c.dim), learned(PAST, c.dim)
        self.move, self.when = nn.Linear(6, c.dim), learned(CHUNK, c.dim)
        self.time = mlp(12, c.dim, c.dim)
        self.stack, self.out = Stack(c, c.depth), nn.Sequential(nn.LayerNorm(c.dim),
                                                                nn.Linear(c.dim, 6))

    def context(self, z, b):
        goal = torch.stack([
            self.task(b["goal_task"]), self.key(b["goal_key"]), self.object(b["goal_object"]),
            self.spot(torch.cat([b["goal_xy"] / 400, waves(b["goal_uv"]).flatten(1)], -1))], 1)
        return torch.cat([z, goal, self.past(b["past_action"]) + self.before], 1)

    def forward(self, noisy, t, context):
        x = self.move(noisy) + self.when + self.time(waves(t[:, None]))[:, None]
        return self.out(self.stack(x, context))

    def sample(self, context, steps=10):
        x = torch.randn(len(context), CHUNK, 6, device=context.device)
        for i in range(steps):
            t = torch.full((len(x),), i / steps, device=x.device)
            x = x + self(x, t, context).float() / steps
        return x.clamp(-1, 1)


class Controller(nn.Module):
    def __init__(self, config=None, pretrained=False):
        super().__init__()
        self.config = c = config or Config()
        self.encoder, self.facts, self.policy = Encoder(c, pretrained), Facts(c), Policy(c)
        self.predictor = Predictor(c) if c.predict else None
        self.undo = mlp(2 * c.dim + QUARTERS, c.dim, 6)  # two summaries -> the move between them
        spots = [[KEYS[k][0] * 1000, KEYS[k][1] * 1000] for k in KEY_NAMES]
        self.register_buffer("key_spots", torch.tensor(spots, dtype=torch.float32), False)

    def key_xyz(self, mac, keys):
        """True key positions in desk mm from the laptop's (x, y, degrees). For training only."""
        x, y = self.key_spots[keys].unbind(-1)
        a = torch.deg2rad(mac[:, None, 2])
        return torch.stack([mac[:, None, 0] + x * a.cos() - y * a.sin(),
                            mac[:, None, 1] + x * a.sin() + y * a.cos(),
                            torch.full_like(x, DECK_TOP * 1000)], -1)

    def encode(self, b, keep=None):
        return self.encoder.fuse(self.encoder.see(b["images"], b["crop"]), b["proprio"],
                                 b["last_key"], b["key_age"], keep)

    @torch.no_grad()
    def act(self, b, candidates=32, steps=10):
        """Best chunk (N, 16, 6) for each desk. candidates=1 skips imagining. No play here."""
        z = self.encode(b)
        context = self.policy.context(z, b)
        if candidates == 1 or not self.predictor:
            return self.policy.sample(context, steps)
        n = len(z)
        many = lambda x: x.repeat_interleave(candidates, 0)  # noqa: E731
        action = self.policy.sample(many(context), steps)
        ahead = self.predictor.roll(many(z), many(b["past_action"]), action)
        cost = self.cost(ahead, {k: many(b[k]) for k in ("goal_task", "goal_key", "goal_object",
                                                         "goal_xy")})
        best = cost.view(n, candidates).argmin(1)
        return action.view(n, candidates, CHUNK, 6)[torch.arange(n), best]

    def cost(self, ahead, goal):
        """How far (mm) each imagined future stays from its goal, plus 100 for hitting the lid."""
        n = len(ahead)
        key = goal["goal_key"].clamp(max=NO_KEY - 1).repeat_interleave(QUARTERS)[:, None]
        f = {k: v.unflatten(0, (n, QUARTERS))
             for k, v in self.facts(ahead.flatten(0, 1), key).items()}
        to_key = f["offset"][:, :, 0, :2].norm(dim=-1).amin(1)
        kind = goal["goal_object"].clamp(max=NO_OBJECT - 1)
        thing = f["objects"][torch.arange(n), :, kind]
        reach = (thing - f["tip"]).norm(dim=-1).amin(1)
        carry = (thing[:, -1, :2] - goal["goal_xy"]).norm(dim=-1)
        held = f["holding"][:, :, 0].sigmoid().amax(1)
        move = carry + (1 - held) * reach
        hit = f["contact"][:, :, CONTACTS.index("lid")].sigmoid().amax(1)
        return torch.where(goal["goal_task"] == PRESS, to_key, move) + 100 * hit


INPUTS = ("images", "crop", "proprio", "last_key", "key_age", "past_action", "goal_task",
          "goal_key", "goal_object", "goal_xy", "goal_uv")


def batch_of(observations, pasts, cameras, device):
    """Observations straight from the environment (or the real arm) -> what `act` takes."""
    from .data import proprio
    pile = lambda k: np.stack([o[k] for o in observations])  # noqa: E731
    images = np.stack([[o[v] for c in cameras for v in (c, f"{c}_tip")] for o in observations])
    b = {k: pile(k) for k in INPUTS if k not in ("images", "proprio", "past_action")}
    b |= dict(proprio=np.stack([proprio(o) for o in observations]), past_action=np.stack(pasts))
    b = {k: torch.as_tensor(v).to(device) for k, v in b.items()}
    images = torch.as_tensor(images).to(device).permute(0, 1, 4, 2, 3).float() / 255
    return b | {"images": images}
