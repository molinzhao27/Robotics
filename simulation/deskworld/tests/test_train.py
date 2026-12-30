import copy
import json
import time

import numpy as np
import pytest

torch = pytest.importorskip("torch")
pytest.importorskip("timm")

from torch.utils.data import default_collate  # noqa: E402

from deskworld import record, team  # noqa: E402
from deskworld.data import CHUNK, PAST, Windows  # noqa: E402
from deskworld.env import NO_KEY, Desk  # noqa: E402
from deskworld.model import Config, Controller, Even, batch_of  # noqa: E402
from deskworld.train import (  # noqa: E402
    WEIGHTS,
    facts_loss,
    look_ahead,
    losses,
    moment,
    predict_error,
    repeat_loss,
    to_device,
    variety,
)

SMALL = dict(dim=64, slots=4, heads=4, depth=1)


@pytest.fixture(scope="module")
def batch(tmp_path_factory):
    out = tmp_path_factory.mktemp("data")
    run = dict(arm="x", task="press", level=1.0, held=[], seed=3, episodes=2)
    record.record_shard(out, 1, run)
    data = Windows(out, part="train")
    return to_device(default_collate([data[i] for i in range(0, len(data), len(data) // 5)]), "cpu")


@pytest.mark.parametrize("predict", [True, False])
def test_every_part_learns(batch, predict):
    model = Controller(Config(predict=predict, **SMALL))
    parts = losses(model, batch)
    assert set(parts) == set(WEIGHTS) - (set() if predict else {"predict", "ahead_facts"})
    sum(WEIGHTS[k] * v for k, v in parts.items()).backward()
    idle = [n for n, p in model.named_parameters() if p.grad is None and p.requires_grad]
    assert not idle


def test_key_positions_match_the_simulator(batch):
    asked = batch["goal_key"] < NO_KEY
    got = Controller(Config(**SMALL)).key_xyz(batch["label_mac"][:, 0], batch["goal_key"][:, None])
    assert torch.allclose(got[asked, 0], batch["label_key"][asked, 0], atol=0.01)


def test_batches_cannot_collapse():
    even = Even(4, 8)
    nearly_the_same = torch.ones(32, 4, 8) + 0.1 * torch.randn(32, 4, 8)
    assert even(nearly_the_same).std(0).min() > 0.9
    assert variety(torch.ones(32, 8) + torch.arange(32)[:, None]) < 1.01


def test_drives_the_simulator_and_repeats_itself():
    model, env = Controller(Config(**SMALL)).eval(), Desk("move")
    obs, _ = env.reset(seed=1)
    b = batch_of([obs], [np.zeros((PAST, 6), np.float32)], env.cameras, "cpu")
    plans = []
    for _ in range(2):
        torch.manual_seed(0)
        plans.append(model.act(copy.copy(b), candidates=4, steps=2))
    env.step(plans[0][0, 0].numpy())
    env.close()
    assert plans[0].shape == (1, CHUNK, 6) and torch.equal(*plans)
    json.dumps(model.config.__dict__)


def fixed_loss(model, b):
    """The parts of training that average over a batch, without any dice."""
    z, keys = model.encode(moment(b, 0)), b["goal_key"][:, None].clamp(max=NO_KEY - 1)
    ahead, target, real = look_ahead(model, z, b)
    zero = torch.zeros(len(z), dtype=torch.long)
    return (predict_error(ahead, target, z, real) + repeat_loss(z)
            + facts_loss(model, z, b, zero, keys))


class Fixed(torch.nn.Module):
    def __init__(self, model):
        super().__init__()
        self.model = model

    def forward(self, b):
        return fixed_loss(self.model, b)


def one_of_two(path):
    """One member of a team of two: takes every other desk, and saves what it learned."""
    model, b = torch.load(path / "in.pt", weights_only=False)
    mine = {k: v[team.rank() :: 2] for k, v in b.items()}
    learner = torch.nn.parallel.DistributedDataParallel(Fixed(model), broadcast_buffers=False,
                                                        find_unused_parameters=True)
    loss = learner(mine)
    loss.backward()
    grads = {n: p.grad for n, p in model.named_parameters() if p.grad is not None}
    torch.save((team.average(loss.detach()), grads, dict(model.encoder.even.named_buffers())),
               path / f"out{team.rank()}.pt")


def test_two_gpus_learn_what_one_would(batch, tmp_path):
    """Half the desks each has to give the gradients of the whole batch, not of two small ones."""
    torch.manual_seed(1)
    model = Controller(Config(**SMALL))
    b = {k: v[:4] for k, v in batch.items()}
    b["moment_mask"][0, 3:] = False  # so the two halves have unequal amounts to average
    torch.save((model, b), tmp_path / "in.pt")
    assert team.launch(one_of_two, (tmp_path,), 2) == 0
    loss = fixed_loss(model, b)
    loss.backward()
    want = {n: p.grad for n, p in model.named_parameters() if p.grad is not None}
    for i in range(2):
        got_loss, got, even = torch.load(tmp_path / f"out{i}.pt")
        assert torch.isclose(got_loss, loss.detach(), rtol=1e-4)
        assert torch.allclose(even["mean"], model.encoder.even.mean, atol=1e-5)
        assert torch.allclose(even["var"], model.encoder.even.var, atol=1e-5)
        far = sum((got[n] - g).pow(2).sum() for n, g in want.items()).sqrt()
        assert far < 1e-3 * sum(g.pow(2).sum() for g in want.values()).sqrt()


def fails_on_one():
    if team.rank() == 1:
        raise RuntimeError("on purpose")
    time.sleep(60)


def test_a_crash_ends_the_whole_team():
    began = time.time()
    assert team.launch(fails_on_one, (), 2) == 1 and time.time() - began < 40
