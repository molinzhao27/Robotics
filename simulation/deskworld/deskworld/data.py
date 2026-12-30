"""Read recordings as training windows. Needs numpy, h5py and Pillow, not torch.

    uv run python -m deskworld.data DIR      # summary, and a contact sheet to look at

    data = Windows("~/deskworld-data", tasks=["press"])
    loader = torch.utils.data.DataLoader(data, batch_size=64, shuffle=True, num_workers=8)

A window starts at step t and covers one 16-action chunk. action[i] takes the desk from step t+i to
t+i+1. Pictures, state and labels come at five moments: t and the four quarter points t+4 ... t+16.
Past the end of an episode the last moment repeats and the masks say so. Labels are the simulator's
own knowledge: train read-outs on them, never feed them in.
"""

from __future__ import annotations

import json
import os
import sys
from collections import Counter
from pathlib import Path

import h5py
import numpy as np
from PIL import Image, ImageDraw

from .env import CONTACTS, VIEW, decode

CHUNK, QUARTERS, PAST = 16, 4, 10
MOMENTS = np.arange(QUARTERS + 1) * (CHUNK // QUARTERS)
GOALS = ("goal_task", "goal_key", "goal_object", "goal_xy", "goal_uv")
SEEN_AT = ("last_key", "key_age", "crop")
POSE_SCALE = np.array([400, 400, 400, 60, 90, 48], np.float32)


def proprio(obs):
    """30 numbers of roughly unit size: joints, commanded joints, the gap between them (a rough
    force hint, so magnified), commanded pose and motor load. Works on one step or many."""
    return np.concatenate([obs["joints"] / 2, obs["command"] / 2,
                           10 * (obs["command"] - obs["joints"]),
                           obs["pose"] / POSE_SCALE, obs["load"]], -1).astype(np.float32)


class Windows:
    """A map-style dataset: len(data) and data[i], a dict of numpy arrays."""

    def __init__(self, folder, tasks=None, success=None, stride=1, images=True, part=None):
        """tasks and success pick episodes, stride thins the start steps out. part="check" is every
        20th shard and part="train" the others, so nothing is ever in both."""
        self.images, self.files, self.pid = images, {}, None
        self.episodes = []  # (path, name, steps, task, success)
        for path in sorted(Path(folder).expanduser().glob("shard-*.h5")):
            if part and (int(path.stem[6:]) % 20 == 0) != (part == "check"):
                continue
            with h5py.File(path) as f:
                for name, g in f.items():
                    row = (str(path), name, len(g["action"]), g.attrs["task"],
                           bool(g.attrs["success"]))
                    if (not tasks or row[3] in tasks) and success in (None, row[4]):
                        self.episodes.append(row)
        if not self.episodes:
            raise ValueError(f"no matching episodes in {folder}")
        self.index = np.concatenate([
            np.stack([np.full(len(t), i), t], 1) for i, e in enumerate(self.episodes)
            for t in [np.arange(0, e[2], stride)]])
        with h5py.File(self.episodes[0][0]) as f:
            self.views = [k for k in f[self.episodes[0][1]]["frames"] if not k.endswith("_end")]

    def __len__(self):
        return len(self.index)

    def __getstate__(self):
        return self.__dict__ | {"files": {}, "pid": None}  # open files don't survive pickling

    def group(self, episode):
        if self.pid != os.getpid():  # nor being carried into a forked worker
            self.files, self.pid = {}, os.getpid()
        path, name = self.episodes[episode][:2]
        if path not in self.files:
            if len(self.files) >= 64:
                self.files.pop(next(iter(self.files))).close()
            self.files[path] = h5py.File(path)
        return self.files[path][name]

    def __getitem__(self, i):
        episode, t = map(int, self.index[i])
        g, steps = self.group(episode), self.episodes[episode][2]
        at = np.minimum(t + MOMENTS, steps)
        real = min(CHUNK, steps - t)
        past = min(PAST, t)
        action, wanted = np.zeros((CHUNK, 6), np.float32), np.zeros((CHUNK, 6), np.float32)
        action[:real] = g["action"][t : t + real]
        wanted[:real] = g["expert"][t : t + real]
        before = np.zeros((PAST, 6), np.float32)
        before[PAST - past :] = g["action"][t - past : t]
        obs = {k: d[t : t + CHUNK + 1][at - t] for k, d in g["obs"].items()}
        labels = {k: d[t : t + CHUNK + 1] for k, d in g["labels"].items()}
        out = dict(
            episode=np.int64(episode), step=np.int64(t),
            action=action, action_mask=np.arange(CHUNK) < real,
            expert=np.nan_to_num(wanted), expert_mask=np.isfinite(wanted).all(1)
            & (np.arange(CHUNK) < real),
            past_action=before, past_mask=np.arange(PAST) >= PAST - past,
            moment_mask=t + MOMENTS <= steps, proprio=proprio(obs),
            episode_success=np.bool_(self.episodes[episode][4]),
            **{k: obs[k] for k in SEEN_AT}, **{k: obs[k][0] for k in GOALS},
            **{f"label_{k}": d[at - t] for k, d in labels.items() if k != "contact"})
        # A touch can fall between two moments, so each one reports the whole quarter before it.
        out["label_contact"] = np.stack([labels["contact"][max(0, b - 3) : b + 1].any(0)
                                         if k else labels["contact"][0]
                                         for k, b in enumerate(at - t)])
        if self.images:
            out["images"] = np.stack([[self.picture(g, v, s) for v in self.views] for s in at])
        return out

    def picture(self, g, view, step):
        ends = g[f"frames/{view}_end"]
        a, b = (ends[step - 1] if step else 0), ends[step]
        return decode(g[f"frames/{view}"][a:b].tobytes())


def summary(folder):
    paths = sorted(Path(folder).expanduser().glob("shard-*.h5"))
    count, won, steps, why, skipped = Counter(), Counter(), Counter(), Counter(), Counter()
    touched = np.zeros(len(CONTACTS))
    for path in paths:
        with h5py.File(path) as f:
            skipped.update(json.loads(f.attrs["skipped"]))
            for g in f.values():
                task = g.attrs["task"]
                count[task] += 1
                won[task] += bool(g.attrs["success"])
                steps[task] += len(g["action"])
                touched += g["labels/contact"][:].any(0)
                if task != "play" and not g.attrs["success"]:
                    skill = json.loads(g.attrs["skill"]) or {}
                    why[f"{task}: {skill.get('why') or 'script happy, stricter check not'}"] += 1
    size = sum(p.stat().st_size for p in paths) / 1e9
    hours = sum(steps.values()) / 36000
    print(f"{sum(count.values())} episodes, {hours:.3f} robot-hours, {size:.3f} GB "
          f"({size / hours:.2f} GB per robot-hour), {len(paths)} shards")
    for task in count:
        worked = "no goal" if task == "play" else f"{won[task]} worked"
        print(f"  {task:6}{count[task]:>5} episodes  {steps[task] / 36000:.3f} h  {worked}")
    print("failures kept:", dict(why.most_common()))
    print("scenes the script refused, not recorded:", dict(skipped.most_common()))
    print("episodes where the arm touched:", dict(zip(CONTACTS, touched.astype(int).tolist())))


def contact_sheet(folder, path, rows=12):
    """One episode per line: every view at the start, the decisive moment and the end. On whole
    views green marks the fingertip and red the goal, from the labels, to show they line up."""
    data = Windows(folder)
    order, groups = [], {}
    for i, e in enumerate(data.episodes):
        groups.setdefault((e[3], e[4]), []).append(i)
    while len(order) < min(rows, len(data.episodes)):
        order += [g.pop(0) for g in groups.values() if g]
    size, top = 168, 16
    views = len(data.views)
    sheet = Image.new("RGB", (3 * views * size, len(order[:rows]) * (size + top)), "white")
    pen = ImageDraw.Draw(sheet)
    for r, i in enumerate(sorted(order[:rows], key=lambda i: data.episodes[i][3])):
        g, (_, name, steps, task, ok) = data.group(i), data.episodes[i]
        labels = {k: d[:] for k, d in g["labels"].items()}
        aim = "key" if task == "press" else "object"
        if task == "press" and labels["contact"][:, 0].any():
            middle = int(np.argmax(labels["contact"][:, 0]))
        elif labels["holding"].any():
            middle = int(np.argmax(labels["holding"][:, 0]))
        else:
            middle = steps // 2
        goal = json.loads(g.attrs["goal"])
        y = r * (size + top)
        pen.text((3, y + 2), f"{Path(data.episodes[i][0]).stem} {name}  {task} "
                 f"{goal.get('key', goal.get('object', ''))}  "
                 f"{'' if task == 'play' else 'worked' if ok else 'failed'}   steps 0, {middle}, "
                 f"{steps}   views: {', '.join(data.views)}", fill="black")
        for m, step in enumerate((0, middle, steps)):
            for v, view in enumerate(data.views):
                img = Image.fromarray(data.picture(g, view, step))
                if not view.endswith("_tip"):
                    c = [k for k in data.views if not k.endswith("_tip")].index(view)
                    for what, paint in (("poke", "lime"), (aim, "red")):
                        u = labels[f"{what}_uv"][step, c] * VIEW
                        if what == "poke" or task != "play":
                            ImageDraw.Draw(img).ellipse([*(u - 5), *(u + 5)], outline=paint)
                sheet.paste(img.resize((size, size)), ((m * views + v) * size, y + top))
    sheet.save(path)
    print(f"contact sheet: {path}")


def main():
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    folder = Path(sys.argv[1]).expanduser().resolve()
    summary(folder)
    contact_sheet(folder, folder / "contact_sheet.png")


if __name__ == "__main__":
    main()
