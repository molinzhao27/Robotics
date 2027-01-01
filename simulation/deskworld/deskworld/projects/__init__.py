"""Project registry and factory for Deskworld scenes."""

from __future__ import annotations

from dataclasses import asdict

from .base import CameraPreset, HandWorld, JointSpec, OptionSpec, ProjectInfo

PROJECTS: list[ProjectInfo] = [
    ProjectInfo("talon", "Talon", "6-DOF Desk Arm", "desk"),
    ProjectInfo("hand20", "HAND20", "20-DOF Slim R120 L8", "hand"),
    ProjectInfo("personal", "Personal Hand", "19-DOF Tendon Hand", "hand"),
    ProjectInfo("amazing-hand", "AmazingHand", "5F 3S + 2-DOF Wrist", "hand"),
]

PROJECT_MAP: dict[str, ProjectInfo] = {p.id: p for p in PROJECTS}


def list_projects() -> list[dict]:
    return [asdict(p) for p in PROJECTS]


def create_hand_world(project_id: str) -> HandWorld:
    if project_id == "hand20":
        from .hand20 import Hand20World

        return Hand20World()
    if project_id == "personal":
        from .personal import PersonalHandWorld

        return PersonalHandWorld()
    if project_id == "amazing-hand":
        from .amazing import AmazingHandWorld

        return AmazingHandWorld()
    raise ValueError(f"unknown hand project {project_id!r}")


__all__ = [
    "CameraPreset",
    "HandWorld",
    "JointSpec",
    "OptionSpec",
    "PROJECTS",
    "PROJECT_MAP",
    "ProjectInfo",
    "create_hand_world",
    "list_projects",
]
