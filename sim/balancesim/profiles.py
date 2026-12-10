"""Save / load of tunes (controller gains + plant settings) as JSON in sim/profiles/."""
from __future__ import annotations

import json
import os
import re
import time
from dataclasses import asdict

from .core import Params, PlantParams, get_tune, set_tune

HERE = os.path.dirname(os.path.abspath(__file__))
PROFILE_DIR = os.path.normpath(os.path.join(HERE, "..", "profiles"))
LAST = "_last_session"


def _safe(name):
    return re.sub(r"[^A-Za-z0-9_.-]+", "_", name.strip()) or "tune"


def path_for(name):
    return os.path.join(PROFILE_DIR, _safe(name) + ".json")


def list_profiles():
    os.makedirs(PROFILE_DIR, exist_ok=True)
    out = [f[:-5] for f in sorted(os.listdir(PROFILE_DIR)) if f.endswith(".json") and not f.startswith("_")]
    return out


def save_profile(name, ctrl: Params, plant: PlantParams, notes="", metrics=None, path=None):
    os.makedirs(PROFILE_DIR, exist_ok=True)
    data = dict(name=name, saved=time.strftime("%Y-%m-%d %H:%M:%S"), notes=notes,
                controller=get_tune(ctrl), plant=asdict(plant), metrics=metrics or {})
    path = path or path_for(name)
    with open(path, "w") as f:
        json.dump(data, f, indent=2)
    return path


def load_profile(name_or_path):
    path = name_or_path if os.path.isfile(name_or_path) else path_for(name_or_path)
    with open(path) as f:
        return json.load(f)


def apply_profile(data, ctrl: Params, plant: PlantParams):
    set_tune(ctrl, data.get("controller", {}))
    for k, v in data.get("plant", {}).items():
        if hasattr(plant, k):
            setattr(plant, k, type(getattr(plant, k))(v))


def delete_profile(name):
    try:
        os.remove(path_for(name))
    except OSError:
        pass
