from pathlib import Path
import tomllib

from packaging.requirements import Requirement
from packaging.utils import canonicalize_name


REPO = Path(__file__).resolve().parents[2]


def _requirements(path: Path) -> list[Requirement]:
    return [
        Requirement(line)
        for line in path.read_text().splitlines()
        if line.strip() and not line.lstrip().startswith("#")
    ]


def test_ardupilot_prerequisites_have_exact_locked_versions():
    locked = {}
    for requirement in _requirements(REPO / "simulation" / "ardupilot-requirements.lock"):
        specifiers = list(requirement.specifier)
        assert len(specifiers) == 1, requirement
        assert specifiers[0].operator == "==", requirement
        assert "*" not in specifiers[0].version, requirement
        assert requirement.url is None and requirement.marker is None, requirement
        name = canonicalize_name(requirement.name)
        assert name not in locked, requirement
        locked[name] = specifiers[0].version

    for requirement in _requirements(REPO / "simulation" / "ardupilot-requirements.in"):
        name = canonicalize_name(requirement.name)
        assert name in locked, requirement
        assert requirement.specifier.contains(locked[name], prereleases=True), requirement


def test_ardupilot_lock_matches_shared_rawes_versions():
    main_lock = tomllib.loads((REPO / "uv.lock").read_text())
    shared = {
        canonicalize_name(package["name"]): package["version"]
        for package in main_lock["package"]
    }
    for requirement in _requirements(REPO / "simulation" / "ardupilot-requirements.lock"):
        name = canonicalize_name(requirement.name)
        if name in shared:
            assert requirement.specifier.contains(shared[name], prereleases=True), requirement
