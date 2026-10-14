# CellGuard Python test fixtures
# Author: Yongho Ahn <nanhosoft@gmail.com>
import os
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))

HOST_DIR = ROOT / "tests" / "host"
SIM = HOST_DIR / "build" / "nano_host_sim"


@pytest.fixture(scope="session")
def sim_path() -> str:
    """Builds the firmware host simulator (g++) once per test session."""
    if shutil.which(os.environ.get("CXX", "g++")) is None:
        pytest.skip("no C++ compiler available for the host simulator")
    subprocess.run(["make", "-s", "-C", str(HOST_DIR), "sim"], check=True)
    return str(SIM)


@pytest.fixture(scope="session")
def repo_root() -> Path:
    return ROOT
