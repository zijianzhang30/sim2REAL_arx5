"""Tests use a private short path for Unix sockets on Linux and macOS."""
from pathlib import Path
from tempfile import TemporaryDirectory

import pytest


@pytest.fixture
def socket_dir():
    with TemporaryDirectory(dir="/tmp") as root:
        yield Path(root)
