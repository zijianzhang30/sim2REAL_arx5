"""ARX5 method adapters. The existing station uses flat absolute imports."""
from pathlib import Path
import sys

STATION = Path(__file__).resolve().parents[1] / "station"
if str(STATION) not in sys.path:
    sys.path.insert(0, str(STATION))
