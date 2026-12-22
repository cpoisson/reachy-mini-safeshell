"""``python -m reachy_mini_safeshell.monitor``: watch a robot run from a computer, read-only, and keep a record of it
(same as ``safeshell-monitor``)."""

import sys

from reachy_mini_safeshell._core.monitor import main

if __name__ == "__main__":
    sys.exit(main())
