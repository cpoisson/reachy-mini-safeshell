"""``python -m reachy_mini_safeshell.check``: the move checker CLI (same as ``safeshell-check``)."""

import sys

from reachy_mini_safeshell._core.check import main

if __name__ == "__main__":
    sys.exit(main())
