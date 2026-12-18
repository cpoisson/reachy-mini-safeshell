"""``python -m reachy_mini_safeshell.bench``: offline timing bench of the native filter v2 (causal mode), no
robot, no daemon (same as ``safeshell-bench``)."""

import sys

from reachy_mini_safeshell._core.bench import main

if __name__ == "__main__":
    sys.exit(main())
