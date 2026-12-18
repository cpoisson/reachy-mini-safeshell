"""``python -m reachy_mini_safeshell.check``: the move checker CLI (same as ``safeshell-check``).

Importing this module binds it to ``reachy_mini_safeshell.check``, the name of the ``check`` function: the module
is made callable so that ``safeshell.check(move)`` keeps working after ``import reachy_mini_safeshell.check``.
"""

import sys
import types

from ._core.check import main  # noqa: F401


class _CallableModule(types.ModuleType):
    def __call__(self, *args, **kwargs):
        from ._core.api import check

        return check(*args, **kwargs)


sys.modules[__name__].__class__ = _CallableModule

if __name__ == "__main__":
    sys.exit(main())
