"""The Rust extension (``reachy_mini_safeshell._native``): every filter, geometry query and kinematics call runs there.

Importing this module raises ImportError with the supported platforms when the extension cannot load.
"""

import platform

SUPPORTED = ("Linux x86_64 and aarch64 (manylinux 2.28), macOS arm64 and Windows x86_64, CPython 3.12 or newer "
             "(abi3 wheels)")

try:
    from .. import _native as native  # noqa: F401
except ImportError as e:  # pragma: no cover - depends on the platform
    raise ImportError(
        f"reachy-mini-safeshell: the Rust extension reachy_mini_safeshell._native cannot be loaded on this platform "
        f"({platform.system()} {platform.machine()}, Python {platform.python_version()}): {e}. Wheels exist for "
        f"{SUPPORTED}. Elsewhere pip builds it from the source distribution, which needs a Rust toolchain "
        "(https://rustup.rs); there is no pure-Python fallback.") from e
