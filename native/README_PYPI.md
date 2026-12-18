# reachy-mini-safeshell-native

**Community project, not affiliated with or endorsed by Pollen Robotics.**

Optional native extension for [reachy-mini-safeshell](https://pypi.org/project/reachy-mini-safeshell/): the head/shell
clearance (parry3d GJK/EPA) and the per-tick safety filter, written in Rust. Install it with
`pip install "reachy-mini-safeshell[native]"`; the import name is `reachy_mini_safeshell_native`. It carries no geometry:
the shapes are passed in from Python. Apache-2.0.
