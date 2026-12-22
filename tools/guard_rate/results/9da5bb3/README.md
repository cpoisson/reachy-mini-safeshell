Earlier runs on 9da5bb3 (before #35: causal memory 0.6 s, one gate floor), kept as a before/after reference only. Not
merged with the afbe52a results. Different protocol: the noise ensemble was 1 nm offsets (not schedule
realisations), there was an extra `u50s` schedule, and `head` is `head_slack` (the head rule minus its 0.3 mm
margin), judged with the study's lenient test (contact below -2.9 mm). `summary.json` came from an earlier version
of `report.py`.
