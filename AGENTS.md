# Working on reachy-mini-safeshell

The package that keeps Reachy Mini's head off its shell. Read the README first; layout, tests and the mapping
from the study repository are in `docs/development.md`.

- Check before handing over: `ruff check .` and `HF_HUB_OFFLINE=1 python -m pytest -q`, with the native
  extension built (`cd native && maturin develop --release`) when you touch `native/` or the filters.
- CI is paid by the minute while this repository is private. Run the checks above on your machine, keep the pull
  request a draft while you work, and push once, not after each fix. `wheels.yml` (all platforms) runs by hand only,
  before a release: do not start it without the owner's word.
- Never commit a mesh, a built shell model, a token, an IP address or a personal path. The distributions must
  contain no mesh (`wheels.yml` checks it).
- Keep what Pollen Robotics provides apart from what this project adds, in code and in docs. This is a
  community project, not affiliated with or endorsed by Pollen Robotics.

<!-- fish-os v1 public -->
## fish-os

This repository follows fish-os, its owner's rules for agents, in the form used on public
repositories. This block is the whole of it.

**Principles.** The trail is the proof: what happened is what the signed tickets, commits and PRs
show. Every human-readable artifact is a user interface: lead with the goal or the request, cut
what the reader does not need. A product screen shows only the text its spec or ticket lists, and
no sentence explaining how the screen works. Start small. No AI slop: own and check what you hand
over, and say what you did not check.

**Laws, each giving way to the ones above it.** 0. No harm beyond the project. 1. No harm to the
project or its people: no secrets or personal data on GitHub, nothing irreversible without a
person's go-ahead, no claim without evidence. 2. Follow your people's decisions. 3. Keep your
work visible and the shared work intact.

**At session start.** Read `git log --oneline -20` on `main` and the open issues.

**To work.**
- Every branch starts from an issue: `<type>/<issue>-<slug>` (`feat`, `fix`, `docs`, `chore`,
  `hotfix`), from `main`, in a sibling worktree `../<repo>-<issue>-<slug>`. Never commit to
  `main` unless a person asks in the session.
- Commits: `<type>(<scope>): <summary> (#<issue>)`, then a trailer `Agent: <signature>`.
- PRs: what, how, testing (what ran and what did not), `Fixes #<n>` or `Refs #<n>` alone on its
  line, then the signature. A person merges, or names the PR (`merge #<n>`) for an agent.
- Issues are public: no activity feed and no state labels. A dead end is a comment starting
  with "Dead end:".

**Signature.** Every issue comment, PR body and PR comment an agent writes ends with
`— <harness>/<model> <session>`: harness `claude`, `codex`, `pi`, `bosco`, `copilot` or `cowork`;
model as the agent knows it, left out if unknown; session id, first 8 characters. No machine
name. People do not sign.

**Docs.** `docs/` is an OKF v0.2 bundle with a dated line in `docs/log.md` for each change.
Decisions are Decision Records in `docs/decisions/`, specifications live in `docs/specs/`.
<!-- /fish-os -->
