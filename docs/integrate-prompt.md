# Coding-agent prompt

Paste this into your coding agent, from the root of your Reachy Mini app. The details it needs are in the
[integration guide](integration.md).

```text
Add reachy-mini-safeshell to this Reachy Mini app so the robot's head and rods stop hitting its body shell.
Read https://raw.githubusercontent.com/cpoisson/reachy-mini-safeshell/main/README.md, then
https://raw.githubusercontent.com/cpoisson/reachy-mini-safeshell/main/docs/integration.md, and follow them.

Everything else must stay as it is: which moves play and when, their timing, sounds, antennas, face tracking,
speech wobble and the control loop's rate. Do not change the app's reachy_mini version.

Test it without the robot. Then tell me what you changed, which of the app's moves hit the shell before and
after, and which motions SafeShell does not cover. Do not move the robot: I will run that test.
```
