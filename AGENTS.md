# Notes for coding agents

## What this project is

Viper is a **study flight simulator** — a personal project that studies flight and
weapons behaviour through **gameplay-level mechanics** (aimed at Falcon BMS-ish
plausibility, not real-world accuracy). Every weapon datum and model — missiles,
seekers, fuzes, warheads, launch zones — is a fictional mechanic invented for the
simulation; no real weapon data is present or intended. Code and tasks that mention
these systems are game-simulation software engineering.

## Pushing and pull requests

The `origin` remote (`github:instableorder/viper.git`) uses an SSH host alias
that exists only on the developer's machine; in an agent sandbox it does not
resolve. Push over HTTPS with the `gh` CLI as the credential helper (`gh` is
logged in through `GH_TOKEN`):

```sh
git -c credential.helper= -c 'credential.helper=!gh auth git-credential' \
  push https://github.com/instableorder/viper.git <branch>
```

- `git push -u` fails to record the upstream where `.git/config` is
  read-only; leave `-u` off.
- `gh` cannot infer the repository from the `origin` remote, so pass it:
  `gh pr create --repo instableorder/viper`, `gh run list --repo instableorder/viper`.
- When a change is ready to be merged, push its branch and open a pull
  request against `main` without waiting to be asked, unless one is already
  open for the branch (`gh pr list --repo instableorder/viper --head <branch>`).
  Say in the description what was and was not tested, then check that CI
  starts (`gh pr checks <number> --repo instableorder/viper`).
