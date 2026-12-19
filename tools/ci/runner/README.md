# Self-hosted CI runner (rootless podman)

The Linux build jobs of `.github/workflows/ci.yml` (`linux` and
`clang-tidy`) can run on our own machine instead of GitHub's hosted
runners. Lint and Windows always stay on GitHub's.

The runner runs in an Ubuntu 24.04 container that has every package the jobs
need already installed, so a job neither runs `apt` nor restores caches from
GitHub. Three named volumes persist across restarts and image rebuilds:

| Volume                  | Holds                                              |
|-------------------------|----------------------------------------------------|
| `viper-runner-<n>`      | runner *n*'s registration with GitHub              |
| `viper-ci-ccache`       | the compiler cache, shared by all runners          |
| `viper-ci-fetchcontent` | fetched dependency sources, one directory per runner |

The package lists are shared with the hosted jobs: `tools/ci/apt-build.txt`
and `tools/ci/apt-test.txt`. After changing them, rebuild the image.

## Setup

Rootless podman, as your own user (or a dedicated one).

1. **Build the image** (from the repository root):

   ```sh
   podman build -t viper-runner -f tools/ci/runner/Containerfile tools/ci
   ```

2. **Register a runner.** In the repository: *Settings → Actions → Runners →
   New self-hosted runner*, copy the token from the `config.sh` line (valid
   for an hour, used once). Then:

   ```sh
   read -rs RUNNER_TOKEN && export RUNNER_TOKEN   # paste; keeps it out of history
   podman run --rm -it -e RUNNER_TOKEN \
     -e RUNNER_URL=https://github.com/<owner>/viper -e VIPER_RUNNER_NAME=viper-1 \
     -v viper-runner-1:/home/runner/state localhost/viper-runner register
   unset RUNNER_TOKEN
   ```

   The runner shows up under *Runners* as `viper-1`, offline, with the label
   `viper`.

3. **Start it as a systemd user service** (Podman Quadlet):

   ```sh
   mkdir -p ~/.config/containers/systemd
   cp tools/ci/runner/viper-runner@.container ~/.config/containers/systemd/
   ln -s viper-runner@.container ~/.config/containers/systemd/viper-runner@1.container
   systemctl --user daemon-reload
   systemctl --user start viper-runner@1
   loginctl enable-linger "$USER"   # start at boot, without a login
   ```

   Check: `systemctl --user status viper-runner@1`,
   `journalctl --user -u viper-runner@1 -f` (shows "Listening for Jobs").

4. **Switch the workflow over:** *Settings → Secrets and variables → Actions →
   Variables → New repository variable*, `VIPER_RUNNER` = `self-hosted`.
   Without the variable (or with any other value) every job runs on GitHub's
   hosted runners as before, so remove it to fall back, e.g. while the
   machine is off: jobs for an offline runner wait in the queue.

5. **Fork pull requests:** the workflow never sends them to this runner, but
   also set *Settings → Actions → General → Approval for running fork pull
   request workflows* to "Require approval for all external contributors".

## More runners

One runner takes one job at a time; the `linux` matrix (clang, gcc) and
`clang-tidy` are three jobs. For them to run in parallel, register
`viper-2`, `viper-3` (step 2 with that name and volume) and add the
`viper-runner@2.container` and `@3` symlinks (step 3).

## Updating

- **Packages or Containerfile changed:** rebuild (step 1), then
  `systemctl --user restart 'viper-runner@*'`. Registrations, cache and
  sources survive.
- **New runner release:** the runner updates itself, but only inside the
  running container; set `RUNNER_VERSION` and `RUNNER_SHA256` (from the
  release page) in the Containerfile and rebuild so it does not do so on
  every start.
- **Remove a runner:** stop and delete its symlink, remove it under
  *Settings → Actions → Runners*, then `podman volume rm viper-runner-<n>`.

## Notes

- Jobs run as the unprivileged `runner` user without sudo, inside a rootless
  container. A job can still change what the next one sees through the shared
  volumes (ccache, dependency sources), which is why fork pull requests never
  get here.
- No GPU is used: the window, screenshot and VR tests draw with lavapipe
  under Xvfb, as on the hosted runners, so the screenshots match the goldens.
- To limit the CPU and memory one runner takes, uncomment `PodmanArgs` in
  `viper-runner@.container`.
