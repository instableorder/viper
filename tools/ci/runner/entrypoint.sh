#!/bin/bash
# Entry point of the viper-runner image (Containerfile, README.md).
#
#   register  configure the runner with GitHub once and keep its credentials
#             in /home/runner/state (a named volume); needs RUNNER_URL,
#             RUNNER_TOKEN (Settings > Actions > Runners > New self-hosted
#             runner) and VIPER_RUNNER_NAME.
#   run       start the registered runner (the default).
set -euo pipefail

cd /home/runner/actions-runner
state=/home/runner/state
files=(.runner .credentials .credentials_rsaparams)

case "${1:-run}" in
register)
    : "${RUNNER_URL:?set RUNNER_URL, e.g. https://github.com/<owner>/<repo>}"
    : "${RUNNER_TOKEN:?set RUNNER_TOKEN to the registration token from GitHub}"
    : "${VIPER_RUNNER_NAME:?set VIPER_RUNNER_NAME, e.g. viper-1}"
    ./config.sh --unattended --replace \
        --url "$RUNNER_URL" --token "$RUNNER_TOKEN" \
        --name "$VIPER_RUNNER_NAME" --labels viper \
        --work /home/runner/work
    cp -a "${files[@]}" "$state/"
    echo "Registered $VIPER_RUNNER_NAME; credentials saved in $state."
    ;;
run)
    if [[ ! -f $state/.runner ]]; then
        echo "Not registered: run this image with 'register' first (README.md)." >&2
        exit 2
    fi
    # The runner reads its registration from its own directory; the copies
    # in the volume survive image rebuilds.
    for f in "${files[@]}"; do
        cp -a "$state/$f" .
    done
    exec ./run.sh
    ;;
*)
    echo "usage: viper-runner [register|run]" >&2
    exit 2
    ;;
esac
