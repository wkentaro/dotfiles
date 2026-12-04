#!/bin/bash

set -e

service="$(dirname "$0")/../config/systemd/user/executor.service"
VERSION=$(sed -n 's/.*executor-selfhost:\([^ ]*\).*/\1/p' "$service")
EXPECTED_VERSION="executor v${VERSION}"

if [ "$(executor --version 2>/dev/null)" != "$EXPECTED_VERSION" ]; then
  npm install -g "executor@${VERSION}"
  if hash mise &>/dev/null; then
    mise reshim
  fi
  executor --version
fi
