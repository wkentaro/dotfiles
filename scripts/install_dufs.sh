#!/bin/bash

set -e

VERSION=v0.47.0
EXPECTED_VERSION="dufs 0.47.0"

install_dufs() {
  case "$(uname -m)" in
    x86_64|amd64)
      arch=x86_64
      checksum=c715c44b195f6133ca0f47e6fdc8d6015ec64b7fd9ac8e1c578ca23a92206aa4
      ;;
    aarch64|arm64)
      arch=aarch64
      checksum=faf1c961ad47c5d636b14956b6279e1278453517cd5d3c274d21d522b495800a
      ;;
    *) echo "Unsupported arch: $(uname -m)" >&2; exit 1 ;;
  esac

  asset="dufs-${VERSION}-${arch}-unknown-linux-musl.tar.gz"

  tmp_path=$(mktemp -d)
  trap 'rm -rf "$tmp_path"' EXIT

  curl -fL "https://github.com/sigoden/dufs/releases/download/${VERSION}/${asset}" -o "${tmp_path}/${asset}"
  printf '%s  %s\n' "$checksum" "${tmp_path}/${asset}" | shasum -a 256 -c -
  tar -xzf "${tmp_path}/${asset}" -C "$tmp_path" dufs

  mkdir -p "$HOME/.local/bin"
  install -m 0755 "${tmp_path}/dufs" "$HOME/.local/bin/dufs"
}

if [ "$(uname)" = Linux ] && [ "$("$HOME/.local/bin/dufs" --version 2>/dev/null)" != "$EXPECTED_VERSION" ]; then
  install_dufs
fi
