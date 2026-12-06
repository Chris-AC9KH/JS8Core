#!/bin/zsh
# (C) 2025 Chris Olson AC9KH
# Licenced under the MIT License
# This script may be redistributed or modified as desired but this copyright notice must stay intact.

# Packages JS8Core with non-essential files stripped, creating a drop-in tarball for Xcode projects
# that link the JS8Core headers and statically compile JS8Core with SwiftUI/Objective-C bridge code

emulate -L zsh
setopt ERR_EXIT NO_UNSET PIPE_FAIL

SRC_DIR="${1:-.}"
SCRIPT_NAME="${0:t}"
VERSION_HEADER="$SRC_DIR/include/js8core/version.hpp"

# Extract MAJOR.MINOR.PATCH from version.hpp if present
if [[ -f "$VERSION_HEADER" ]]; then
  MAJOR=$(awk '/^#define JS8CORE_VERSION_MAJOR / {print $3}' "$VERSION_HEADER")
  MINOR=$(awk '/^#define JS8CORE_VERSION_MINOR / {print $3}' "$VERSION_HEADER")
  PATCH=$(awk '/^#define JS8CORE_VERSION_PATCH / {print $3}' "$VERSION_HEADER")
  DEFAULT_OUT="JS8Core-${MAJOR}.${MINOR}.${PATCH}-xcode.tar.gz"
else
  DEFAULT_OUT="JS8Core-xcode.tar.gz"
fi

OUT_ARCHIVE="${2:-$DEFAULT_OUT}"
STAGE_DIR="$(mktemp -d)"

cleanup() {
  rm -rf "$STAGE_DIR"
}
trap cleanup EXIT

mkdir -p "$STAGE_DIR/JS8Core"

# LICENSE and NOTICE are preserved; the script itself and previous tarballs are excluded
rsync -a \
  --exclude="$SCRIPT_NAME" \
  --exclude='*.tar.gz' \
  --exclude='.git' \
  --exclude='.github' \
  --exclude='.gitignore' \
  --exclude='.gitattributes' \
  --exclude='.gitmodules' \
  --exclude='.DS_Store' \
  --exclude='.claude' \
  --exclude='tools/' \
  --exclude='docs/' \
  --exclude='cmake/' \
  --exclude='CMakeLists.txt' \
  --exclude='*.py' \
  --exclude='*.md' \
  "$SRC_DIR/" "$STAGE_DIR/JS8Core/"

COPYFILE_DISABLE=1 tar -czf "$OUT_ARCHIVE" -C "$STAGE_DIR" JS8Core

print -P "%F{green}Created $OUT_ARCHIVE%f"
