#!/usr/bin/env bash
# Sync the vendored Qualisys C++ SDK with a tag of https://github.com/qualisys/qualisys_cpp_sdk.
#
#   ./sync_qualisys_sdk.sh <tag>     copy the library sources of <tag> and record it in the README
#   ./sync_qualisys_sdk.sh --check   verify the vendored files are exactly the recorded tag's
#
# Only the library sources are vendored: upstream's examples, Tests/ (doctest, which needs
# CMake < 4) and project files are not built here.
set -euo pipefail

DIR=$(cd "$(dirname "$0")/qualisys_cpp_sdk" && pwd)
URL=https://github.com/qualisys/qualisys_cpp_sdk
FILES="Deserializer.cpp Deserializer.h LICENSE.md Network.cpp Network.h RTPacket.cpp RTPacket.h
  RTProtocol.cpp RTProtocol.h Serializer.cpp Serializer.h Settings.cpp Settings.h
  SettingsDeserializer.cpp SettingsDeserializer.h SettingsSerializer.cpp SettingsSerializer.h
  External/tinyxml2/tinyxml2.cpp External/tinyxml2/tinyxml2.h External/tinyxml2/LICENSE.txt"

if [ "${1:-}" = --check ]; then
  TAG=$(sed -n '1s/.*(\(.*\)).*/\1/p' "$DIR/README.md")
else
  TAG=${1:?usage: $0 <tag> | --check}
fi
[ -n "$TAG" ] || { echo "no tag recorded in $DIR/README.md" >&2; exit 1; }

TMP=$(mktemp -d)
trap 'rm -rf "$TMP"' EXIT
git clone -q --depth 1 --branch "$TAG" "$URL" "$TMP/sdk" 2>/dev/null ||
  { echo "cannot clone tag $TAG of $URL" >&2; exit 1; }

if [ "${1:-}" = --check ]; then
  bad=0
  for f in $FILES; do
    cmp -s "$TMP/sdk/$f" "$DIR/$f" || { echo "differs from $TAG: $f"; bad=1; }
  done
  [ $bad = 0 ] && echo "vendored SDK matches $TAG"
  latest=$(git ls-remote --tags --sort=v:refname "$URL" 'rt_protocol_*' | tail -n 1 | sed 's|.*refs/tags/||')
  [ "$latest" = "$TAG" ] || echo "note: newer upstream tag available: $latest"
  exit $bad
fi

for f in $FILES; do
  mkdir -p "$DIR/$(dirname "$f")"
  cp "$TMP/sdk/$f" "$DIR/$f"
done
sed -i "1s/(.*)/($TAG)/; s/^\`[^\`]*\` ([^)]*)/\`$TAG\` ($(date +'%B %Y'))/" "$DIR/README.md"
echo "synced $TAG; build, run the tests and update the protocol minimum in sdk_qualisys_source.cpp"
