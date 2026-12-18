#!/usr/bin/env bash
# Preview a release by default. Only --push creates and publishes a tag.
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")/.."

fail() { echo "$*" >&2; exit 1; }
version=${1:-}
mode=${2:---preview}
[[ $# -le 2 && $mode =~ ^--(preview|push|verify)$ ]] ||
    fail "Usage: scripts/release.sh vX.Y.Z[-prerelease] [--push]"
[[ $version =~ ^v[0-9]+\.[0-9]+\.[0-9]+(-[a-zA-Z0-9-]+(\.[a-zA-Z0-9-]+)*)?$ ]] ||
    fail "Expected a release tag such as v1.2.3 or v1.2.3-beta.1"

if [[ $mode == --verify ]]; then
    # Actions checks out the pushed tag with full history, including origin/main.
    [[ $GITHUB_REF == "refs/tags/$version" ]] || fail "Expected a tag push"
    target=$(git rev-parse --verify "refs/tags/$version^{commit}")
    [[ $target == "$GITHUB_SHA" && $target == "$(git rev-parse HEAD)" ]] ||
        fail "Tag no longer matches the triggering commit"
    [[ $target == "$(git rev-parse --verify refs/remotes/origin/main)" ]] ||
        fail "Release tags must point to the current origin/main tip"
    exit 0
fi

[[ $(git branch --show-current) == main ]] || fail "Switch to main first"
changes=$(git status --porcelain)
[[ -z $changes ]] || fail "Use a clean main checkout"
git fetch --no-tags origin refs/heads/main:refs/remotes/origin/main
target=$(git rev-parse --verify refs/remotes/origin/main)
[[ $(git rev-parse HEAD) == "$target" ]] || fail "Local main differs from origin/main"
ref="refs/tags/$version"
if git show-ref --verify --quiet "$ref"; then fail "Local tag already exists"; fi
existing=$(git ls-remote --refs origin "$ref")
[[ -z $existing ]] || fail "Remote tag already exists"
echo "Release $version from origin/main at $target"
if [[ $mode == --push ]]; then
    git tag -a "$version" "$target" -m "Release $version"
    git push --no-follow-tags origin "$ref:$ref"
fi
