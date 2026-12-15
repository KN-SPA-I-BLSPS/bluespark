#!/usr/bin/env bash
# =============================================================================
# test-session.sh: switch to today's test branch tests/<YYYY-MM-DD>.
# Creates it from origin/main if it does not exist yet, otherwise joins it.
#
# Uncommitted changes are carried over to the branch.
# =============================================================================
set -euo pipefail
cd "$(dirname "$(realpath "$0")")/.."

BRANCH="tests/$(date +%F)${1:+-$1}"

git fetch --quiet origin

if [ "$(git branch --show-current)" = "$BRANCH" ]; then
    echo "Already on $BRANCH"
elif git show-ref --verify --quiet "refs/heads/$BRANCH"; then
    git switch "$BRANCH"
elif git show-ref --verify --quiet "refs/remotes/origin/$BRANCH"; then
    git switch --track "origin/$BRANCH"
else
    git switch -c "$BRANCH" origin/main
    echo "Created $BRANCH from origin/main"
fi

if git show-ref --verify --quiet "refs/remotes/origin/$BRANCH"; then
    git pull --rebase --autostash --quiet origin "$BRANCH"
else
    git push --quiet -u origin "$BRANCH"
    echo "Pushed $BRANCH to origin"
fi

echo "On $BRANCH. Commit here; push with: git push"
