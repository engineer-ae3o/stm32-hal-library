#!/bin/bash
set -euo pipefail

FILES=$(git ls-files '*.c' '*.cc' '*.cpp' '*.h' '*.hpp')
[ -z "$FILES" ] || echo "$FILES" | xargs clang-format --style=file --dry-run --Werror
