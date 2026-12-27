#!/bin/bash
set -euo pipefail

FILES=$(git ls-files '*.c' '*.cc' '*.cpp' '*.h' '*.hpp' ':(exclude)components/third-party')
[ -z "$FILES" ] || echo "$FILES" | xargs clang-format --style=file --dry-run --Werror
