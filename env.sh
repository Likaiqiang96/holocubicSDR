# HoloCubicSDR build environment
#
#   source ./env.sh
#   cd firmware && $IDFPY $IDF_PATH/tools/idf.py build
#
# The toolchain is expected under toolchain/ (see README). If you already have
# ESP-IDF installed elsewhere, export IDF_PATH / IDF_TOOLS_PATH before sourcing
# this file and it keeps your values.
HOLO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

export IDF_PATH="${IDF_PATH:-$HOLO_ROOT/toolchain/esp-idf}"
export IDF_TOOLS_PATH="${IDF_TOOLS_PATH:-$HOLO_ROOT/toolchain/espressif}"

# Locate the Xtensa toolchain and ninja regardless of their version suffix.
for d in "$IDF_TOOLS_PATH"/tools/xtensa-esp-elf/*/xtensa-esp-elf/bin; do
    [ -d "$d" ] && TOOLCHAIN_BIN="$d"
done
for d in "$IDF_TOOLS_PATH"/tools/ninja/*; do
    [ -d "$d" ] && NINJA_BIN="$d"
done
export PATH="${TOOLCHAIN_BIN:+$TOOLCHAIN_BIN:}${NINJA_BIN:+$NINJA_BIN:}$IDF_PATH/tools:$PATH"

# Some checkouts have the IDF submodule directories filled manually (no git
# metadata); skip cmake's git submodule check in that case.
export IDF_SKIP_CHECK_SUBMODULES=1

# Use the IDF python venv (idf.py needs click etc.).
export IDF_PYTHON_ENV_PATH="${IDF_PYTHON_ENV_PATH:-$IDF_TOOLS_PATH/python_env/idf5.4_py3.13_env}"
IDFPY="${IDFPY:-$IDF_PYTHON_ENV_PATH/bin/python}"
alias idfpy='$IDFPY $IDF_PATH/tools/idf.py'
