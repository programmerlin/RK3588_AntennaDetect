case "${TARGET_SOC:-rk3568}" in
    rk3568|rk3588)
        ;;
    *)
        printf 'Unsupported TARGET_SOC: %s\n' "$TARGET_SOC" >&2
        return 1
        ;;
esac

export TARGET_SOC="${TARGET_SOC:-rk3568}"
PLATFORMS_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source "$PLATFORMS_DIR/$TARGET_SOC/toolchain.sh"
export PATH="$TOOLCHAIN_ROOT/bin:$PATH"
export LD_LIBRARY_PATH="$TOOLCHAIN_ROOT/lib64${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

for compiler in "$CC" "$CXX"; do
    if [[ ! -x "$compiler" ]]; then
        printf 'Compiler not found: %s\n' "$compiler" >&2
        return 1
    fi
done

for compiler in "$CC" "$CXX"; do
    if [[ "$("$compiler" -dumpmachine)" != aarch64* ]]; then
        printf 'Not an AArch64 compiler: %s\n' "$compiler" >&2
        return 1
    fi
done

PLATFORM_SYSROOT="$("$CC" -print-sysroot)" || return 1
if [[ -n "$PLATFORM_SYSROOT" && ! -d "$PLATFORM_SYSROOT" ]]; then
    printf 'Sysroot not found: %s\n' "$PLATFORM_SYSROOT" >&2
    return 1
fi
export PLATFORM_SYSROOT
