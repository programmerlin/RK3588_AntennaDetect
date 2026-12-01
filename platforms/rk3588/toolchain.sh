export TOOLCHAIN_ROOT="${RK3588_SDK_ROOT:-/home/elf/aarch64-buildroot-linux-gnu_sdk-buildroot}"
export QMAKE="${RK3588_QMAKE:-$TOOLCHAIN_ROOT/bin/qmake}"
export CC="$TOOLCHAIN_ROOT/bin/aarch64-buildroot-linux-gnu-gcc"
export CXX="$TOOLCHAIN_ROOT/bin/aarch64-buildroot-linux-gnu-g++"
