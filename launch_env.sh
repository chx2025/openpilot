#!/usr/bin/env bash

export OMP_NUM_THREADS=1
export MKL_NUM_THREADS=1
export NUMEXPR_NUM_THREADS=1
export OPENBLAS_NUM_THREADS=1
export VECLIB_MAXIMUM_THREADS=1

# models get lower priority than ui
# - ui is ~5ms
# - modeld is 20ms
# - DM is 10ms
# in order to run ui at 60fps (16.67ms), we need to allow
# it to preempt the model workloads. we have enough
# headroom for this until ui is moved to the CPU.
export QCOM_PRIORITY=12

if [ -z "$AGNOS_VERSION" ]; then
  export AGNOS_VERSION="20.8"
fi

# dragonpilot: vendored libs (ffmpeg, libusb, acados, libyuv, ...) are installed by
# pip into <pkg>/install/lib under the venv, but AGNOS's read-only root has no dev
# packages. The C++ binaries (loggerd, encoderd, bootlog, pandad_tici, ...) link
# against them at build time via SConstruct LIBPATH, so expose those dirs to the
# runtime loader or they exit 127 (libavformat.so.61 / libusb-1.0 not found).
VENV_SITE="/usr/local/venv/lib/python3.12/site-packages"
export LD_LIBRARY_PATH="${LD_LIBRARY_PATH:+$LD_LIBRARY_PATH:}$VENV_SITE/ffmpeg/install/lib:$VENV_SITE/libusb/install/lib:$VENV_SITE/acados/install/lib:$VENV_SITE/libyuv/install/lib:$VENV_SITE/libjpeg/install/lib:$VENV_SITE/zstd/install/lib:$VENV_SITE/bzip2/install/lib:$VENV_SITE/capnproto/install/lib:$VENV_SITE/json11/install/lib:$VENV_SITE/ncurses/install/lib:$VENV_SITE/zeromq/install/lib"

export STAGING_ROOT="/data/safe_staging"
