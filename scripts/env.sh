#!/usr/bin/env bash
# Source this file to use project-local runtime dependencies.
STEREO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DEPS="$STEREO_ROOT/deps/root/usr"
if [[ -d "$DEPS/lib/x86_64-linux-gnu" ]]; then
    export PATH="$DEPS/bin:$PATH"
    export LD_LIBRARY_PATH="$DEPS/lib:$DEPS/lib/x86_64-linux-gnu:$DEPS/lib/x86_64-linux-gnu/blas:$DEPS/lib/x86_64-linux-gnu/lapack${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
    export GST_PLUGIN_PATH="$DEPS/lib/x86_64-linux-gnu/gstreamer-1.0${GST_PLUGIN_PATH:+:$GST_PLUGIN_PATH}"
    export GST_REGISTRY="$STEREO_ROOT/deps/gstreamer-registry.bin"
    export GI_TYPELIB_PATH="$DEPS/lib/x86_64-linux-gnu/girepository-1.0${GI_TYPELIB_PATH:+:$GI_TYPELIB_PATH}"
fi
