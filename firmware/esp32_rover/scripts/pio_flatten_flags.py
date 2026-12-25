"""PlatformIO pre-script: flatten compiler flags and expose include paths to micro-ROS.

espressif32 8.x (Arduino-ESP32 4.x) appends compiler flags as nested lists
(``CFLAGS=[load_flags(...)]``) while micro_ros_platformio's bundled
``extra_script.py`` does ``' '.join(env['CFLAGS'])`` when generating its CMake
toolchain file, which raises ``TypeError: sequence item 0: expected str
instance, list found``. It also only forwards CFLAGS/CXXFLAGS/CCFLAGS to the
micro-ROS CMake build, dropping PlatformIO's ``CPPPATH`` entries; Arduino-ESP32
4.x needs the board memory-type include dir (``dio_qspi/include``) to resolve
the generated ``sdkconfig.h``.

This pre-script flattens the flags (handling SCons ``CLVar``) and appends the
expanded ``CPPPATH`` include flags for the micro-ROS library builder without
patching the downloaded third-party library.
"""

import builtins
import sys

_FLAG_KEYS = ("CFLAGS", "CXXFLAGS", "CCFLAGS", "ASPPFLAGS")


def _flatten(value):
    if isinstance(value, str):
        return [value]
    if hasattr(value, "__iter__"):
        out = []
        for item in value:
            if isinstance(item, str):
                out.append(item)
            elif hasattr(item, "__iter__"):
                out.extend(_flatten(item))
            else:
                out.append(str(item))
        return out
    return [str(value)]


def _platformio_cpppath_flags(env):
    flags = []
    for path in env.get("CPPPATH") or []:
        expanded = str(path)
        if "__get_board_memory_type" in expanded:
            board = env.BoardConfig()
            try:
                memory_type = board.get("build.memory_type")
            except KeyError:
                try:
                    flash_mode = board.get("build.flash_mode")
                except KeyError:
                    flash_mode = "dio"
                try:
                    psram_type = board.get("build.psram_type")
                except KeyError:
                    psram_type = "qspi"
                memory_type = "%s_%s" % (flash_mode, psram_type)
            expanded = expanded.replace("${__get_board_memory_type(__env__)}", memory_type)
        expanded = env.subst(expanded)
        if expanded and "${" not in expanded:
            flags.append("-I" + expanded)
    return flags


def _patch_cmake_toolchain(library_builder):
    orig_init = library_builder.CMakeToolchain.__init__
    if getattr(orig_init, "_strips_ndebug", False):
        return

    def _init(self, path, *args, **kwargs):
        orig_init(self, path, *args, **kwargs)
        with open(self.path, "a") as handle:
            handle.write(
                '\nset(CMAKE_C_FLAGS_RELEASE "-O3" CACHE STRING "" FORCE)\n'
                'set(CMAKE_CXX_FLAGS_RELEASE "-O3" CACHE STRING "" FORCE)\n'
            )

    _init._strips_ndebug = True
    library_builder.CMakeToolchain.__init__ = _init


def _patch_microros_toolchain(lib_path):
    """Strip -DNDEBUG from CMake Release flags for the micro-ROS MCU build.

    Arduino-ESP32 4.x newlib assert.h evaluates assert() arguments even when
    NDEBUG is defined (CONFIG_COMPILER_ASSERT_NDEBUG_EVALUATE), while
    rosidl_runtime_c guards its EXPECTED_HASH tables with #ifndef NDEBUG.
    CMake's -DCMAKE_BUILD_TYPE=Release appends CMAKE_<LANG>_FLAGS_RELEASE
    (-O3 -DNDEBUG) after CMAKE_<LANG>_FLAGS, so a -UNDEBUG in CFLAGS is
    overridden. Forcing the Release flags to -O3 keeps Release optimization
    without defining NDEBUG.
    """
    lib_dir = str(lib_path)
    added = False
    if lib_dir not in sys.path:
        sys.path.insert(0, lib_dir)
        added = True
    try:
        from microros_utils import library_builder
    except ImportError:
        # On a fresh PlatformIO venv, micro_ros_platformio installs pyyaml
        # during extra_script.py *before* importing library_builder. Intercept
        # that import so the patch also works on clean environments.
        if getattr(builtins.__import__, "_patches_microros", False):
            return
        real_import = builtins.__import__

        def _import(name, globals=None, locals=None, fromlist=(), level=0):
            mod = real_import(name, globals, locals, fromlist, level)
            if name == "microros_utils.library_builder":
                _patch_cmake_toolchain(mod)
                builtins.__import__ = real_import
            elif name == "microros_utils" and fromlist and "library_builder" in fromlist:
                lb = getattr(mod, "library_builder", None)
                if lb is not None:
                    _patch_cmake_toolchain(lb)
                    builtins.__import__ = real_import
            return mod

        _import._patches_microros = True
        builtins.__import__ = _import
        return
    finally:
        if added and lib_dir in sys.path:
            sys.path.remove(lib_dir)

    _patch_cmake_toolchain(library_builder)


def _patch_piolib(piolib):
    original = piolib.LibBuilderBase.process_extra_options
    if getattr(original, "_flattens_flags", False):
        return

    def _process_extra_options(self):
        lib_path = getattr(self, "path", "")
        is_microros = "micro_ros_platformio" in str(lib_path).replace("\\", "/")
        include_flags = _platformio_cpppath_flags(self.env) if is_microros else []
        for key in _FLAG_KEYS:
            value = self.env.get(key)
            if value is None:
                continue
            flat = _flatten(value)
            if key in ("CFLAGS", "CXXFLAGS"):
                flat = include_flags + flat
            self.env[key] = flat
        if is_microros:
            _patch_microros_toolchain(lib_path)
        return original(self)

    _process_extra_options._flattens_flags = True
    piolib.LibBuilderBase.process_extra_options = _process_extra_options


# SCons loads the PlatformIO "piolib" tool as a top-level module (import piolib)
# in addition to the packaged platformio.builder.tools.piolib module; patch all
# loaded copies so library builders see the flattened flags regardless.
_patched = 0
for _module in list(sys.modules.values()):
    _file = getattr(_module, "__file__", "") or ""
    if _file.replace("\\", "/").endswith("platformio/builder/tools/piolib.py"):
        if hasattr(_module, "LibBuilderBase"):
            _patch_piolib(_module)
            _patched += 1

if not _patched:
    from platformio.builder.tools import piolib as _piolib

    _patch_piolib(_piolib)
