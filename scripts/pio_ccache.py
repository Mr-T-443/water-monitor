"""PlatformIO pre-build hook to wrap Xtensa compilers with ccache if present."""

import os
import shutil

Import("env")  # type: ignore  # noqa: F821

from SCons.Script import COMMAND_LINE_TARGETS  # type: ignore


def _find_real_compiler(name, path_env):
    """Locate compiler binary in PATH, returning None if already ccache."""
    resolved = shutil.which(name, path=path_env)
    if not resolved:
        return None
    if os.path.basename(os.path.realpath(resolved)) == "ccache":
        return None
    return resolved


def _ensure_symlink(link_path, target_path):
    """Atomically create or update a ccache symlink wrapper."""
    if os.path.islink(link_path) and os.readlink(link_path) == target_path:
        return
    tmp_path = "%s.tmp.%d" % (link_path, os.getpid())
    try:
        os.symlink(target_path, tmp_path)
        os.replace(tmp_path, link_path)
    finally:
        if os.path.lexists(tmp_path):
            os.unlink(tmp_path)


def _setup_ccache(build_env):
    """Prepend a ccache symlink directory to ENV['PATH'] when available."""
    if "compiledb" in COMMAND_LINE_TARGETS or build_env.IsIntegrationDump():
        return
    ccache_bin = shutil.which("ccache")
    if not ccache_bin:
        return

    compilers = (
        "xtensa-lx106-elf-gcc",
        "xtensa-lx106-elf-g++",
        "xtensa-lx106-elf-cc",
        "xtensa-lx106-elf-c++",
    )
    path_env = build_env["ENV"].get("PATH", "")
    core_dir = build_env.subst("$PROJECT_CORE_DIR")
    wrapper_dir = os.path.join(core_dir, ".cache", "ccache-bin")
    os.makedirs(wrapper_dir, exist_ok=True)

    linked_any = False
    for compiler in compilers:
        if _find_real_compiler(compiler, path_env):
            _ensure_symlink(os.path.join(wrapper_dir, compiler), ccache_bin)
            linked_any = True

    if linked_any:
        build_env.PrependENVPath("PATH", wrapper_dir)


_setup_ccache(env)  # noqa: F821
