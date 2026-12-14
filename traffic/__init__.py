"""Traffic simulation backends and controllers."""
import importlib.util as _importlib_util
import os as _os

def _let_windows_find_libsumos_dlls():
    """On Windows, libsumo's compiled module needs the DLLs in the eclipse-sumo wheel's bin folder. libsumo only adds
    that folder when SUMO_HOME points there, and since sumo-data is installed beside it (a dependency of both wheels)
    it takes sumo-data's folder, which has no DLLs: `import libsumo` then fails with "DLL load failed" on a clean
    install. Adding eclipse-sumo's bin to the DLL search path, before anything imports libsumo, fixes that without
    changing SUMO_HOME. Nothing happens on other systems or where eclipse-sumo is not installed."""
    if not hasattr(_os, 'add_dll_directory'):
        return
    spec = _importlib_util.find_spec('sumo')
    for folder in (spec.submodule_search_locations or []) if spec else []:
        binary = _os.path.join(folder, 'bin')
        if _os.path.exists(_os.path.join(binary, 'z.dll')):
            _os.add_dll_directory(_os.path.abspath(binary))
            return


_let_windows_find_libsumos_dlls()

__all__ = ["SumoBackend", "VehicleCommand"]


def __getattr__(name):
    # Sensor-only utilities must remain importable before the live runner adds
    # SUMO's tools directory to sys.path. Load the legacy backend on demand.
    if name in __all__:
        from . import sumo_backend
        return getattr(sumo_backend, name)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")

