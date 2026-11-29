from .voxec import *

# IfcOpenShell 0.9 loads schema/mapping plugins at runtime. Audited wheels
# include them separately from the linked core libraries.
from pathlib import Path as _Path
_plugin_directory = _Path(__file__).with_name('_ifc_plugins')
if _plugin_directory.is_dir() and 'configure_ifc_plugin_directory' in globals():
    configure_ifc_plugin_directory(str(_plugin_directory))

import multiprocessing

default_VOXELSIZE = 0.05
default_CHUNKSIZE = 16
default_THREADS = multiprocessing.cpu_count()
SILENT = False

def run(name, *args, **kwargs):
	ctx = context()
	ctx.set('VOXELSIZE', default_VOXELSIZE)
	ctx.set('CHUNKSIZE', default_CHUNKSIZE)
	ctx.set('THREADS', default_THREADS)
	return run_(name, args, kwargs, ctx, SILENT)
