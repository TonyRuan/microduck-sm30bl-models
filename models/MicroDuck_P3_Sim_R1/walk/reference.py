"""Read the shared, immutable control implementation from the accompanying simulation folder."""
from importlib.util import module_from_spec,spec_from_file_location
from pathlib import Path
spec=spec_from_file_location('_p3_walk_feedback',Path(__file__).resolve().parents[1]/'simulation'/'feedback.py')
module=module_from_spec(spec)
spec.loader.exec_module(module)
TrimPolicy=module.TrimPolicy
