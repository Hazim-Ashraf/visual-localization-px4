"""Locates this project's results/ directory. Walks up from wherever __file__
resolves to (with symlink-install this is the source tree even when imported
via the installed console script) looking for the project root, identified by
having both README.md and src/ -- falls back to a home-directory location only
if that search fails (e.g. a non-symlink install with no source tree present)."""
from pathlib import Path


def project_results_dir():
    for candidate in Path(__file__).resolve().parents:
        if (candidate / 'README.md').is_file() and (candidate / 'src').is_dir():
            return candidate / 'results'
    return Path.home() / 'visual_localization_results'
