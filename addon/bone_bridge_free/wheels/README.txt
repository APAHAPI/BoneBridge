pyserial 3.5

Bundled so the add-on runs in Blender with no separate install. This is the
unmodified release from PyPI: https://pypi.org/project/pyserial/3.5/

pyserial is BSD-3-Clause licensed, Copyright (c) 2001-2020 Chris Liechti.

The add-on lists this wheel in blender_manifest.toml, so Blender installs it
into the extension's own site-packages when the zip is installed. If that step
does not run, for example with a legacy add-on install, the add-on loads the
wheel from this folder directly.
