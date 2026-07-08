"""Allow ``python3 -m museum_pointing_selector_gui`` to launch the GUI.

This is a thin shim that delegates to :func:`museum_pointing_selector_gui.app.main`
so the package can be invoked under both forms:

* ``ros2 run museum_pointing_selector_gui museum_annotator_gui``  (console script)
* ``python3 -m museum_pointing_selector_gui``  (module shim, this file)
"""

from museum_pointing_selector_gui.app import main

raise SystemExit(main())
