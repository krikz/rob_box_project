"""rob_box_supervisor — Avatar Supervisor (single coordinator for Quest/Telegram clients).

Two nodes (`docs/adr/0028-avatar-supervisor.md`, ADR-0051 §2.2): ``avatar_arbiter``
(who holds the wheel, dead-man, ``/avatar/state``) and ``avatar_supervisor``
(operator agent TARS and the voice of the operator).

Public surface of the package itself is intentionally small:
    - ``__version__`` (semver string, sync'd with ``package.xml``/``setup.py``)
    - the ``rob_box_supervisor.supervisor_node`` console-script module
      (its ``main()`` is the entry point declared in ``setup.py``).
"""

__version__ = "0.1.0"
