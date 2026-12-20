# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Compatibility import; PX4 implementation lives in autopilot.px4.backend.

As before, import only after Kit and the Pegasus extension have started.
"""

from scripts.autopilot.px4.backend import NamespacedPX4Backend

__all__ = ['NamespacedPX4Backend']
