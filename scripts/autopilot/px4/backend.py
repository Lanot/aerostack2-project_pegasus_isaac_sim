# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Per-vehicle PX4 launch environment for a Pegasus swarm (import after Kit starts)."""
import os
from pathlib import Path
from scripts.autopilot.rangefinder import RangefinderMavlinkMixin

from pegasus.simulator.logic.backends.px4_mavlink_backend import PX4MavlinkBackend
from pegasus.simulator.logic.backends.tools.px4_launch_tool import PX4LaunchTool


class NamespacedPX4Backend(RangefinderMavlinkMixin, PX4MavlinkBackend):
    def __init__(self, config, namespace):
        super().__init__(config)
        self.dds_namespace = namespace

    def start(self):
        if self._is_running:
            return

        if self.px4_autolaunch and self.px4_tool is None:
            # The upstream tool keeps os.environ by reference. Give each process
            # its own snapshot so drone2 cannot overwrite drone0's namespace.
            previous_model = os.environ.get('PX4_SIM_MODEL')
            try:
                tool = PX4LaunchTool(self.px4_dir, self._vehicle_id, self.px4_vehicle_model)
                tool.environment = dict(tool.environment)
            finally:
                if previous_model is None:
                    os.environ.pop('PX4_SIM_MODEL', None)
                else:
                    os.environ['PX4_SIM_MODEL'] = previous_model

            # rcS sources px4-rc.mavlink through PATH. Prepend our directory
            # only for this PX4 subprocess, preserving the simulator environment.
            startup_dir = Path(__file__).resolve().parents[3] / 'config/px4/init.d-posix'
            tool.environment['PATH'] = os.pathsep.join((
                str(startup_dir), tool.environment.get('PATH', os.defpath),
            ))

            tool.environment['PX4_UXRCE_DDS_NS'] = self.dds_namespace
            self.px4_tool = tool

            try:
                tool.launch_px4()
            except Exception:
                self.px4_tool = None
                raise

        # With px4_tool populated, the parent starts communication without
        # launching a second process. Its stop() remains responsible for cleanup.
        super().start()
