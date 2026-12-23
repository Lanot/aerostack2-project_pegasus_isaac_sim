# Copyright {YEAR} {COMPANY}
# {LICENSE}
"""Project-local Pegasus routing and optional SITL parameter-file support."""
import os
import json
from pathlib import Path
import shlex
import subprocess

from pegasus.simulator.logic.backends.ardupilot_mavlink_backend import ArduPilotMavlinkBackend
from pegasus.simulator.logic.backends.tools.ardupilot_launch_tool import ArduPilotLaunchTool
from .launch import sitl_command, sitl_message_intervals
from .cleanup import PROJECT_ROOT, PROJECT_TAG, INSTANCE_TAG, MARKER, cleanup
from scripts.autopilot.rangefinder import RangefinderMavlinkMixin


class ConfiguredLaunchTool(ArduPilotLaunchTool):
    def __init__(self, directory, vehicle_id, model, parameter_file):
        super().__init__(directory, vehicle_id, model)

        self.parameter_file = parameter_file
        self.environment = dict(self.environment)
        self.environment[PROJECT_TAG] = str(PROJECT_ROOT)
        self.environment[INSTANCE_TAG] = str(vehicle_id)

        (Path(self.root_fs.name) / MARKER).write_text(json.dumps({
            'project': str(PROJECT_ROOT), 'instance': vehicle_id,
        }))

        intervals = PROJECT_ROOT / 'config' / 'ardupilot' / 'message-intervals-chan0.txt'
        (Path(self.root_fs.name) / intervals.name).write_text(
            sitl_message_intervals(intervals.read_text(encoding='ascii')), encoding='ascii',
        )

    def kill_ardupilot(self):
        cleanup(instance=self.vehicle_id)
        if self.ardupilot_process is not None:
            try:
                self.ardupilot_process.wait(timeout=1)
            except subprocess.TimeoutExpired:
                self.ardupilot_process.terminate()
                try:
                    self.ardupilot_process.wait(timeout=1)
                except subprocess.TimeoutExpired:
                    self.ardupilot_process.kill()
                    self.ardupilot_process.wait(timeout=1)
            self.ardupilot_process = None

    def launch_ardupilot(self):
        self.ardupilot_process = subprocess.Popen(
            ['gnome-terminal', '--wait', '--', 'bash', '-c', shlex.join(sitl_command(self, self.parameter_file))],
            cwd=self.root_fs.name, shell=False, env=self.environment, preexec_fn=os.setsid,
        )

    # def _sitl_home(self):
    #     from pegasus.simulator.logic.interface.pegasus_interface import (
    #         PegasusInterface,
    #     )
    #
    #     pg = PegasusInterface()
    #     home = self._format_sitl_home(
    #         pg.latitude,
    #         pg.longitude,
    #         pg.altitude,
    #         self.heading,
    #     )
    #     if home is None:
    #         raise ValueError("Invalid Pegasus world origin")
    #     return home


class ConfiguredArduPilotBackend(RangefinderMavlinkMixin, ArduPilotMavlinkBackend):
    def __init__(self, config, parameter_file=None):
        super().__init__(config)
        self.parameter_file = parameter_file

    def start(self):
        if self._is_running:
            return

        launch = self.ardupilot_autolaunch and self.ardupilot_tool is None
        if launch:
            self.ardupilot_tool = ConfiguredLaunchTool(
                self.ardupilot_dir, self._vehicle_id, self.ardupilot_vehicle_model, self.parameter_file,
            )

        try:
            # The base starts the interface but skips its default launcher because
            # this instance already owns the parameter-aware launch tool.
            super().start()
            if launch:
                self.ardupilot_tool.launch_ardupilot()
        except Exception:
            self._is_running = False
            if launch:
                self.ardupilot_tool = None
            raise
