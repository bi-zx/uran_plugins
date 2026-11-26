"""Run the device's survey stack for one map and publish a map only on save."""
import os
from pathlib import Path
import signal
import subprocess
import tempfile


class DirectoryLaserSession:
    manages_observation_nodes = True

    def __init__(self, node, report):
        self.node, self.report = node, report
        self.root = Path(node.declare_parameter("map_directory", "").value)
        self.launcher = Path(node.declare_parameter("survey_launcher", "").value)
        self.mapper = Path(node.declare_parameter("scan_mapper", "").value)
        if not (self.root.is_absolute() and self.launcher.is_file() and self.mapper.is_file()):
            raise ValueError("configure map_directory, survey_launcher and scan_mapper for this device")
        self.root.mkdir(parents=True, exist_ok=True)
        self.depth_mode = node.declare_parameter("navigation_depth_mode", "navigation").value
        if self.depth_mode not in ("navigation", "off"):
            raise ValueError("navigation_depth_mode must be navigation or off")
        self.receiver = node.declare_parameter("receiver_topic", "").value
        self.operation = self.map_id = self.mode = self.command = ""
        self.stage, self.reason = "idle", ""
        self.child = None

    def reply(self, stage, reason=""):
        self.stage, self.reason = stage, reason
        self.report(self.operation, self.map_id, stage, reason)

    def request(self, operation, map_id, mode, command):
        if operation != self.operation:
            if self.child or self.stage == "starting":
                return
            self.operation, self.map_id, self.mode = operation, map_id, mode
            self.command, self.stage, self.reason = command, "starting", ""
            if command != "start":
                self.reply("failed","no matching survey session")
            return
        if (map_id,mode) != (self.map_id,self.mode):
            return
        if self.stage in ("closed","failed") or self.stage == "ready" and command == "start":
            self.reply(self.stage, self.reason)
        elif command in ("save","stop") and self.command == "start":
            self.command = command
            if self.child:
                self.child.terminate()
            else:
                self.reply("closed")

    def launch(self):
        if not self.map_id or self.map_id in (".","..") or Path(self.map_id).name != self.map_id:
            raise ValueError("map_id must name one directory")
        self.destination = self.root / self.map_id
        if self.mode == "localization" and not (self.destination/"graph.pbstream").is_file():
            raise ValueError("no saved localization graph for "+self.map_id)
        if self.mode == "mapping" and self.destination.exists():
            raise ValueError("map already exists: "+self.map_id)
        self.work = Path(tempfile.mkdtemp(prefix=".session-",dir=str(self.root)))
        self.marker = self.work/"ready"
        cfg = self.node.cfg
        env = dict(os.environ, DEVICE_ID=cfg["device_id"], COMPONENT_ID=cfg["component_id"],
                   MISSION_INSTANCE_ID=cfg["instance_id"], SURVEY_MAP_ID=self.map_id,
                   SURVEY_READY_FILE=str(self.marker), SCAN_ONLY_SLAM_BIN=str(self.mapper),
                   OBSERVATION_TOPIC=self.node.resolve_topic_name("/uran/runtime/dispatch"))
        args = ["bash",str(self.launcher),self.node.get_namespace(),str(self.work),"--depth-mode",self.depth_mode]
        if self.mode == "localization":
            args += ["--localize-from",str(self.destination)]
        if cfg["reference_mode"] == "geographic":
            if self.receiver:
                args += ["--receiver-topic",self.receiver]
            elif cfg["gps_topic"]:
                args += ["--gps-topic",cfg["gps_topic"]]
            else:
                raise ValueError("geographic tasks require a configured GNSS topic")
        with (self.work/"session.log").open("w") as log:
            self.child = subprocess.Popen(args, env=env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.stage = "waiting"

    def tick(self):
        try:
            if self.stage == "starting":
                self.launch()
            if self.child is None:
                return
            status = self.child.poll()
            if status is None:
                if self.command == "start" and self.stage == "waiting" and self.marker.is_file():
                    self.reply("ready")
                return
            self.child = None
            if status or self.command == "start":
                raise RuntimeError("survey process exited ({}), see {}".format(status,self.work/"session.log"))
            if self.command == "save":
                if self.mode != "mapping" or not all((self.work/name).is_file() and (self.work/name).stat().st_size
                                                     for name in ("graph.pbstream","occupancy.pgm","occupancy.yaml")):
                    raise RuntimeError("survey ended without the saved graph and occupancy map")
                # SDK configs contain absolute paths. Keep them usable after publishing the map.
                for filename in ("mapping_node.yaml","localization.yaml"):
                    config = self.work/"config"/filename
                    config.write_text(config.read_text().replace(str(self.work)+"/",str(self.destination)+"/"))
                self.marker.unlink()
                self.work.rename(self.destination)
            self.reply("closed")
        except (ValueError,OSError,RuntimeError) as exc:
            self.reply("failed",str(exc))

    def destroy(self):
        if self.child and self.child.poll() is None:
            self.child.send_signal(signal.SIGTERM)
            self.child.wait()
