"""Read-only Linux and MAVROS diagnostics. No ROS or SDK required for sampling."""

from pathlib import Path
import shutil
import time

from .tracing import Field

HOST_FIELDS = [
    Field("sequence", int), Field("boot_id", str), Field("uptime", float, "s"),
    Field("interval", float, "s"), Field("cpu", float, "%"),
    Field("load1", float), Field("temperature", float, "degC"),
    Field("available_ram", int, "MiB"), Field("free_disk", int, "MiB"),
    Field("undervoltage", int, labels={-1: "UNKNOWN", 0: "OK", 1: "ALARM"}),
]


def _read(path):
    try:
        return path.read_text().strip()
    except (OSError, UnicodeError):
        return ""


def _number(value, scale=1):
    try:
        return float(value) / scale
    except ValueError:
        return -1.0


class Host:
    def __init__(self, directory, root=Path("/")):
        self.directory = directory
        self.proc = root / "proc"
        self.sys = root / "sys/class"
        self.previous = None
        self.last = None
        self.sequence = 0

    def _cpu(self):
        try:
            with (self.proc / "stat").open() as stream:
                ticks = list(map(int, stream.readline().split()[1:9]))
            total, idle = sum(ticks), ticks[3] + ticks[4]
        except (OSError, ValueError, IndexError):
            return -1.0
        previous, self.previous = self.previous, (total, idle)
        if previous is None or total <= previous[0]:
            return -1.0
        return 100 * (1 - (idle - previous[1]) / (total - previous[0]))

    def sample(self):
        now = time.monotonic()
        interval = now - self.last if self.last is not None else -1.0
        self.last = now
        self.sequence += 1
        ram = -1
        for line in _read(self.proc / "meminfo").splitlines():
            if line.startswith("MemAvailable:"):
                ram = int(_number(line.split()[1], 1024))
        try:
            disk = shutil.disk_usage(self.directory).free // (1024 ** 2)
        except OSError:
            disk = -1
        alarm = -1
        for device in self.sys.glob("hwmon/hwmon*"):
            if _read(device / "name") in ("rpi_volt", "rpi_volt_sensor"):
                alarm = int(_number(_read(device / "in0_lcrit_alarm")))
                break
        return dict(
            sequence=self.sequence, interval=interval, cpu=self._cpu(),
            uptime=_number(_read(self.proc / "uptime").partition(" ")[0]),
            boot_id=_read(self.proc / "sys/kernel/random/boot_id") or "unknown",
            load1=_number(_read(self.proc / "loadavg").partition(" ")[0]),
            temperature=_number(_read(self.sys / "thermal/thermal_zone0/temp"), 1000),
            available_ram=ram, free_disk=disk, undervoltage=alarm,
        )


# MAVROS can republish a whole array after refreshing just one group of ESCs.
# Keep separate sources because the two MAVLink dialects may both be present.
ESC_FIELDS = {
    "esc_status": [Field("rpm", int, "rpm"), Field("voltage", float, "V"),
                   Field("current", float, "A")],
    "esc_telemetry": [Field("rpm", int, "rpm"), Field("voltage", float, "V"),
                      Field("current", float, "A"), Field("temperature", float, "degC"),
                      Field("count", int)],
    "esc_info": [Field("temperature", float, "degC"), Field("failure_flags", int),
                 Field("error_count", int)],
}


class Streams:
    def __init__(self, trace, names, channels):
        self.last = {}
        self.stamps = {}
        self.esc = {}
        keys = list(names)
        for group, fields in ESC_FIELDS.items():
            for i in range(1, channels + 1):
                key = f"{group}_{i}"
                self.esc[key] = trace.event("vehicle", key, fields)
                keys.append(key)
        self.fields = [Field(key, float, "s") for key in keys]
        self.event = trace.event("vehicle", "age", self.fields)

    def received(self, key):
        self.last[key] = time.monotonic()

    def report(self):
        now = time.monotonic()
        ages = {f.name: now - self.last[f.name] if f.name in self.last else -1.0
                for f in self.fields}
        self.event.log(**ages)
        return ages

    def motors(self, group, message):
        for i, item in enumerate(getattr(message, group), 1):
            key = f"{group}_{i}"
            if key not in self.esc:
                break
            stamp = (item.header.stamp.sec, item.header.stamp.nanosec)
            if stamp == (0, 0) or stamp == self.stamps.get(key):
                continue
            self.esc[key].log(**{f.name: getattr(item, f.name) for f in ESC_FIELDS[group]})
            self.stamps[key] = stamp
            self.received(key)
