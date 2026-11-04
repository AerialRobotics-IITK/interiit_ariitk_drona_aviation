"""magisros plugins (MAVROS-style). Each plugin owns a slice of the ROS API."""
from .altitude import AltitudePlugin
from .battery import BatteryPlugin
from .command import CommandPlugin
from .imu import ImuPlugin
from .pluto_compat import PlutoCompatPlugin
from .rc_io import RcIoPlugin
from .setpoint_velocity import SetpointVelocityPlugin
from .sys_status import SysStatusPlugin

PLUGINS = {p.name: p for p in (SysStatusPlugin, ImuPlugin, AltitudePlugin, BatteryPlugin, RcIoPlugin,
                               CommandPlugin, SetpointVelocityPlugin, PlutoCompatPlugin)}
