"""ROS 2 Humble checks parameter types strictly: a parameter declared as a double refuses `-p duration:=3` (an integer).
These helpers declare numeric parameters so that a whole number is accepted wherever a decimal is, and return floats."""
from rcl_interfaces.msg import ParameterDescriptor

_ANY = ParameterDescriptor(dynamic_typing=True)


def number(node, name, default):
    """Declare a numeric parameter (int or float accepted) and return it as float."""
    node.declare_parameter(name, float(default), _ANY)
    return float(node.get_parameter(name).value)


def numbers(node, name, default):
    """Declare a list-of-numbers parameter ([0, 0, 4] or [0.0, 0.0, 4.0] both accepted) and return a list of floats."""
    node.declare_parameter(name, [float(v) for v in default], _ANY)
    return [float(v) for v in node.get_parameter(name).value]
