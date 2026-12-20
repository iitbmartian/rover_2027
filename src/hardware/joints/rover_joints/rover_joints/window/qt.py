"""The Qt of the windows: the one of ROS (python_qt_binding), else PyQt5 as pip installs it."""

try:
    from python_qt_binding import QtCore, QtGui, QtWidgets
except ImportError:  # a laptop without the ROS packages
    from PyQt5 import QtCore, QtGui, QtWidgets

__all__ = ["QtCore", "QtGui", "QtWidgets"]
