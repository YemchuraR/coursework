"""Тести запускаються без збирання пакета і без ROS: python3 -m pytest tests."""
import os
import sys

PACKAGE_ROOT = os.path.join(os.path.dirname(__file__), '..', 'src', 'fpv_coursework')
sys.path.insert(0, os.path.abspath(PACKAGE_ROOT))
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), '..', 'scripts')))
