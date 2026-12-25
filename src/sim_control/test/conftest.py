"""Testler: colcon test --packages-select sim_control   ya da   python3 -m pytest src/sim_control/test"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
SOURCES = os.path.dirname(os.path.dirname(HERE))              # .../src
sys.path.insert(0, os.path.dirname(HERE))                     # derlemeden de calissin
