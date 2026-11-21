"""pytest setup for W6 experiment tests (Claude-written, 2026-11-20): import paths."""
import os
import sys

EXP = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PROJECT = os.path.dirname(EXP)
for p in (os.path.join(PROJECT, "tests"), os.path.join(EXP, "real_world"), os.path.join(EXP, "analysis")):
    sys.path.insert(0, p)
