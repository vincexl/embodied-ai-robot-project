"""pytest setup for W6 unit tests (Claude-written, 2026-11-20): put project/tests on the import path."""
import os
import sys

TESTS = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, TESTS)
FIXTURES = os.path.join(TESTS, "fixtures")
