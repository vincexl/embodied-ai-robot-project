"""Scoring library for the line-marking robot (W6, test and evaluation).

Claude-written, 2026-11-20. Scores a drawn line (simulated pen trace or a real
measured line) against the line in mission.json, and localization against
ground truth. Pass thresholds are decision D1 of project/docs/REQUIREMENTS.md.

    from scoring import lines, localization, runfolder, joblog
"""
