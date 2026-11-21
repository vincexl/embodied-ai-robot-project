"""Floor plan package: DXF reader and validator, job-folder converter, mission loader, web service.

Claude-written (2026-11-20) for the line-marking robot, workstream W1.

  dxf_reader  read a DXF into plain Python objects (layer convention FP-3, units FP-2)
  validate    every FP-4 check, as plain-language errors and warnings
  convert     one DXF -> one job folder (map, world, mission.json, preview); CLI entry point
  mission     dataclasses and a loader for mission.json, for the other workstreams
  web         FastAPI service on port 8080 (section 6.2)
"""

VERSION = "1.0.0"
