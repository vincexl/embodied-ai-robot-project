# W6 dependencies (project/tests, project/experiments)

Claude-written, 2026-11-21. For the root Dockerfile (owned by W2 / the lead).

| Package | Kind | Version | Why | In `rosa-ws-ros2:latest` |
|---|---|---|---|---|
| numpy | pip | 2.2.6 (any >= 1.24) | all scoring and statistics | yes |
| Pillow | pip | 12.3 (any recent) | `extract_line_photo.py` reads photos | yes |
| PyYAML | pip | 6.0 | S1 reads map.yaml | yes |
| ezdxf | pip | as installed | S1 live adapter writes a no-units DXF | yes |
| pytest | apt | 6.2.5 | tests; run with `-p no:anyio` (the anyio plugin breaks this pytest) | yes |
| matplotlib | pip | >= 3.8 (numpy 2 support) | `analyze.py` figures; without it the figures are skipped and everything else runs | **no: please add** |

No scipy: the exact Clopper-Pearson interval, the permutation test and the bootstrap
are written in numpy (`project/experiments/analysis/stats.py`).

Tested with matplotlib installed in a throwaway container (`pip install matplotlib`,
2026-11-21).
