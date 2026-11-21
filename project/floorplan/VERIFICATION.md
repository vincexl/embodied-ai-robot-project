# W1 verification record

Claude-written (2026-11-20), workstream W1. Final run: fresh `git clone --branch
feat/w1-floorplan` at 9765255 (Windows checkout, CRLF text files), tests in
`rosa-ws-ros2:latest` + `fastapi==0.162.5` with `ROS_DOMAIN_ID=11` on the default bridge network:

```
cd /workspace/project/floorplan && python3 -m pytest -q
74 passed in 6.79s
(after the 2026-11-21 paper-test rearrangement, in the worktree: 75 passed in 7.44s;
paper_test world.sdf reloaded in Gazebo: exit=0 err_lines=0)
bash project/floorplan/tests/gazebo_load.sh maps/paper_test/world.sdf <factory>/world.sdf   (module-6-gazebo-sim-gazebo)
== maps/paper_test/world.sdf  Valid.  exit=0 err_lines=0
== ff_tmp/world.sdf           Valid.  exit=0 err_lines=0
PASS: all worlds loaded
```

Test files: `tests/test_reader.py` (R), `tests/test_validate.py` (V), `tests/test_convert.py` (C),
`tests/test_web.py` (W).

| Req. | How verified | Result | Evidence |
|---|---|---|---|
| FP-1 DXF upload, R2000+ (D2: DXF only) | W `test_upload_convert_and_view`, `test_upload_refuses_dwg_and_bad_names` (415 for .dwg); R `test_r12_is_refused`, `test_not_a_dxf` | pass | 74 passed |
| FP-2 any size, units from $INSUNITS, refuse none | R `test_units_scale_to_meters[m,cm,mm]`, `test_no_units_is_refused`, `test_inches_are_refused`; C `test_units_in_millimeters_give_meters`; 48 x 30 m factory and 2 x 1.5 m paper both convert | pass | 74 passed |
| FP-3 layer convention, LINEMARK ids, auto numbering, dock | R `test_linemark_ids_and_numbering`, `test_other_layers_are_ignored`, `test_dock_pose_and_heading`, `test_dock_heading_line_drawn_backwards`, `test_default_heights`, `test_boundary_and_reference_marks`, `test_block_insert_is_expanded`; C `test_factory_floor_converts` (ids, dock 3.0, 6.75, 10 columns) | pass | 74 passed |
| FP-4 every check, errors vs warnings | V: one test per rule (missing layers, no lines, duplicate ids, short line, crossing/inside obstacle, crossing a wall, too close to wall = error, close = warning, outside area, too close / close to edge, no dock, dock layer missing, dock in obstacle / outside, low obstacle, weak landmarks), `test_errors_stop_conversion`, `test_warnings_do_not_stop_conversion` | pass | 74 passed |
| FP-5 LINE, LWPOLYLINE, POLYLINE; arcs reported | R `test_polyline_is_one_line_with_segments`, `test_old_style_polyline`, `test_arcs_on_marking_layer_are_reported` | pass | 74 passed |
| FP-6(a) map.pgm/yaml 1 cm, origin preserved | C `test_map_yaml`, `test_known_points_land_in_the_right_cells` (inside box = 0, 1.5 cm outside = 254, outside area = 205), `test_grid_cell_math`, `test_map_origin_snaps_for_odd_extents`; factory wall and column cells | pass | 74 passed |
| FP-6(b) world.sdf for Fortress | C `test_world_sdf_structure`, `test_rotated_box_in_world` (pose and yaw); `gazebo_load.sh`: `ign sdf -k` valid and `ign gazebo -s -r --iterations 10` exit 0, no [Err], for paper test and factory | pass | log above |
| FP-6(c) mission.json per 6.3 | C `test_mission_schema` (exact keys, sha256 of DXF, bounds, dock, lines, obstacle fields, unique ids), `test_mission_loader`, `test_mission_loader_rejects_bad_files`, `test_closed_polyline_and_columns_in_mission` | pass | 74 passed |
| FP-6(d) preview with line ids | C `test_job_folder_files`; W PNG served; previews inspected by eye (`maps/paper_test/preview.png`, `examples/factory_floor/preview.png`) | pass | files committed |
| FP-7 drawing frame = map frame | I: no transform anywhere (reader scales units only; grid origin snapped to whole cells); C known-point and mission-coordinate tests | pass | inspection + tests |
| FP-8 page: preview, warnings, sim/real buttons | W `test_upload_convert_and_view` (HTML has preview, lines, "Start the simulation"), `test_upload_warnings_are_returned`, `test_activate_writes_active_plan`; manual smoke: uvicorn on port 8080 in the container, curl upload 201, activate 200, page 200 | pass (S: browser use by operator not yet run) | `docker logs`: `POST /plans 201`, `POST /plans/paper_smoke/activate?mode=sim 200` |
| FP-9 job folder with checksum | C `test_mission_schema` (sha256 = DXF copy), `test_paper_test_is_current`; W `test_activate_refuses_a_changed_drawing` (409); `.gitattributes` keeps DXFs byte-exact (fresh Windows clone still matches) | pass | 74 passed |
| AG-7 page side: live job state | W `test_job_state`; `test_real_ros_bridge_job_state_and_missing_service_type` (real rclpy publisher on /job/state reaches GET /job) | pass for the page; end-to-end with W5's agent not yet run | 74 passed |
| SM-7 page side: insert/remove forwarded | W `test_sim_objects_are_forwarded` (exact request fields), `test_sim_object_validation`, `test_sim_object_refused_by_simulation`, `test_without_ros_gives_a_clear_error`; real rclpy: 503 "service type sim_interfaces/srv/InsertObject is not installed" | pass for the client; against W2's real service not yet run | 74 passed |
| 6.2 endpoints | all W tests | pass | 74 passed |
| 6.3 mission.json | as FP-6(c) | pass | 74 passed |
| RW-1 paper-test DXF through the same conversion | `maps/paper_test/make_paper_test.py` -> `paper_test.dxf` -> converter; C `test_paper_test_validates_clean` (no issues), `test_paper_test_meets_d3` (4 lines 0.55-0.85 m, 3 directions, 4 boxes 0.175 m tall (102 x 133 mm) inside the paper, every line >= 0.15 m from boxes and edges, 4 reference marks) | pass | 74 passed |
| RW-1 approach room (W3 request, 2026-11-21) | Paper test rearranged: the pen is 0.1635 m ahead of the axle, so each line needs ~0.31 m of open axis behind its start plus a 0.19 m turning circle there. C `test_paper_test_has_approach_room`; W3's planner (`navigation.planner.Planner`, from `final-integration` 1cb1b84, run read-only from an archive, geometry `cad_offsets_w2.yaml`) on the new mission.json | pass | `order ['L1', 'L4', 'L2', 'L3']`, `unplannable []`, every approach 0.15 m |
| RW-2 (drawing side) >= 3 non-parallel faces from every point | C `test_paper_test_rw2_lidar_sees_non_parallel_faces`: 720-ray cast every 1 cm of every line, lidar 0.141 m ahead of the pen both ways, 0.12-12 m | pass in geometry; real lidar (R) not yet run | 74 passed |
