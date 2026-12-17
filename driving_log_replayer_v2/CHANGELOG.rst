^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package driving_log_replayer
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

3.19.5 (2026-12-17)
-------------------
* fix(post_process): fail the case when the post process raises (`#468 <https://github.com/tier4/driving_log_replayer_v2/issues/468>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: lei.gu

3.19.4 (2026-12-02)
-------------------
* feat(launch): add predicted_trajectory_validator to with_optional_nodes (`#461 <https://github.com/tier4/driving_log_replayer_v2/issues/461>`_)
* Contributors: olikumar

3.19.3 (2026-11-27)
-------------------
* feat(launch): add control_validator and collision_detector as with_optional_nodes (`#454 <https://github.com/tier4/driving_log_replayer_v2/issues/454>`_)
* Contributors: olikumar

3.19.2 (2026-11-27)
-------------------
* feat(traffic_light): add bag2bag runner mode (`#455 <https://github.com/tier4/driving_log_replayer_v2/issues/455>`_)
* Contributors: Takahisa Ishikawa

3.19.1 (2026-11-10)
-------------------
* feat(scenario): allow vehicle in autoware_args (`#449 <https://github.com/tier4/driving_log_replayer_v2/issues/449>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* feat: use `map_based_prediction` in trajectory_selector (`#448 <https://github.com/tier4/driving_log_replayer_v2/issues/448>`_)
* Contributors: Kazunori-Nakajima, Yoshi Ri

3.19.0 (2026-10-28)
-------------------
* fix: remove unnecessary file (`#439 <https://github.com/tier4/driving_log_replayer_v2/issues/439>`_)
* fix(ci): update the autoware_msgs for new perception label (`#438 <https://github.com/tier4/driving_log_replayer_v2/issues/438>`_)
* feat(scenario): add new key `autoware_args` in scenario file (`#426 <https://github.com/tier4/driving_log_replayer_v2/issues/426>`_)
* feat(traffic_light): run traffic light evaluation in post process (`#427 <https://github.com/tier4/driving_log_replayer_v2/issues/427>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: Masato Saeki, Takahisa Ishikawa

3.18.17 (2026-10-14)
--------------------
* refactor(camera_2d_detector): run the 2D detector from autoware_single_camera_2d_detection_launch (`#421 <https://github.com/tier4/driving_log_replayer_v2/issues/421>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
* Contributors: badai nguyen

3.18.16 (2026-10-14)
--------------------
* feat(perception): write driving-aware metric outputs to the result archive (`#420 <https://github.com/tier4/driving_log_replayer_v2/issues/420>`_)
  Co-authored-by: Claude Fable 5.1 <noreply@anthropic.com>
* feat(perception): pass existence_probability to perception_eval (`#419 <https://github.com/tier4/driving_log_replayer_v2/issues/419>`_)
  Co-authored-by: Claude Fable 5.1 <noreply@anthropic.com>
* Contributors: lei.gu

3.18.15 (2026-10-06)
--------------------
* fix: publish_topic_from_rosbag crash and 2d detector color map param (`#416 <https://github.com/tier4/driving_log_replayer_v2/issues/416>`_)
  Co-authored-by: Claude Opus 5.5 <noreply@anthropic.com>
  Co-authored-by: lei.gu <lei.gu@tier4.jp>
* Contributors: badai nguyen

3.18.14 (2026-09-17)
--------------------
* feat: record all objects in perception (`#413 <https://github.com/tier4/driving_log_replayer_v2/issues/413>`_)
* Contributors: Masato Saeki

3.18.13 (2026-09-17)
--------------------
* chore: apply ci and fix test (`#410 <https://github.com/tier4/driving_log_replayer_v2/issues/410>`_)
* feat(perception): allow ignoring frames by their position with first:N / last:N (`#403 <https://github.com/tier4/driving_log_replayer_v2/issues/403>`_)
  Co-authored-by: Claude Opus 5 (1M context) <noreply@anthropic.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* feat(perception): report why a frame was skipped and how much ground truth was evaluated (`#402 <https://github.com/tier4/driving_log_replayer_v2/issues/402>`_)
  Co-authored-by: Claude Opus 5 (1M context) <noreply@anthropic.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* fix(camera_2d_detector): pass roi_remap_path to the YOLOX node (`#409 <https://github.com/tier4/driving_log_replayer_v2/issues/409>`_)
  Co-authored-by: Claude Opus 5 <noreply@anthropic.com>
* Contributors: Masato Saeki, lei.gu

3.18.12 (2026-09-15)
--------------------
* feat(perception_fp): report FpObjects in base_link and the ego pose (`#401 <https://github.com/tier4/driving_log_replayer_v2/issues/401>`_)
  Co-authored-by: Claude Fable 5.1 <noreply@anthropic.com>
* Contributors: lei.gu

3.18.11 (2026-09-15)
--------------------
* feat(perception): record the semantic segmentation pointcloud (`#404 <https://github.com/tier4/driving_log_replayer_v2/issues/404>`_)
  Co-authored-by: Claude Opus 5 <noreply@anthropic.com>
* Contributors: lei.gu

3.18.10 (2026-09-08)
--------------------
* feat(perception_fp): record objects found in the non-detection area in result.jsonl (`#398 <https://github.com/tier4/driving_log_replayer_v2/issues/398>`_)
  Co-authored-by: Claude Fable 5 <noreply@anthropic.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* Contributors: lei.gu

3.18.9 (2026-07-31)
-------------------
* fix: introduce use_sim_time as global parameter (`#396 <https://github.com/tier4/driving_log_replayer_v2/issues/396>`_)
* Contributors: Masato Saeki

3.18.8 (2026-07-22)
-------------------
* feat: publish the detection marker when detection is null (`#394 <https://github.com/tier4/driving_log_replayer_v2/issues/394>`_)
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* Contributors: Binyi_Wu

3.18.7 (2026-07-17)
-------------------
* feat: support agnocast for rosbag record (`#386 <https://github.com/tier4/driving_log_replayer_v2/issues/386>`_)
* feat(perception_reproducer): wire auto-tackle-stuck CLI and remove post-engage pose push (`#391 <https://github.com/tier4/driving_log_replayer_v2/issues/391>`_)
  Co-authored-by: Copilot Autofix powered by AI <175728472+Copilot@users.noreply.github.com>
* feat: record_profile (`#390 <https://github.com/tier4/driving_log_replayer_v2/issues/390>`_)
* Contributors: Kem (TiankuiXian), Masato Saeki

3.18.6 (2026-07-06)
-------------------
* feat: ignore target_uuids in scenario using args (`#387 <https://github.com/tier4/driving_log_replayer_v2/issues/387>`_)
* fix: use time_offset correctly even if play_rate is not 1.0 (`#385 <https://github.com/tier4/driving_log_replayer_v2/issues/385>`_)
* Contributors: Masato Saeki

3.18.5 (2026-07-03)
-------------------
* feat: add new class animal and hazard (`#382 <https://github.com/tier4/driving_log_replayer_v2/issues/382>`_)
* fix: enable to use rviz in perception (`#381 <https://github.com/tier4/driving_log_replayer_v2/issues/381>`_)
* feat: ignore specified frames (`#380 <https://github.com/tier4/driving_log_replayer_v2/issues/380>`_)
  * feat: ignore specified frames
  * fix
  * remove skipped frames
  * update perception format version
  * update sample version
  ---------
* feat: introduce camera 3d detector launcher (`#375 <https://github.com/tier4/driving_log_replayer_v2/issues/375>`_)
  * feat: introduce 3d detector launcher
  * chore
  ---------
* Contributors: Masato Saeki

3.18.4 (2026-06-26)
-------------------
* fix: ignore footprint in shape_type is bbox (`#377 <https://github.com/tier4/driving_log_replayer_v2/issues/377>`_)
  * feat: ignore footprint in shape_type is bbox
  * fix test
  ---------
* fix(2d_detector): update tensorrt_yolox remaping param (`#374 <https://github.com/tier4/driving_log_replayer_v2/issues/374>`_)
  * fix(2d_detector): update tensorrt_yolox remaping param
  * fix cspelling check
  * pre-commit
  ---------
* feat: evaluate planning factor duration (`#373 <https://github.com/tier4/driving_log_replayer_v2/issues/373>`_)
  * new feature judge the planning factor keep duration
  * accumulate init time
  * change logic
* refactor planning_control_e2e_wo_diffusion_planner.yaml to allow turn on all planning node without diffusion planner. (`#372 <https://github.com/tier4/driving_log_replayer_v2/issues/372>`_)
* feat: new condition feature for perception reproducer (`#371 <https://github.com/tier4/driving_log_replayer_v2/issues/371>`_)
  * new feature for perception reproducer
  * pre-commit
  * fix bug, thanks for copilot
  * precommit and unit test
* Contributors: Kem (TiankuiXian), Masato Saeki, badai nguyen

3.18.3 (2026-06-09)
-------------------
* feat(perception, perception_fp): add saved topic (`#369 <https://github.com/tier4/driving_log_replayer_v2/issues/369>`_)
  * feat(perception, perception_fp): add saved topic
  * fix test
  ---------
* fix(obstacle_segmentation): use modified rosbag on obstacle segmentation (`#368 <https://github.com/tier4/driving_log_replayer_v2/issues/368>`_)
* feat(planning_control): record /map/vector_map topic (`#367 <https://github.com/tier4/driving_log_replayer_v2/issues/367>`_)
* Contributors: Go Sakayori, Masato Saeki

3.18.2 (2026-06-02)
-------------------
* feat: support jazzy rosbag reindex by humble env (`#364 <https://github.com/tier4/driving_log_replayer_v2/issues/364>`_)
  * feat: support jazzy rosbag reindex by humble env
  * continue is offered_qos_profiles is
  ---------
* reafactor-publish-configs (`#365 <https://github.com/tier4/driving_log_replayer_v2/issues/365>`_)
* chore: add a new config planning_control_e2e_wo_diffusion_planner for trajectory_modifier tests (`#363 <https://github.com/tier4/driving_log_replayer_v2/issues/363>`_)
  * add new config
  * rename config name
* fix trajectory selector bug (`#362 <https://github.com/tier4/driving_log_replayer_v2/issues/362>`_)
* Contributors: Kem (TiankuiXian), Masato Saeki

3.18.1 (2026-05-22)
-------------------
* feat(perception): disable to show metrics details (`#359 <https://github.com/tier4/driving_log_replayer_v2/issues/359>`_)
  * feat(perception): disable to show metrics details
  * fix unnecessary changes
  * update
  ---------
* feat(planning_control): record /vehicle/status/control_mode topic (`#358 <https://github.com/tier4/driving_log_replayer_v2/issues/358>`_)
* Contributors: Go Sakayori, Masato Saeki

3.18.0 (2026-05-01)
-------------------
* feat: support jazzy (`#354 <https://github.com/tier4/driving_log_replayer_v2/issues/354>`_)
  * feat: support jazzy
  * support for ros package
  * avoid pip error
  * pre-commit
  * update pip and wheel version
  * remove pip cache dir
  * chore
  * update build
  * restrict setuptools version
  * only use installed setuptools
  * keep lark
  * break line in CMake
  * remove --only-binary shapely
  * move ci to CMake
  * refactor
  * remove uninstall lark rospkg
  * add --ingore-install
  * restrict matplotlib
  * remove pip_no_cashe_dir
  * diet CMake
  * refactor
  * pre-commit
  * fix typo
  * tmp save
  * pre-commit
  * update
  * remove file
  * fix ci
  * fix cmake
  * remove unnecessary changes
  * chore
  * chore
  * fix version
  * remove unnecessary code
  * remove unnecessary file
  * update docs
  * change args of TopicMetadata
  * align TopicMetadata interface
  * Update requirements for ROS 2 and Python versions
  ---------
* feat(rosbag): support jazzy rosbag (`#353 <https://github.com/tier4/driving_log_replayer_v2/issues/353>`_)
  * feat(rosbag): support jazzy rosbag
  * keep original file
  * avoid permission error
  * fix
  ---------
* chore: treat raw string explicitly (`#356 <https://github.com/tier4/driving_log_replayer_v2/issues/356>`_)
* fix trajectory selector config (`#351 <https://github.com/tier4/driving_log_replayer_v2/issues/351>`_)
* chore: on the YOLOX for all components test (`#350 <https://github.com/tier4/driving_log_replayer_v2/issues/350>`_)
  enable YOLOX, but disable traffic_signals
* Contributors: Kem (TiankuiXian), Masato Saeki

3.17.4 (2026-04-01)
-------------------
* feat(perception): show label in result bag (`#345 <https://github.com/tier4/driving_log_replayer_v2/issues/345>`_)
* fix(post_process): pass vehicle_model to planning analyzer (`#344 <https://github.com/tier4/driving_log_replayer_v2/issues/344>`_)
* feat: add time filter (`#342 <https://github.com/tier4/driving_log_replayer_v2/issues/342>`_)
  * feat: add time filter
  * reset original params
  * chore
  ---------
* feat(perception_fp): add scenario key to ignore label (`#341 <https://github.com/tier4/driving_log_replayer_v2/issues/341>`_)
  * feat(perception_fp): add scenario key to ignore label
  * remove double courtation
  ---------
* feat(perception): add bevfusion topic (`#340 <https://github.com/tier4/driving_log_replayer_v2/issues/340>`_)
  * feat(perception): add bevfusion topic
  * update spell
  ---------
* feat: add launch_post_engage_initial_pose_node for reproducer test (`#339 <https://github.com/tier4/driving_log_replayer_v2/issues/339>`_)
  * add launch_post_engage_initial_pose_node for reproducer test
  * create move_ego_forward_after_engage_m param
* Contributors: Kem (TiankuiXian), Masato Saeki, beomseok-kimm

3.17.3 (2026-03-16)
-------------------
* fix(rosbag): not read unnecessary topic to avoid error no module (`#331 <https://github.com/tier4/driving_log_replayer_v2/issues/331>`_)
* use concatenated trajectories (`#337 <https://github.com/tier4/driving_log_replayer_v2/issues/337>`_)
* fix(ground segmentation): add ground_label and obstacle_label definition by class name (`#336 <https://github.com/tier4/driving_log_replayer_v2/issues/336>`_)
  * fix(ground_segmentation): replace index class by name
  * docs
  * fix: spelling
  * Potential fix for pull request finding
  Co-authored-by: Copilot Autofix powered by AI <175728472+Copilot@users.noreply.github.com>
  * Potential fix for pull request finding
  Co-authored-by: Copilot Autofix powered by AI <175728472+Copilot@users.noreply.github.com>
  * Potential fix for pull request finding
  Co-authored-by: Copilot Autofix powered by AI <175728472+Copilot@users.noreply.github.com>
  * pre-commit and refactor
  ---------
  Co-authored-by: Copilot Autofix powered by AI <175728472+Copilot@users.noreply.github.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* feat: add dual trajectory open loop evalautioin metrics (`#335 <https://github.com/tier4/driving_log_replayer_v2/issues/335>`_)
  * feat: add dual trajectory open loop evalautioin metrics
  * fix: pre-commit
  * chore: naming change
* feat(perception_reproducer): add pub-route option (`#332 <https://github.com/tier4/driving_log_replayer_v2/issues/332>`_)
  * add pub-route logic
  * rename pub-route to replay route
* chore: add output trajectory to output rosbag (`#334 <https://github.com/tier4/driving_log_replayer_v2/issues/334>`_)
  * chore:add output trajectory to output rosbag
  * feat: include all planning topics
  * test: align launch config expectation with planning topic recording
* Contributors: Kem (TiankuiXian), Masato Saeki, badai nguyen, beomseok-kimm

3.17.2 (2026-03-09)
-------------------

3.17.1 (2026-03-09)
-------------------

3.17.0 (2026-03-09)
-------------------
* feat: add dlr-gt-trajectory source mode configuration and proper topi… (`#322 <https://github.com/tier4/driving_log_replayer_v2/issues/322>`_)
  * feat: add gt_trajectory source mode and trajectory topic handling for DLR
  * refactor: delete redundant materials
  * fix: satisfy ruff private member access rule
  * refactor: restore publish_topic_from_rosbag_node.py
  * fix unit test
  * add time_step_based_trajectory test into planning_control.
  ---------
  Co-authored-by: xtk8532704 <1041084556@qq.com>
* feat(perception_fp): add new simulation_type `perception_fp` (`#307 <https://github.com/tier4/driving_log_replayer_v2/issues/307>`_)
  * init
  * solve conflict
  * fix text
  * fix if condition
  * show valid area or not using difference color
  * fix timestamp
  * fix test
  * add base_link
  * show boundary
  * fix: base_link_to_map
  * add condition
  * feat: use futuer tf in post process
  ---------
* add topic publish and record about ground_truth_trajectory (`#321 <https://github.com/tier4/driving_log_replayer_v2/issues/321>`_)
* feat(rosbag): support loading remap list from the publish config and fix a minor bug  (`#320 <https://github.com/tier4/driving_log_replayer_v2/issues/320>`_)
  * remap /planning/trajectory to /planning/reference_trajectory
  * refactor conde and support read remap from publish config
* feat(obstacle_segmentation): enhance dataset handling (`#319 <https://github.com/tier4/driving_log_replayer_v2/issues/319>`_)
  * feat(obstacle_segmentation): enhance dataset handling
  * feat(obstacle_segmentation): add logging for non-detection area evaluation when no annotated t4 dataset is found
  ---------
* feat(obstacle_segmentation): set goal pose using rosbag instead of t4dataset infomation (`#318 <https://github.com/tier4/driving_log_replayer_v2/issues/318>`_)
  * feat(obstacle_segmentation): set goal pose using rosbag instead of t4dataset infomation
  * chore
  * chore
  ---------
* fix(post-process): pass use_case which does not have post-process (`#317 <https://github.com/tier4/driving_log_replayer_v2/issues/317>`_)
  * fix(post-process): pass use_case which does not have post-process
  * chore
  ---------
* feat: new route logic (`#305 <https://github.com/tier4/driving_log_replayer_v2/issues/305>`_)
  * add route logic
  * fix typo
  * remove unused func
  * feat: some fix on new-route-logic(`#316 <https://github.com/tier4/driving_log_replayer_v2/issues/316>`_)
  * fix some docs
  ---------
  Co-authored-by: Masato Saeki <78376491+MasatoSaeki@users.noreply.github.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* add needed topics to e2e configs (`#315 <https://github.com/tier4/driving_log_replayer_v2/issues/315>`_)
* Contributors: Kem (TiankuiXian), Kyoichi Sugahara, Masato Saeki, beomseok-kimm

3.16.0 (2026-02-27)
-------------------
* feat(remap): add a remap file for xx1 perception (`#312 <https://github.com/tier4/driving_log_replayer_v2/issues/312>`_)
  * Add a remap file for xx1 perception
  * pre-commit
  ---------
  Co-authored-by: TadaKazuto <kazuto.tada@tier4.jp>
* add topics for google map visualization on the lichtblick (`#311 <https://github.com/tier4/driving_log_replayer_v2/issues/311>`_)
* feat: add publish  scheme  for diffusion planner simulation (`#309 <https://github.com/tier4/driving_log_replayer_v2/issues/309>`_)
* feat(!perception_reproducer): add new usecase for reproduer test (`#303 <https://github.com/tier4/driving_log_replayer_v2/issues/303>`_)
  * tmp save reviewed code
  * save checked code.
  * temp save finished code.
  * tmp save, the node py is to be updated
  * tmp save, to be debug
  * some bugfixs
  * fix bug
  * fix bugs and pre-commit
  * add docs
  * typo
  * small bug
  * small bug
  * modify the overview docs
  * fix for comments
  ---------
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* chore(publishing): set 2d perception on for all_compoents tests (`#304 <https://github.com/tier4/driving_log_replayer_v2/issues/304>`_)
  * on 2d perception
  * publish v2x topic
  * add 2d perception topics to record
  * update config for traffic light recognition
  * Apply suggestion from @Copilot
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  ---------
  Co-authored-by: Masato Saeki <78376491+MasatoSaeki@users.noreply.github.com>
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* chore(ground_segmentation): refactor the function (`#306 <https://github.com/tier4/driving_log_replayer_v2/issues/306>`_)
  * chore(ground_segmentation): refactor the function
  * add row break
  ---------
* Contributors: Kem (TiankuiXian), Masato Saeki, Yuxuan Liu

3.15.2 (2026-01-30)
-------------------
* fix(perception): use localization kinematic in perception for planning (`#297 <https://github.com/tier4/driving_log_replayer_v2/issues/297>`_)
  * fix(perception): use localization kinematics in perception for planning_control
  * Update driving_log_replayer_v2/driving_log_replayer_v2/post_process/ros2_utils.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* fix: expand wait time for pre-task (`#296 <https://github.com/tier4/driving_log_replayer_v2/issues/296>`_)
* feat(planning_control): judge planning_factors' velocity (`#295 <https://github.com/tier4/driving_log_replayer_v2/issues/295>`_)
  * add velocity judgement
  * update readme and fix pre-commit
  * update UseCaseFormatVersion
  ---------
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* feat(planning_control): judge acceleration_to_wall (`#292 <https://github.com/tier4/driving_log_replayer_v2/issues/292>`_)
  * tmp save
  * fix logic bug
  * update samples
  * Update driving_log_replayer_v2/driving_log_replayer_v2/planning_control.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* add /api/operation_mode/state (`#294 <https://github.com/tier4/driving_log_replayer_v2/issues/294>`_)
* chore(config): add publish /tf for visualization (`#293 <https://github.com/tier4/driving_log_replayer_v2/issues/293>`_)
  * add publish tf for visualization
  * pre-commit
* Contributors: Kem (TiankuiXian), Masato Saeki

3.15.1 (2026-01-07)
-------------------
* feat!: change the result_json_path to result_jsonl_path (`#288 <https://github.com/tier4/driving_log_replayer_v2/issues/288>`_)
* feat: support mcap automatically in input (`#289 <https://github.com/tier4/driving_log_replayer_v2/issues/289>`_)
  * feat: support mcap automatically in input
  * Update driving_log_replayer_v2/driving_log_replayer_v2/rosbag.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * pre-commit
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* Contributors: Masato Saeki

3.15.0 (2025-12-26)
-------------------
* feat: remap /initialpose when use pose node (`#286 <https://github.com/tier4/driving_log_replayer_v2/issues/286>`_)
* refactor: devide the function in post process launch (`#284 <https://github.com/tier4/driving_log_replayer_v2/issues/284>`_)
* feat: add new feature to evaluate learning based planner (`#280 <https://github.com/tier4/driving_log_replayer_v2/issues/280>`_)
  * add new feature to evaluate learning based planner
  * feat: use `record_only` on open_loop_trajectory (`#281 <https://github.com/tier4/driving_log_replayer_v2/issues/281>`_)
  * feat: use  on open_loop_trajectory
  * pre-commit
  ---------
  * change name to timestep based trajectory
  * change name to time step based trajectory
  * missing file
  * change the name open_loop_trajectory to time_step_based_trajectory
  * add argument to specify output to result_archive
  * disable to use launch_vehicle_interface
  * fix about output directory
  * fix test
  * change record topic
  * fix test
  ---------
  Co-authored-by: Masato Saeki <78376491+MasatoSaeki@users.noreply.github.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* feat: add 95 percentile for processing time (`#283 <https://github.com/tier4/driving_log_replayer_v2/issues/283>`_)
* feat(result): show the visualization of `result.jsonl` (`#282 <https://github.com/tier4/driving_log_replayer_v2/issues/282>`_)
  * update
  * add cspell
  * refactor
  * refactor
  ---------
* feat(perception): visualize the whole bbox (`#278 <https://github.com/tier4/driving_log_replayer_v2/issues/278>`_)
* Contributors: Go Sakayori, Masato Saeki

3.14.6 (2025-12-12)
-------------------
* fix(planning_factor): more robust time-to-wall against emergency stops (`#276 <https://github.com/tier4/driving_log_replayer_v2/issues/276>`_)
  * more robust against emergency stops
  * fix bug
  * pre-commit
* feat(perception): create the empty csv when data is empty (`#275 <https://github.com/tier4/driving_log_replayer_v2/issues/275>`_)
* Contributors: Kem (TiankuiXian), Masato Saeki

3.14.5 (2025-12-09)
-------------------
* feat(perception): create empty csv in analysis phase when not exist result (`#273 <https://github.com/tier4/driving_log_replayer_v2/issues/273>`_)
* Contributors: Masato Saeki

3.14.4 (2025-12-08)
-------------------
* feat(post-process): add statistic metric in processing time (`#271 <https://github.com/tier4/driving_log_replayer_v2/issues/271>`_)
  * feat(post-process): add statistic_metrics_in_processing_time
  * add validation
  ---------
* fix(planning_control): fix localization-related bug of time-to-wall (`#270 <https://github.com/tier4/driving_log_replayer_v2/issues/270>`_)
  * fix N/A bug
  * fix bug
  * rename speed to velocity
* Contributors: Kem (TiankuiXian), Masato Saeki

3.14.3 (2025-12-05)
-------------------
* feat(post_process): analyze the processing time (`#267 <https://github.com/tier4/driving_log_replayer_v2/issues/267>`_)
  * init commit (todo is to implement add data and convert to like csv)
  * update
  * fix test
  * fix the test
  ---------
* feat(perception): change method to select the degradation topic when not specify (`#268 <https://github.com/tier4/driving_log_replayer_v2/issues/268>`_)
  * update
  * fix
  ---------
* feat(planning_control): add new evaluation item time_to_wall for planning_factor (`#265 <https://github.com/tier4/driving_log_replayer_v2/issues/265>`_)
  * tmp save
  * factor codes
  * remove chanages
  * polish code
  * update useCaseFormatVersion
  * add unit
  * pre-commit
  ---------
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* fix(lanelet2): fix the loading `TransverseMercatorProjector` (`#266 <https://github.com/tier4/driving_log_replayer_v2/issues/266>`_)
* Contributors: Kem (TiankuiXian), Masato Saeki

3.14.2 (2025-12-03)
-------------------
* feat(perception): update publish msg to understand easily (`#263 <https://github.com/tier4/driving_log_replayer_v2/issues/263>`_)
  * update for debug
  * update get_result
  * adopt the perception_2d
  * fix the test
  * fix the test
  * fix the test
  ---------
* feat(perception): enable to specify the degradation topic in CLI (`#259 <https://github.com/tier4/driving_log_replayer_v2/issues/259>`_)
  * base commit
  * add args degradation_topic
  ---------
* save api topics (`#262 <https://github.com/tier4/driving_log_replayer_v2/issues/262>`_)
* Contributors: Kem (TiankuiXian), Masato Saeki

3.14.1 (2025-12-01)
-------------------
* feat(lanelet): import autoware regulatory elements explicitly (`#258 <https://github.com/tier4/driving_log_replayer_v2/issues/258>`_)
* fix(perception): create planning_factor.jsonl in result_archive for perception use case (`#257 <https://github.com/tier4/driving_log_replayer_v2/issues/257>`_)
* Contributors: Masato Saeki

3.14.0 (2025-11-21)
-------------------
* feat: Add topics to pub in pc all comp option (`#254 <https://github.com/tier4/driving_log_replayer_v2/issues/254>`_)
  * Add topics to pub in pc all comp option
  * update record topic and publish config
  * remove additional changes
  ---------
  Co-authored-by: xtk8532704 <1041084556@qq.com>
* feat(perception): replace stop_reason to planning factor (`#253 <https://github.com/tier4/driving_log_replayer_v2/issues/253>`_)
  * update
  * add planning facor
  * update
  * update
  * fix scenario of ground_segmentation
  * remove unnecessary test
  * pre-commit
  * pre-commit
  * fix test
  * remove unnecessary row
  ---------
* chore(config): add new topic publish config for all_components tests (`#252 <https://github.com/tier4/driving_log_replayer_v2/issues/252>`_)
  * add new topic list for all_components test
  * add all_components_wo_loc config
  * fix bug
  * add words
  * add peakcon
* feat(planning_control): modify the metric condition to allow setting conditions for the metric.msg topic (`#249 <https://github.com/tier4/driving_log_replayer_v2/issues/249>`_)
  * feat(metric): modify the metric condition to allow setting conditions for the metric.msg topic
  * fix
  * fix floating-point error
  * Update driving_log_replayer_v2/driving_log_replayer_v2/planning_control.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * feat(planning_control): refactor code for `#249 <https://github.com/tier4/driving_log_replayer_v2/issues/249>`_ (`#251 <https://github.com/tier4/driving_log_replayer_v2/issues/251>`_)
  * update docs.
  * fix some bug and refactor codes
  * fix(docs): delete extra text
  * Update docs/use_case/planning_control.ja.md
  Co-authored-by: Masato Saeki  <78376491+MasatoSaeki@users.noreply.github.com>
  ---------
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  Co-authored-by: Kem (TiankuiXian) <1041084556@qq.com>
  Co-authored-by: Masato Saeki <78376491+MasatoSaeki@users.noreply.github.com>
* feat(planning_control): support testing multiple planning factors in a msg (`#250 <https://github.com/tier4/driving_log_replayer_v2/issues/250>`_)
  * support testing multiple planning factors in a msg
  * refactor code
  * fix typo
  * fix no factor bug
  * fix ci test failures
* Contributors: Kazunori-Nakajima, Kem (TiankuiXian), Masato Saeki, TadaKazuto

3.13.4 (2025-11-06)
-------------------
* refactor(perception, ground_segmentation): create base class for post process (`#243 <https://github.com/tier4/driving_log_replayer_v2/issues/243>`_)
  * introduce the base evaluator class
  * create base runner only perception, next step is to create it for ground segmentation
  * adapt ground_segmentation
  * pre-commit
  * create base model
  * refactor
  * adopt ground_segmentation
  * refactor!
  * pre-commit
  * adapt keyword
  * fix
  * chore
  * chore
  * fix path
  * refactor
  * pre-commit
  * fix test
  * pre-commit
  * fix test
  * update
  * update
  * add dataclass decolator
  * update
  * update
  * fix scenario
  ---------
* chore(planning_control): add comment and update UseCaseFormatVersion (`#246 <https://github.com/tier4/driving_log_replayer_v2/issues/246>`_)
* feat(planning_control): support judge distance (`#245 <https://github.com/tier4/driving_log_replayer_v2/issues/245>`_)
  * tmp save
  * update sample scenario
  * update docs
  * update error msgs
* feat(planning_control): reduce record topics (`#244 <https://github.com/tier4/driving_log_replayer_v2/issues/244>`_)
* feat(diagnostics): new diag judgement type (`#241 <https://github.com/tier4/driving_log_replayer_v2/issues/241>`_)
  * tmp save
  * update sample
  * fix typo
  * pre-commit
  * update code for comments
  * show percentage in Summary
  * for test
  * fix unit test
  * add unit tests
  ---------
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* feat(ground_segmentation): change to analyze evaluation to post-process  (`#238 <https://github.com/tier4/driving_log_replayer_v2/issues/238>`_)
  * fix(ground_segmentation): add record topic
  * feat: add ground segmentation post process
  * fix: timestamp
  * fix: matching timestamp
  * fix ground_segmentation post proc
  * enable ground segmentation post process
  * fix: post process
  * fix: record topic
  * refactor
  * delete unnecessary node
  * Update driving_log_replayer_v2/launch/post_process.launch.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * Update driving_log_replayer_v2/driving_log_replayer_v2/ground_segmentation_post_process.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * Update driving_log_replayer_v2/driving_log_replayer_v2/ground_segmentation_post_process.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * chore: add missing argument
  * refactor
  * pre-commit
  * Update docs/use_case/ground_segmentation.ja.md
  Co-authored-by: Toyozo Shimada <shimada.toyozo.lf@tut.jp>
  * Update docs/use_case/ground_segmentation.ja.md
  Co-authored-by: Toyozo Shimada <shimada.toyozo.lf@tut.jp>
  * Update docs/use_case/ground_segmentation.ja.md
  Co-authored-by: Toyozo Shimada <shimada.toyozo.lf@tut.jp>
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
  Co-authored-by: Toyozo Shimada <shimada.toyozo.lf@tut.jp>
* ci: update tool version (`#239 <https://github.com/tier4/driving_log_replayer_v2/issues/239>`_)
  * chore: delete maintainer
  * feat: update ruff
  * feat: update pre-commit tool version
  * feat: update github actions' tool version
  * fix: tool version
  * fix: add isort known-first-party
  * fix: ruff PD901
  ---------
* feat(localization): enable to turn off availability evaluation (`#236 <https://github.com/tier4/driving_log_replayer_v2/issues/236>`_)
  * make possible to disable Availability evaluation
  * update sample and documents
  * make availability condition lower snake case, and also make it optional
  * update UsecaseScenarioVersion
  * fix typo
  ---------
* chore: increase qos depth of diagnotics on recording (`#235 <https://github.com/tier4/driving_log_replayer_v2/issues/235>`_)
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* chore(planning_control): output results when planning_factors is empt as well (`#234 <https://github.com/tier4/driving_log_replayer_v2/issues/234>`_)
  * output results when planning_factors is empty.
  * refactor code
* fix profile func bug (`#233 <https://github.com/tier4/driving_log_replayer_v2/issues/233>`_)
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
* change topic name (`#179 <https://github.com/tier4/driving_log_replayer_v2/issues/179>`_)
* Contributors: Hayato Mizushima, Kem (TiankuiXian), Kosuke Takeuchi, Masato Saeki, Taiki Yamada, badai nguyen

3.13.3 (2025-10-08)
-------------------
* refactor: refactor arguments and get method in context (`#231 <https://github.com/tier4/driving_log_replayer_v2/issues/231>`_)
  * refactor
  * Update driving_log_replayer_v2/driving_log_replayer_v2/launch/argument.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * add comment
  * add commented arguments
  * adopt multi optional nodes
  * change storage type
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* fix(ndt_convergence): create valid rosbag (`#230 <https://github.com/tier4/driving_log_replayer_v2/issues/230>`_)
  * update
  * make valid rosbag
  * pre-commit
  * remove unnecessary code
  ---------
* feat(performance_diag): adopt new diag msg (`#209 <https://github.com/tier4/driving_log_replayer_v2/issues/209>`_)
  * adopt new diag msg
  * fix import
  * fix test
  * fix test
  ---------
* feat(perception): add perception recording topic (`#227 <https://github.com/tier4/driving_log_replayer_v2/issues/227>`_)
  * add map and localization topic and reduce raw image topic
  * add detection roi topic
  * fix test
  ---------
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* feat: better visualization for obstacle segmentation and support multipolygon (`#228 <https://github.com/tier4/driving_log_replayer_v2/issues/228>`_)
  * intersection_polygon (MultiPolygon)を追加
  * To iterate geoms property, add single_polygon_multipolygon.geoms
  * TypeError: 'type' object is not subscriptable出ないようにpoly: Union[Polygon, MultiPolygon]を追加した。
  * Use .geoms to get a list of individual polygons from the MultiPolygon
  * Use poly: Union[Polygon, MultiPolygon] only
  * Adjust the tab space for loop
  * change to isintance seperately with poly.exteriror.coords for multipolygon
  * delete unnecessary line (from typing import Union)
  * Add source code for shapely.errors.TopologicalError
  * save map topics
  * update marker of no detection area
  * add result topics
  * change a valure
  * pre-commit
  * change back to 0.1
  ---------
  Co-authored-by: MyatmonThiri <myatmon.thiri@tier4.jp>
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
* feat: pubish spicific topics via publish_profile (`#226 <https://github.com/tier4/driving_log_replayer_v2/issues/226>`_)
  * debugging
  * implement topics_profile
  * simplify code
  * add topics to save for perception
  * add topics to save for perception
  * update topics list of all use_cases
  * update unit test
  * rename argment
  * fix typo
  * refactor code
  * update scenario format version
  * remove unnecessary topic cause in perception not launch evaluator node
  * chore
  * update tests
  ---------
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* Contributors: Kem (TiankuiXian), Masato Saeki, Yoshi Ri

3.13.2 (2025-09-30)
-------------------
* feat(perception): add tensorrt_yolox detector execution (`#221 <https://github.com/tier4/driving_log_replayer_v2/issues/221>`_)
  * feat(remap): add all perception remap
  * add yolox execute
  add byte_tracker
  fix: add container
  fix: add decompressor
  * refactor
  * pre-commit
  * Update driving_log_replayer_v2/driving_log_replayer_v2/launch/camera_2d_detector.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * Update driving_log_replayer_v2/driving_log_replayer_v2/launch/camera_2d_detector.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * refactor
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* chore(perception): remove unnecessary args (`#224 <https://github.com/tier4/driving_log_replayer_v2/issues/224>`_)
* chore(localization): update topic saving list for visualization of localization tests (`#223 <https://github.com/tier4/driving_log_replayer_v2/issues/223>`_)
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
* feat(launch): support override of vehicle_model and sensor_model (`#222 <https://github.com/tier4/driving_log_replayer_v2/issues/222>`_)
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
* fix(planning_control): repair the planning factor condition logic (`#220 <https://github.com/tier4/driving_log_replayer_v2/issues/220>`_)
  * refactor code and json format
  * update sample
  * pre-commit
  ---------
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
* Contributors: Kem (TiankuiXian), Masato Saeki, badai nguyen

3.13.1 (2025-09-19)
-------------------
* chore: refactor time unit comment (`#218 <https://github.com/tier4/driving_log_replayer_v2/issues/218>`_)
* feat(localization): add args to switch to enable to use localization analysis in post-process (`#217 <https://github.com/tier4/driving_log_replayer_v2/issues/217>`_)
* feat(perception): add args to enable analysis (`#214 <https://github.com/tier4/driving_log_replayer_v2/issues/214>`_)
* feat(traffic_light): enable to specify the traffic light topic (`#213 <https://github.com/tier4/driving_log_replayer_v2/issues/213>`_)
* rebase develop (`#216 <https://github.com/tier4/driving_log_replayer_v2/issues/216>`_)
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
* fix(planning_control): a init bug of planning-factor result `#215 <https://github.com/tier4/driving_log_replayer_v2/issues/215>`_
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
* feat: publish conditions and results to topics (`#211 <https://github.com/tier4/driving_log_replayer_v2/issues/211>`_)
  * update record_topics
  * add result and condition publisher
  * save pointcloud map
  * Update driving_log_replayer_v2/driving_log_replayer_v2/evaluator.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * move publisher out of result_writer, remove condition publisher
  * refactor code.
  * remove None
  * modify other simulation type to publish the results
  ---------
  Co-authored-by: t4-adc <grp-rd-1-adc-admin@tier4.jp>
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* feat(remap): add all perception remap (`#212 <https://github.com/tier4/driving_log_replayer_v2/issues/212>`_)
* fix srv type for InitializeLocalization (`#208 <https://github.com/tier4/driving_log_replayer_v2/issues/208>`_)
* feat(localization): add check diagnostics flag condition (`#205 <https://github.com/tier4/driving_log_replayer_v2/issues/205>`_)
  * add scenario_path argument to autoware_localization_evaluation_scripts
  * rewrite document to match the current status
  * change my_localization to localization
  * fix spelling mistakes
  * fix typo
  * update mirrors-prettier
  * fix md style
  ---------
* Contributors: Kem (TiankuiXian), Masato Saeki, Taiki Yamada, badai nguyen

3.13.0 (2025-09-02)
-------------------
* feat(perception): add the new criteria stop_reason (`#202 <https://github.com/tier4/driving_log_replayer_v2/issues/202>`_)
  * init commit
  * pre-commit
  * fix typo
  * change variable name, import package in package.xml and test
  * fix for header
  * fix test
  * create csv for analysis
  * pre-commit
  * use convert function
  * remove unused key
  * pre-commit
  * fix path
  * fix test
  * change autoware args
  * fix test
  * add try error
  * update scenario format
  * update scenario format
  * fix evaluation type
  * fix test
  * fix test
  * convert to str from literal
  * use nanosecond
  * update time
  * fix timeout format
  * use float
  * update docs
  ---------
* feat(localization): make conditions detachable (`#203 <https://github.com/tier4/driving_log_replayer_v2/issues/203>`_)
  * make localization conditions detachable
  * fix mistake between tp and nvtl
  ---------
* feat: update ground segmentation evaluator to be compatible with lidarseg dataset(resubmission of `#156 <https://github.com/tier4/driving_log_replayer_v2/issues/156>`_) (`#201 <https://github.com/tier4/driving_log_replayer_v2/issues/201>`_)
  * wip
  * [fix]
  * update
  * remove annotated_rosbag mode
  * fix
  * Remove references to annotated_rosbag from documentation and sample scenario
  * fix document
  * update default value for evaluation_target_topic in ground_segmentation launch file
  * fix spell
  * refactor
  * fix document
  * fix redundant writing
  * fix ground_truth structure
  * update docs
  * update cspell
  * update sample scenario
  * add Datasets
  * fix docs
  * [update] allow multiple label selection
  * [update] add multiple label evaluation process
  * [update] modify sample scenario
  * [update] remove vehicle_model
  * [update] FormatVersion
  * [modify] docs
  * use raise instead of assert
  ---------
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* Contributors: Masato Saeki, Taiki Yamada, Toyozo Shimada

3.12.0 (2025-08-19)
-------------------
* feat(planning_control): add checking the behavior of planning_factor  (`#193 <https://github.com/tier4/driving_log_replayer_v2/issues/193>`_)
  * refactoring planning control
  * pre-commit
  * Apply suggestions from code review
  Thank you for polishing the code, you are right!
  Co-authored-by: Masato Saeki  <78376491+MasatoSaeki@users.noreply.github.com>
  * update docs
  * feat(planning_control): update format version for planning_control (`#199 <https://github.com/tier4/driving_log_replayer_v2/issues/199>`_)
  * update format version
  * Update planning_control.py
  ---------
  * fix docs errors
  ---------
  Co-authored-by: Masato Saeki <78376491+MasatoSaeki@users.noreply.github.com>
* chore(perception): add validation for CUSTOM of CriteriaLevel (`#188 <https://github.com/tier4/driving_log_replayer_v2/issues/188>`_)
  * chore
  * Update driving_log_replayer_v2/driving_log_replayer_v2/criteria/perception.py
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * chore
  * update conditions
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* feat: add naming of conditon and criteria (`#194 <https://github.com/tier4/driving_log_replayer_v2/issues/194>`_)
  * add naming for conditon and criteria
  * update planning factor
  * change criteriaName to criteria_name
  * update UseCaseFormatVersion
  ---------
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* feat: publish the topic in rosbag as pre-task before play rosbag (`#192 <https://github.com/tier4/driving_log_replayer_v2/issues/192>`_)
  * init impl
  * fix
  * run pre-commit
  * use comma separate instead of using regex
  * change start time to 0.1 sec
  * fix typehint in generator
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * add break conditions
  * change magic number to variable
  * adopt not existing publish_topic_from_rosbag
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* feat(lanelet): support TM-based map loading (`#189 <https://github.com/tier4/driving_log_replayer_v2/issues/189>`_)
  * Support TM-based map loading
  * feat(lanelet): support multiple map projector (`#191 <https://github.com/tier4/driving_log_replayer_v2/issues/191>`_)
  * update code
  * use pydantic
  * change MapOrigin to optional variable
  ---------
  ---------
  Co-authored-by: Masato Saeki <78376491+MasatoSaeki@users.noreply.github.com>
* Contributors: Kem (TiankuiXian), ManabuSasaki0811, Masato Saeki

3.11.1 (2025-08-17)
-------------------
* feat(perception): update test caused by adding the `nuscene_object_results` in perception_eval (`#198 <https://github.com/tier4/driving_log_replayer_v2/issues/198>`_)
  * update test for perception_eval
  * update dependancy and cspell
  * update
  * update
  * update
  ---------
* fix(topic remapping): a bug of remapping regarding goal_pose (`#196 <https://github.com/tier4/driving_log_replayer_v2/issues/196>`_)
  * fix planning control route msg remapping bug
  * refactor code
  ---------
* chore(Metric Score): fix variable name (`#183 <https://github.com/tier4/driving_log_replayer_v2/issues/183>`_)
  * chore: fix variable name
  * chore: add timing
  * chore: fix inf to nan
  * chore: fix unittest
  * chore: remove time
  ---------
* feat(perception): add TN to jsonl  for fp validation (`#187 <https://github.com/tier4/driving_log_replayer_v2/issues/187>`_)
  * add TN to jsonl  for fp validation
  * fix test
  * fix test
  * fix test
  ---------
* feat(perception): handle TrackedObjects and PredictedObjects type in fp validation (`#186 <https://github.com/tier4/driving_log_replayer_v2/issues/186>`_)
  * handle other type in fp validation
  * fix typo
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* Contributors: Kem (TiankuiXian), Masato Saeki, Yi-Hsiang Fang (Vivid)

3.11.0 (2025-07-15)
-------------------
* fix(perception): fix scenario for perception (`#185 <https://github.com/tier4/driving_log_replayer_v2/issues/185>`_)
  * fix(perception): fix scenario for perception
  * fix test code
  ---------
* feat(perception): add key to specify degradation topic (`#182 <https://github.com/tier4/driving_log_replayer_v2/issues/182>`_)
  * add key to specify degradation topic
  * update scenario
  ---------
* feat: add x2_perception remap profile (`#178 <https://github.com/tier4/driving_log_replayer_v2/issues/178>`_)
* feat: update ruff version (`#176 <https://github.com/tier4/driving_log_replayer_v2/issues/176>`_)
* use function get_num_gt() of perception_eval (`#177 <https://github.com/tier4/driving_log_replayer_v2/issues/177>`_)
* enable to use fp_validation (`#175 <https://github.com/tier4/driving_log_replayer_v2/issues/175>`_)
* chore(evaluation_detection): import from absolute source  (`#172 <https://github.com/tier4/driving_log_replayer_v2/issues/172>`_)
  * feat: changes for new perception eval feat
  * chore: absolute path in test
  ---------
* Contributors: Hayato Mizushima, Masato Saeki, Yi-Hsiang Fang (Vivid), badai nguyen

3.10.2 (2025-06-26)
-------------------
* revert(perception): show final metrics (`#168 <https://github.com/tier4/driving_log_replayer_v2/issues/168>`_)
  * Revert "feat(perception): delete final metrics in perception (`#143 <https://github.com/tier4/driving_log_replayer_v2/issues/143>`_)"
  This reverts commit 7d63425f4953e51000610dc85c82140be1bc508c.
  * refactor
  * fix init variable
  ---------
* feat(perception): change variable name for analysis and default value, and add topic to evaluate (`#169 <https://github.com/tier4/driving_log_replayer_v2/issues/169>`_)
  * change variable name for analysis and default value
  * fix test
  ---------
* feat: add timestamps for predicted path (`#164 <https://github.com/tier4/driving_log_replayer_v2/issues/164>`_)
* Contributors: Kotaro Uetake, Masato Saeki

3.10.1 (2025-06-20)
-------------------
* feat: update localization result (`#165 <https://github.com/tier4/driving_log_replayer_v2/issues/165>`_)
  * Added localization_update_jsonl
  * Fixed to use "summary.json"
  * Fixed to open as "a"
  * Updated the sample
  * Revert "Fixed to open as "a""
  This reverts commit 14516364723b5d566819c7e9589d85c00c2dee50.
  * Fixed the update script
  * Updated result.json
  * Added ,
  * Update driving_log_replayer_v2/scripts/localization_update_result_json.py
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
  * fix: append when result_data > 0
  ---------
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* remove minoda-san and add saeki as maintainer (`#166 <https://github.com/tier4/driving_log_replayer_v2/issues/166>`_)
* Contributors: Masato Saeki, SakodaShintaro

3.10.0 (2025-06-06)
-------------------
* feat: `#140 <https://github.com/tier4/driving_log_replayer_v2/issues/140>`_ update planning control evlauator (`#155 <https://github.com/tier4/driving_log_replayer_v2/issues/155>`_)
  * feat: evaluate PlanningFactorArray
  * feat: update
  * feat: update scenario
  * feat: update node
  * chore: add sample
  * feat: skip test
  * fix: default value
  * fix: skip condition
  * feat: update PlanningFactorContainer
  * fix: condition
  * fix: set variable
  * fix: list condition
  * fix: additional result check
  * feat: set frame
  * fix: update
  * fix: access field
  * fix: unhashable
  * docs: update sample scenario
  * docs: update scenario
  * fix: pre-commit
  * docs: add sample result.json
  * docs: update
  * docs: update
  * fix: add dependency
  * docs: add English document
  * feat: add judgement flag
  * docs: update document
  * fix: sort
  ---------
* Contributors: Hayato Mizushima

3.9.0 (2025-06-06)
------------------
* fix: replace InitializeLocalization srv (`#161 <https://github.com/tier4/driving_log_replayer_v2/issues/161>`_)
  * Replaced InitializeLocalization srv
  * Sorted
  * Test commit after fixing npm dependencies
  * Applied the formatter
  ---------
* feat: delete system defined remap (`#159 <https://github.com/tier4/driving_log_replayer_v2/issues/159>`_)
* Contributors: Hayato Mizushima, SakodaShintaro

3.8.5 (2025-06-03)
------------------
* feat: post process reindex (`#158 <https://github.com/tier4/driving_log_replayer_v2/issues/158>`_)
  * chore: reindex bag in post process
  * chore: reindex in post process
  ---------
* feat: use diagnostics in planning control (`#146 <https://github.com/tier4/driving_log_replayer_v2/issues/146>`_)
  * feat: subscribe
  * feat: update scenario format
  * feat: support version
  * feat: diag
  * feat: update
  * fix: diag
  * feat: update
  * fix: pre-commit
  * docs: update docs
  * feat(WIP): merge result
  * fix: pre-commit
  * fix: spell
  * feat: update
  * feat: add additional mode
  * feat: add post process
  * revert: additional mode
  * fix: file handler
  * fix: summary
  * fix: noqa
  ---------
* feat: ResultEditor (`#153 <https://github.com/tier4/driving_log_replayer_v2/issues/153>`_)
* feat: add ResultReader (`#151 <https://github.com/tier4/driving_log_replayer_v2/issues/151>`_)
* Contributors: Hayato Mizushima

3.8.4 (2025-05-09)
------------------
* change args False to True (`#147 <https://github.com/tier4/driving_log_replayer_v2/issues/147>`_)
* Contributors: Masato Saeki

3.8.3 (2025-05-04)
------------------
* feat(perception): add consecutive fn spans (`#130 <https://github.com/tier4/driving_log_replayer_v2/issues/130>`_)
  * fundamental commit
  * add consecutive_fn_spans
  * chore
  * refactor
  ---------
* Contributors: Masato Saeki

3.8.2 (2025-05-02)
------------------
* feat(perception): delete final metrics in perception (`#143 <https://github.com/tier4/driving_log_replayer_v2/issues/143>`_)
  * diet
  * delete sample
  * split dict to each variable
  * change  variable
  * change function name and adjust order
  ---------
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* feat(perception): add args range (`#142 <https://github.com/tier4/driving_log_replayer_v2/issues/142>`_)
  * add args range
  * change default distance
  ---------
* Contributors: Masato Saeki

3.8.1 (2025-04-25)
------------------
* feat(perception): regular expression and the way to represent None (`#137 <https://github.com/tier4/driving_log_replayer_v2/issues/137>`_)
  * fix regular expression and the way to represent None
  * add missing quotation
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* Contributors: Masato Saeki

3.8.0 (2025-04-24)
------------------
* feat: set mcap as default (`#135 <https://github.com/tier4/driving_log_replayer_v2/issues/135>`_)
* feat(perception): handle storage options (`#136 <https://github.com/tier4/driving_log_replayer_v2/issues/136>`_)
  * handle_storage_options
  * add tag require
  ---------
* Contributors: Hayato Mizushima, Masato Saeki

3.7.3 (2025-04-23)
------------------
* Added `/localization/acceleration` into the record topic list (`#132 <https://github.com/tier4/driving_log_replayer_v2/issues/132>`_)
* Contributors: SakodaShintaro

3.7.2 (2025-04-22)
------------------
* add prediction impl (`#127 <https://github.com/tier4/driving_log_replayer_v2/issues/127>`_)
* add remove command to check even if post-process is fail (`#131 <https://github.com/tier4/driving_log_replayer_v2/issues/131>`_)
* Contributors: Masato Saeki

3.7.1 (2025-04-20)
------------------
* feat(perception): add analyzer (`#125 <https://github.com/tier4/driving_log_replayer_v2/issues/125>`_)
  * add analyze
  * save scenario yaml
  * fix
  * add external interface
  * expand for cli
  * run pre-commit
  * chore
  * chore
  * refactor
  * remove as_posix()
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
  * add require tag in argparse
  * run pre-commit
  * add np.nan if object to evaluate is nothing and fill str(nan)
  * add cspell
  ---------
  Co-authored-by: Copilot <175728472+Copilot@users.noreply.github.com>
* Contributors: Masato Saeki

3.7.0 (2025-04-12)
------------------
* feat(perception): replace evaluation in runtime to evaluation in post-processing (`#120 <https://github.com/tier4/driving_log_replayer_v2/issues/120>`_)
  * fundamental commit
  * fix arch
  * pre-commit
  * chore
  * backward compatibility
  * modify readme
  * pass ci
  * fix: delete duplicated method (`#124 <https://github.com/tier4/driving_log_replayer_v2/issues/124>`_)
  * merge if condition about record_only
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
  * add loginfo for finishing post process of perception
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
  * add readme in English
  * refactor
  * handle with futuer tf
  * modify English README
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
  * translate from Japanese to English
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
  ---------
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: Masato Saeki

3.6.5 (2025-04-08)
------------------
* chore: update tool version (`#122 <https://github.com/tier4/driving_log_replayer_v2/issues/122>`_)
  * chore: update ruff and pre-commit tool version
  * fix: auto fix
  * fix: ruff C420
  ---------
* Contributors: Hayato Mizushima

3.6.4 (2025-03-27)
------------------
* feat: exclude data while initialization from performance diag total evaluation (`#116 <https://github.com/tier4/driving_log_replayer_v2/issues/116>`_)
  * Exclude data while initialization from eval
  * Fix pre-commit issue
  * Remove unnecessary line space
  * Remove unnecessary line space
  * fix: value
  * fix: unit test
  ---------
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: TadaKazuto

3.6.3 (2025-03-27)
------------------
* revert: remap localization topic (`#117 <https://github.com/tier4/driving_log_replayer_v2/issues/117>`_)
* Contributors: Hayato Mizushima

3.6.2 (2025-03-14)
------------------
* feat: dlr_all -> all_components (`#114 <https://github.com/tier4/driving_log_replayer_v2/issues/114>`_)
* Contributors: Hayato Mizushima

3.6.1 (2025-03-11)
------------------
* change saved topic (`#111 <https://github.com/tier4/driving_log_replayer_v2/issues/111>`_)
* Contributors: Masato Saeki

3.6.0 (2025-03-10)
------------------
* feat: support localization post process (`#109 <https://github.com/tier4/driving_log_replayer_v2/issues/109>`_)
  * refactor: split pre-task, simulation
  * feat: launch pre_process and post_process
  * feat: launch step
  * feat: parse argument and launch simulation
  * feat: pass output dir
  * feat: run post process
  * fix: output_dir
  * feat: add save-dir-relative option
  * fix: update copyright
  * Update driving_log_replayer_v2/launch/post_process.launch.py
  Co-authored-by: SakodaShintaro <shintaro.sakoda@tier4.jp>
  * feat: update remap_str
  * fix: lint
  * feat: add exec_depend
  ---------
  Co-authored-by: SakodaShintaro <shintaro.sakoda@tier4.jp>
* refactor: launch (`#108 <https://github.com/tier4/driving_log_replayer_v2/issues/108>`_)
* Contributors: Hayato Mizushima

3.5.0 (2025-02-28)
------------------
* feat: ndt convergence (`#105 <https://github.com/tier4/driving_log_replayer_v2/issues/105>`_)
  * feat: update
  * feat: output dummy result.jsonl
  * feat: remove launch_ndt_convergence to ndt_convergence.py
  * feat: output dummy bag for evaluator
  * feat: add remap
  * refactor: remap operation
  ---------
* refactor: remap operation (`#106 <https://github.com/tier4/driving_log_replayer_v2/issues/106>`_)
* refactor: output dummy result jsonl (`#104 <https://github.com/tier4/driving_log_replayer_v2/issues/104>`_)
* feat: ndt convergence (`#103 <https://github.com/tier4/driving_log_replayer_v2/issues/103>`_)
  * feat: switch launch
  * fix: LogInfo
  ---------
* Contributors: Hayato Mizushima

3.4.2 (2025-02-25)
------------------
* fix: initialization order (`#101 <https://github.com/tier4/driving_log_replayer_v2/issues/101>`_)
  * fix: initialization order
  * fix: order
  ---------
* refactor: prepare paths (`#99 <https://github.com/tier4/driving_log_replayer_v2/issues/99>`_)
  * refactor: prepare paths
  * refactor: variable
  ---------
* refactor: launch argument (`#98 <https://github.com/tier4/driving_log_replayer_v2/issues/98>`_)
  * refactor: ensure_arg_compatibility
  * chore: update
  * feat: update default value of pose
  * fix: default pose_str value
  ---------
* refactor: launch argument (`#97 <https://github.com/tier4/driving_log_replayer_v2/issues/97>`_)
* refactor: bag operation (`#96 <https://github.com/tier4/driving_log_replayer_v2/issues/96>`_)
  * refactor: bag operation
  * refactor: launch argument
  * fix: add copyright
  ---------
* refactor: launch const (`#95 <https://github.com/tier4/driving_log_replayer_v2/issues/95>`_)
* refactor: launch remap (`#94 <https://github.com/tier4/driving_log_replayer_v2/issues/94>`_)
* Contributors: Hayato Mizushima

3.4.1 (2025-02-21)
------------------
* feat: change use case name (`#92 <https://github.com/tier4/driving_log_replayer_v2/issues/92>`_)
  * feat: change all -> dlr2_all
  * feat: update use case name
  ---------
* Contributors: Hayato Mizushima

3.4.0 (2025-02-20)
------------------
* feat: all component test (`#90 <https://github.com/tier4/driving_log_replayer_v2/issues/90>`_)
  * feat: add all component setting
  * feat: all component evaluation uses record only mode
  * add record topic for all component test
  ---------
  Co-authored-by: MasatoSaeki <masato.saeki@tier4.jp>
* Contributors: Hayato Mizushima

3.3.3 (2025-02-19)
------------------

3.3.2 (2025-02-10)
------------------

3.3.1 (2025-01-30)
------------------
* Merge pull request `#82 <https://github.com/tier4/driving_log_replayer_v2/issues/82>`_ from tier4/fix/cast-pose-value-to-float
  fix: convert int value to float
* fix: add copyright
* fix: convert int value to float
* Contributors: Hayato Mizushima

3.3.0 (2025-01-24)
------------------
* Merge tag '2.7.0' into chore/merge-v1-2.7.0
* Contributors: Hayato Mizushima

3.2.0 (2025-01-14)
------------------
* Merge pull request `#78 <https://github.com/tier4/driving_log_replayer_v2/issues/78>`_ from tier4/feat/merge-message-update-from-v1
  feat: merge message update
* feat: merge message update
* Contributors: Hayato Mizushima

3.1.3 (2025-01-06)
------------------
* feat: update github actions (`#76 <https://github.com/tier4/driving_log_replayer_v2/issues/76>`_)
  * feat: update github actions
  * fix: remove Removed Rules
  * chore: noqa PLC0206
  ---------
* Contributors: Hayato Mizushima

3.1.2 (2024-12-27)
------------------
* fix(traffic_light): enable to calculate correct distance from ego to traffic light (`#74 <https://github.com/tier4/driving_log_replayer_v2/issues/74>`_)
  * fix distance from ego to tl
  * remove debug code
  ---------
* Contributors: Masato Saeki

3.1.1 (2024-12-25)
------------------
* feat(perception): enable to specify `region` filter. (`#68 <https://github.com/tier4/driving_log_replayer_v2/issues/68>`_)
  * fundamental commit
  * fix
  * fix bug
  * add validator
  * fix validation
  * set default value
  * add sample
  * fix validate and run pre-commit
  * fix check algo
  * fix docs
  * adopt it for traffic light
  * fix sample scenario file
  * chore: update UseCaseFormatVersion of perception and traffic_light
  ---------
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: Masato Saeki

3.1.0 (2024-12-20)
------------------
* Merge pull request `#70 <https://github.com/tier4/driving_log_replayer_v2/issues/70>`_ from tier4/feat/merge-autoware-lenelet2-extension
  feat: merge autoware lenelet2 extension
* Revert "feat: merge autoware lenelet2 extension (`#69 <https://github.com/tier4/driving_log_replayer_v2/issues/69>`_)"
  This reverts commit c1e10d62f6c20878136b0d314e2d9f1c9c9a4520.
* feat: merge autoware lenelet2 extension (`#69 <https://github.com/tier4/driving_log_replayer_v2/issues/69>`_)
  * feat: no longer be maintained
  * fix: update lanelet2 extension (`#586 <https://github.com/tier4/driving_log_replayer_v2/issues/586>`_)
  * chore: release 2.5.0 (`#587 <https://github.com/tier4/driving_log_replayer_v2/issues/587>`_)
  * 2.5.0
  * fix: merge
  ---------
* fix: merge
* Merge remote-tracking branch 'v1/main' into feat/merge-autoware-lenelet2-extension
* Contributors: Hayato Mizushima

3.0.2 (2024-12-19)
------------------
* fix: type hint (`#65 <https://github.com/tier4/driving_log_replayer_v2/issues/65>`_)
  * fix: type hint
  * fix: type hint
  ---------
* Contributors: Hayato Mizushima

3.0.1 (2024-12-13)
------------------
* docs: add ground segmentation (`#63 <https://github.com/tier4/driving_log_replayer_v2/issues/63>`_)
  * docs: add ground segmentation document
  * modified
  * modified
  * typo
  * modify url
  * fix: typo
  * Update docs/use_case/ground_segmentation.ja.md
  * Update docs/use_case/ground_segmentation.ja.md
  * Update docs/use_case/ground_segmentation.en.md
  * Update docs/use_case/ground_segmentation.en.md
  * Update docs/use_case/ground_segmentation.en.md
  * Update docs/use_case/ground_segmentation.en.md
  * docs: fix dataset path absolute to relative
  * feat: disable sensing
  ---------
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
  Co-authored-by: badai nguyen <94814556+badai-nguyen@users.noreply.github.com>
* Contributors: Toyozo Shimada

3.0.0 (2024-12-05)
------------------
* feat: import changelog from v1
* feat: diag evaluator (`#42 <https://github.com/tier4/driving_log_replayer_v2/issues/42>`_)
  * feat: add node
  * feat(WIP): DiagConditions
  * feat: update
  * fix: CMakeLists.txt
  * fix: add launch config
  * fix: level check
  * docs: add ja
  * docs: add en document
  * fix: pre-commit
  * fix: pre-commit
  * feat: unit test
  * feat: update unit test
  * fix: lint
  * feat: add use case args
  ---------
* Merge pull request `#55 <https://github.com/tier4/driving_log_replayer_v2/issues/55>`_ from tier4/feat/merge-ground-segmentation-evaluator
  feat: merge ground segmentation evaluator
* feat: enable system_monitor (`#56 <https://github.com/tier4/driving_log_replayer_v2/issues/56>`_)
* feat: add use case launch argument (`#54 <https://github.com/tier4/driving_log_replayer_v2/issues/54>`_)
  * feat: support use case launch argument
  * fix: order
  ---------
* Merge branch 'feat/add-use-case-launch-argument' into feat/merge-ground-segmentation-evaluator
* fix: order
* feat: support use case launch argument
* feat: split launch config by use case (`#53 <https://github.com/tier4/driving_log_replayer_v2/issues/53>`_)
  * feat: split launch config by use case
  * feat: import launch_config
  * fix: replace " with '
  * fix: typo
  * fix: copyright
  ---------
* fix: use wrong setting (`#52 <https://github.com/tier4/driving_log_replayer_v2/issues/52>`_)
* fix: replace TierIV with TIER IV (`#51 <https://github.com/tier4/driving_log_replayer_v2/issues/51>`_)
* feat: update launch config
* fix: replace TierIV with TIER IV
* Merge remote-tracking branch 'v1/main' into feat/merge-ground-segmentation-evaluator
* feat: planning control metric msg (`#43 <https://github.com/tier4/driving_log_replayer_v2/issues/43>`_)
  * feat: add metric msg
  * feat: update scenario format
  * feat: aeb evaluation
  * feat: update
  * feat: update
  * feat: delete sample
  * feat: update unit test
  * fix: lint
  * fix: update repos
  * fix: update depend
  * docs: update
  * revert: dependency.repos
  ---------
* feat: use cmd sleep for delay (`#50 <https://github.com/tier4/driving_log_replayer_v2/issues/50>`_)
* feat: remap profile (`#48 <https://github.com/tier4/driving_log_replayer_v2/issues/48>`_)
  * feat: add launch argument remap_profile
  * fix: access invalid field
  * fix: resolve symlink
  * fix: ruff lint
  * fix: ruff C901
  * Rename and add remap profiles
  * Remove empty lines
  * Add an empty line at the last
  * Remove unnecessary tabs
  ---------
  Co-authored-by: TadaKazuto <kazuto.tada@tier4.jp>
* feat: set use_aeb_autoware_state_check (`#46 <https://github.com/tier4/driving_log_replayer_v2/issues/46>`_)
* fix: remap topic to be unique (`#45 <https://github.com/tier4/driving_log_replayer_v2/issues/45>`_)
* feat: bag play remap (`#44 <https://github.com/tier4/driving_log_replayer_v2/issues/44>`_)
  * feat: remap topics
  * fix: remap command
  ---------
* fix: get launch context (`#41 <https://github.com/tier4/driving_log_replayer_v2/issues/41>`_)
  * fix: with_autoware false mode
  * chore: value
  * fix: ruff lint
  ---------
* Merge branch 'main' into v2/develop
* Merge branch 'main' into v2/develop
* Merge branch 'main' into v2/develop
* feat: support record only mode (`#38 <https://github.com/tier4/driving_log_replayer_v2/issues/38>`_)
  * feat: support record only mode
  * chore: update sample argument
  * fix: shutdown when bag play ends
  * fix: sample record regex
  * fix: output dummy result.jsonl
  * feat: mcap zstd_fast
  * feat: support storage type switch
  * feat: update default value
  ---------
* Merge branch 'main' into v2/develop
* feat: merge qos.yaml (`#37 <https://github.com/tier4/driving_log_replayer_v2/issues/37>`_)
* refactor(launch): Output message if module is not launched (`#36 <https://github.com/tier4/driving_log_replayer_v2/issues/36>`_)
* Merge branch 'main' into v2/develop
* Merge branch 'main' into v2/develop
* fix: return dataset index (`#31 <https://github.com/tier4/driving_log_replayer_v2/issues/31>`_)
  * chore: return error msg
  * fix: return idx_int
  ---------
* feat: add t4_dataset_id (`#30 <https://github.com/tier4/driving_log_replayer_v2/issues/30>`_)
* feat: add argument t4_dataset_path for compatibility with v1 (`#29 <https://github.com/tier4/driving_log_replayer_v2/issues/29>`_)
  * feat: add argument t4_dataset_path for compatibility with v1
  * fix: extract_index
  ---------
* feat: set dataset index (`#28 <https://github.com/tier4/driving_log_replayer_v2/issues/28>`_)
* refactor: launch (`#27 <https://github.com/tier4/driving_log_replayer_v2/issues/27>`_)
* refactor: launch (`#26 <https://github.com/tier4/driving_log_replayer_v2/issues/26>`_)
* fix: path name to keep compatibility of v1 (`#25 <https://github.com/tier4/driving_log_replayer_v2/issues/25>`_)
* fix: update diag UseCaseFormatVersion (`#24 <https://github.com/tier4/driving_log_replayer_v2/issues/24>`_)
* feat: create latest log directory symlink (`#22 <https://github.com/tier4/driving_log_replayer_v2/issues/22>`_)
* docs: update architecture graph (`#19 <https://github.com/tier4/driving_log_replayer_v2/issues/19>`_)
  * docs: add planning_control use case
  * docs: update architecture graph
  * fix: ruff SIM103
  ---------
* Merge branch 'main' into v2
* Merge branch 'develop' into v2
* Merge branch 'develop' into v2
* Merge branch 'main' into v2
* feat: rename driving log replayer v2 (`#18 <https://github.com/tier4/driving_log_replayer_v2/issues/18>`_)
  * feat: replace log_evaluator with driving_log_replayer_v2
  * feat: replace LogEvaluator with DLREvaluatorV2
  * fix: pre-commit
  * fix: command
  * chore: update graph
  ---------
* Contributors: Hayato Mizushima, iwatake

2.7.0 (2025-01-24)
------------------
* feat: add autoware\_ prefix to component_state_monitor (`#591 <https://github.com/tier4/driving_log_replayer/issues/591>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: Ryohsuke Mitsudome

2.6.0 (2025-01-14)
------------------
* feat: update message type (`#589 <https://github.com/tier4/driving_log_replayer/issues/589>`_)
  Co-authored-by: Shintaro Sakoda <shintaro.sakoda@tier4.jp>
* Contributors: Hayato Mizushima

2.5.0 (2024-12-19)
------------------
* fix: update lanelet2 extension (`#586 <https://github.com/tier4/driving_log_replayer/issues/586>`_)
* Contributors: Hayato Mizushima

2.4.0 (2024-11-20)
------------------
* feat: add ground_segmentation_evaluator  (`#528 <https://github.com/tier4/driving_log_replayer/issues/528>`_)
  Co-authored-by: toyozoshimada <toyozo.shimada@tier4.jp>
* Contributors: Toyozo Shimada

2.3.11 (2024-11-02)
-------------------
* perf: 2x processing speedup (`#581 <https://github.com/tier4/driving_log_replayer/issues/581>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: ralwing

2.3.10 (2024-11-01)
-------------------
* fix: condition to judge diag name (`#582 <https://github.com/tier4/driving_log_replayer/issues/582>`_)
* Contributors: Hayato Mizushima

2.3.9 (2024-10-28)
------------------
* feat: update pre commit and ruff (`#579 <https://github.com/tier4/driving_log_replayer/issues/579>`_)
* Contributors: Hayato Mizushima

2.3.8 (2024-10-17)
------------------
* ci: add sonar cloud (`#577 <https://github.com/tier4/driving_log_replayer/issues/577>`_)
* Contributors: chris-tier4, Hayato Mizushima

2.3.7 (2024-10-11)
------------------
* chore: vscode settings (`#574 <https://github.com/tier4/driving_log_replayer/issues/574>`_)
* fix: add record topics in localization scenario (`#575 <https://github.com/tier4/driving_log_replayer/issues/575>`_)
* Contributors: SakodaShintaro, Hayato Mizushima

2.3.6 (2024-10-09)
------------------
* feat: use uv (`#571 <https://github.com/tier4/driving_log_replayer/issues/571>`_)
* fix: check DiagnosticArray status length (`#572 <https://github.com/tier4/driving_log_replayer/issues/572>`_)
* Contributors: Hayato Mizushima

2.3.5 (2024-10-03)
------------------
* refactor: evaluator di (`#566 <https://github.com/tier4/driving_log_replayer/issues/566>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* fix: Handle missing scenario file and invalid Datasets (`#567 <https://github.com/tier4/driving_log_replayer/issues/567>`_)
* Contributors: ralwing

2.3.4 (2024-10-03)
------------------
* feat: add covariance information in jsonl (`#568 <https://github.com/tier4/driving_log_replayer/issues/568>`_)
* Contributors: Yoshi Ri

2.3.3 (2024-09-17)
------------------
* fix: ci
* docs: add v2 link
* Contributors: Hayato Mizushima

2.3.2 (2024-09-10)
------------------
* chore: update requirements.txt
* Contributors: Hayato Mizushima

2.3.1 (2024-08-26)
------------------
* docs: add use case pages (`#552 <https://github.com/tier4/driving_log_replayer/issues/552>`_)
* Contributors: Hayato Mizushima

2.3.0 (2024-08-23)
------------------
* fix: add exec_depend (`#550 <https://github.com/tier4/driving_log_replayer/issues/550>`_)
* fix(driving_log_replayer): add autoware prefix for map_height_fitter package (`#543 <https://github.com/tier4/driving_log_replayer/issues/543>`_)
* feat: remove black use ruff format (`#548 <https://github.com/tier4/driving_log_replayer/issues/548>`_)
* chore: update formatter linter (`#547 <https://github.com/tier4/driving_log_replayer/issues/547>`_)
* Contributors: Hayato Mizushima, Masaki Baba

2.2.4 (2024-08-21)
------------------
* feat: diag apply pass rate (`#545 <https://github.com/tier4/driving_log_replayer/issues/545>`_)
* Contributors: Hayato Mizushima

2.2.3 (2024-08-09)
------------------
docs: fix command option (`#539 <https://github.com/tier4/driving_log_replayer/issues/539>`_)
* Contributors: Miho Ueno


2.2.2 (2024-08-02)
------------------
* fix: use `pyquaternion` instead of `tf_transformations` (`#537 <https://github.com/tier4/driving_log_replayer/issues/537>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: Kotaro Uetake

2.2.1 (2024-07-30)
------------------
* fix: check length (`#535 <https://github.com/tier4/driving_log_replayer/issues/535>`_)
* fix: fix diag index error (`#534 <https://github.com/tier4/driving_log_replayer/issues/534>`_)
* Contributors: Hayato Mizushima, Takeshi Miura

2.2.0 (2024-07-29)
------------------
* Revert "Revert "feat(annotationless_perception): rename input diag topics (`#529 <https://github.com/tier4/driving_log_replayer/issues/529>`_)""
  This reverts commit 3215421ad780740575033f330fbf59d54b9b973b.
* Contributors: Kosuke Takeuchi

2.1.5 (2024-07-27)
------------------
* fix: delete old msg (`#531 <https://github.com/tier4/driving_log_replayer/issues/531>`_)
* feat: update dependency.repos to clone renewal core repositories  (`#497 <https://github.com/tier4/driving_log_replayer/issues/497>`_)
* Contributors: Hayato Mizushima, Yutaka Kondo

2.1.4 (2024-07-22)
------------------
* fix(traffic_light): remove autoware_perception_msgs in traffic_light (`#526 <https://github.com/tier4/driving_log_replayer/issues/526>`_)
* Contributors: Masato Saeki

2.1.3 (2024-07-19)
------------------
* docs: update can topic name (`#524 <https://github.com/tier4/driving_log_replayer/issues/524>`_)
* Contributors: Hayato Mizushima

2.1.2 (2024-07-17)
------------------
* fix(perception): resolve invalid access to `None` (`#521 <https://github.com/tier4/driving_log_replayer/issues/521>`_)
* Contributors: Hayato Mizushima, ktro2828

2.1.1 (2024-07-14)
------------------
* feat: add perception object info to jsonl (`#452 <https://github.com/tier4/driving_log_replayer/issues/452>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: Yoshi Ri

2.1.0 (2024-07-10)
------------------
* feat: use autoware project rviz (`#516 <https://github.com/tier4/driving_log_replayer/issues/516>`_)
* Contributors: Hayato Mizushima

2.0.12 (2024-07-09)
-------------------
* fix(traffic_light): different type (`#489 <https://github.com/tier4/driving_log_replayer/issues/489>`_)
* Contributors: MasatoSaeki

2.0.11 (2024-07-04)
-------------------
* chore: delete unused (`#509 <https://github.com/tier4/driving_log_replayer/issues/509>`_)
* fix: pre-commit
* chore: delete unused
* Contributors: Hayato Mizushima

2.0.10 (2024-07-04)
-------------------
* chore: merge rviz (`#507 <https://github.com/tier4/driving_log_replayer/issues/507>`_)
* fix: resolve invalid access to `critical_ground_truth_objects` (`#503 <https://github.com/tier4/driving_log_replayer/issues/503>`_)
* feat: interface in add_frame_result (`#499 <https://github.com/tier4/driving_log_replayer/issues/499>`_)
* Contributors: Hayato Mizushima, Kotaro Uetake, Masato Saeki

2.0.9 (2024-07-01)
------------------
* feat: add support of GT TP criteria (`#500 <https://github.com/tier4/driving_log_replayer/issues/500>`_)
* Contributors: Kotaro Uetake

2.0.8 (2024-06-24)
------------------
* fix: check DiagnosticArray length (`#493 <https://github.com/tier4/driving_log_replayer/issues/493>`_)
* fix: unit test (`#494 <https://github.com/tier4/driving_log_replayer/issues/494>`_)
* Contributors: Hayato Mizushima

2.0.7 (2024-06-21)
------------------
* fix: avoid error that `conf_mat_dict` is referenced before assignment (`#490 <https://github.com/tier4/driving_log_replayer/issues/490>`_)
* Contributors: Kotaro Uetake

2.0.6 (2024-06-20)
------------------
* feat: apply `PerceptionAnalysisResult` (`#483 <https://github.com/tier4/driving_log_replayer/issues/483>`_)
* fix: if there is no objects returns 100.0 (`#486 <https://github.com/tier4/driving_log_replayer/issues/486>`_)
* Contributors: Kotaro Uetake

2.0.5 (2024-06-11)
------------------
* docs: add trouble shooting
* Contributors: Hayato Mizushima

2.0.4 (2024-06-10)
------------------
* feat: add a criteria of yaw error (`#450 <https://github.com/tier4/driving_log_replayer/issues/450>`_)
* Contributors: Kotaro Uetake

2.0.3 (2024-06-10)
------------------
* feat(perception): add support of velocity criteria (`#425 <https://github.com/tier4/driving_log_replayer/issues/425>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: Kotaro Uetake

2.0.2 (2024-06-07)
------------------
* feat: `#465 <https://github.com/tier4/driving_log_replayer/issues/465>`_ annotaionless metric value (`#467 <https://github.com/tier4/driving_log_replayer/issues/467>`_)
* Contributors: Hayato Mizushima

2.0.1 (2024-06-07)
------------------
* docs: update quick start (`#473 <https://github.com/tier4/driving_log_replayer/issues/473>`_)
* feat: add rosbag2_storage_mcap (`#475 <https://github.com/tier4/driving_log_replayer/issues/475>`_)
* Contributors: Hayato Mizushima

2.0.0 (2024-06-06)
------------------
* feat!: autoware msg (`#472 <https://github.com/tier4/driving_log_replayer/issues/472>`_)
* Contributors: Hayato Mizushima

1.18.1 (2024-06-06)
-------------------
* docs: update document
* Contributors: Hayato Mizushima

1.18.0 (2024-06-05)
-------------------
* feat: use sim time (`#468 <https://github.com/tier4/driving_log_replayer/issues/468>`_)
* Contributors: Hayato Mizushima

1.17.0 (2024-05-28)
-------------------
* feat: `#389 <https://github.com/tier4/driving_log_replayer/issues/389>`_ set initial pose directly (`#399 <https://github.com/tier4/driving_log_replayer/issues/399>`_)
* Contributors: Hayato Mizushima

1.16.0 (2024-05-28)
-------------------
* chore: rename `FrameID.TRAFFIC_LIGHT` to `FrameID.CAM_TRAFFIC_LIGHT` (`#460 <https://github.com/tier4/driving_log_replayer/issues/460>`_)
* chore: restore topic name (`#458 <https://github.com/tier4/driving_log_replayer/issues/458>`_)
* feat: update tlr new interface (`#291 <https://github.com/tier4/driving_log_replayer/issues/291>`_)
* chore: cli delete json conversion (`#457 <https://github.com/tier4/driving_log_replayer/issues/457>`_)
* refactor: move function (`#451 <https://github.com/tier4/driving_log_replayer/issues/451>`_)
* Contributors: Hayato Mizushima, ktro2828

1.15.5 (2024-05-16)
-------------------
* feat: set use_perception_online_evaluator=true by default (`#449 <https://github.com/tier4/driving_log_replayer/issues/449>`_)
* Contributors: Hayato Mizushima

1.15.4 (2024-05-15)
-------------------
* chore: show full uuid (`#445 <https://github.com/tier4/driving_log_replayer/issues/445>`_)
* fix(performance_diag): disable perception (`#444 <https://github.com/tier4/driving_log_replayer/issues/444>`_)
* refactor: use a function in perception_eval (`#436 <https://github.com/tier4/driving_log_replayer/issues/436>`_)
* feat: cli show exit status (`#441 <https://github.com/tier4/driving_log_replayer/issues/441>`_)
* Contributors: Hayato Mizushima, Kotaro Uetake

1.15.3 (2024-05-09)
-------------------
* feat(annotationless_perception): record pointcloud and objects (`#440 <https://github.com/tier4/driving_log_replayer/issues/440>`_)
* feat: add object label list (`#432 <https://github.com/tier4/driving_log_replayer/issues/432>`_)
* feat: cli support base scenario (`#437 <https://github.com/tier4/driving_log_replayer/issues/437>`_)
* Contributors: Hayato Mizushima, Kosuke Takeuchi

1.15.2 (2024-05-02)
-------------------
* Merge branch 'main' into develop
* fix: filter diagnostics (`#434 <https://github.com/tier4/driving_log_replayer/issues/434>`_)
* feat: Change processing to match the diagnostics data structure (`#433 <https://github.com/tier4/driving_log_replayer/issues/433>`_)
* Contributors: Hayato Mizushima

1.15.1 (2024-05-02)
-------------------
* feat(obstacle_segmentation): diagnostics_agg to diagnostics (`#422 <https://github.com/tier4/driving_log_replayer/issues/422>`_)
* feat: ndt diagnostics agg to diagnostics (`#421 <https://github.com/tier4/driving_log_replayer/issues/421>`_)
* fix: localization default success value (`#420 <https://github.com/tier4/driving_log_replayer/issues/420>`_)
* fix: obstacle segmentation default success value is False (`#419 <https://github.com/tier4/driving_log_replayer/issues/419>`_)
* Contributors: Hayato Mizushima

1.15.0 (2024-04-17)
-------------------
* feat: `#416 <https://github.com/tier4/driving_log_replayer/issues/416>`_ diagnostics_agg to diagnostics (`#417 <https://github.com/tier4/driving_log_replayer/issues/417>`_)
* fix: default success is False (`#415 <https://github.com/tier4/driving_log_replayer/issues/415>`_)
* Contributors: Hayato Mizushima

1.14.10 (2024-04-15)
--------------------
* fix: set success True (`#412 <https://github.com/tier4/driving_log_replayer/issues/412>`_)
* Contributors: Hayato Mizushima

1.14.9 (2024-04-12)
-------------------
* fix: colcon test error (`#408 <https://github.com/tier4/driving_log_replayer/issues/408>`_)
* feat: do not count no gt no object (`#409 <https://github.com/tier4/driving_log_replayer/issues/409>`_)
* Contributors: Hayato Mizushima

1.14.8 (2024-04-09)
-------------------
* fix: annotationless_perception unit test (`#402 <https://github.com/tier4/driving_log_replayer/issues/402>`_)
* Contributors: Hayato Mizushima

1.14.7 (2024-04-05)
-------------------
* fix: annotationless_perception min metrics (`#400 <https://github.com/tier4/driving_log_replayer/issues/400>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: Kosuke Takeuchi

1.14.6 (2024-04-04)
-------------------
* feat: `#396 <https://github.com/tier4/driving_log_replayer/issues/396>`_ drop topic footprint 1or2 (`#397 <https://github.com/tier4/driving_log_replayer/issues/397>`_)
* Contributors: Hayato Mizushima

1.14.5 (2024-04-02)
-------------------
* feat: add support of label metrics (`#386 <https://github.com/tier4/driving_log_replayer/issues/386>`_)
* Contributors: Kotaro Uetake

1.14.4 (2024-04-02)
-------------------
* feat: change failure details message (`#393 <https://github.com/tier4/driving_log_replayer/issues/393>`_)
* feat: #391 update cli run option (`#392 <https://github.com/tier4/driving_log_replayer/issues/392>`_)
* feat: set Result False when run time error occurs (`#387 <https://github.com/tier4/driving_log_replayer/issues/387>`_)
* revert: `#319 <https://github.com/tier4/driving_log_replayer/issues/319>`_ bag controller (`#390 <https://github.com/tier4/driving_log_replayer/issues/390>`_)
* Contributors: Hayato Mizushima, Kosuke Takeuchi

1.14.3 (2024-03-30)
-------------------
* feat: cli update scenario condition
* Contributors: Hayato Mizushima

1.14.2 (2024-03-25)
-------------------
* feat(annotationless_perception): output details of fail items (`#379 <https://github.com/tier4/driving_log_replayer/issues/379>`_)
* Contributors: Kosuke Takeuchi

1.14.1 (2024-03-21)
-------------------
* feat: `#376 <https://github.com/tier4/driving_log_replayer/issues/376>`_ annotationless support perception class (`#377 <https://github.com/tier4/driving_log_replayer/issues/377>`_)
  Co-authored-by: Kosuke Takeuchi <kosuke.tnp@gmail.com>
* Contributors: Hayato Mizushima

1.14.0 (2024-03-07)
-------------------
* feat: `#370 <https://github.com/tier4/driving_log_replayer/issues/370>`_ annotation less perception evaluator (`#373 <https://github.com/tier4/driving_log_replayer/issues/373>`_)
* Contributors: Hayato Mizushima

1.13.4 (2024-02-28)
-------------------
* feat: filter only lanelets close to ego (`#366 <https://github.com/tier4/driving_log_replayer/issues/366>`_)
* chore: Delete confusing comments (`#371 <https://github.com/tier4/driving_log_replayer/issues/371>`_)
* Contributors: Hayato Mizushima

1.13.3 (2024-02-28)
-------------------
* fix: add handling of cases where non_detection is disabled (`#368 <https://github.com/tier4/driving_log_replayer/issues/368>`_)
* docs: update obstacle_segmentation document (`#367 <https://github.com/tier4/driving_log_replayer/issues/36y>`_)
* chore: unit test (`#364 <https://github.com/tier4/driving_log_replayer/issues/364>`_)
* Contributors: Hayato Mizushima

1.13.2 (2024-02-21)
-------------------
* feat: drop concatenated/pointcloud (`#362 <https://github.com/tier4/driving_log_replayer/issues/362>`_)
* chore: add unit test (`#361 <https://github.com/tier4/driving_log_replayer/issues/361>`_)
* Contributors: Hayato Mizushima

1.13.1 (2024-02-16)
-------------------
* feat: rye (`#359 <https://github.com/tier4/driving_log_replayer/issues/359>`_)
* Contributors: Hayato Mizushima

1.13.0 (2024-02-15)
-------------------
* feat: `#348 <https://github.com/tier4/driving_log_replayer/issues/348>`_ use lanelet2 extension python (`#356 <https://github.com/tier4/driving_log_replayer/issues/356>`_)
* Contributors: Hayato Mizushima

1.12.5 (2024-02-14)
-------------------
* chore: record tracking delay in perception sim (`#357 <https://github.com/tier4/driving_log_replayer/issues/357>`_)
* Contributors: Yoshi Ri

1.12.4 (2024-02-09)
-------------------
* feat(traffic_light): change recorded topics (`#353 <https://github.com/tier4/driving_log_replayer/issues/353>`_)
* Contributors: kminoda

1.12.3 (2024-02-08)
-------------------
* chore: update ci (`#351 <https://github.com/tier4/driving_log_replayer/issues/351>`_)
* Contributors: Hayato Mizushima

1.12.2 (2024-02-08)
-------------------
* feat: enable to interpolate gt when scenario is tracking (`#349 <https://github.com/tier4/driving_log_replayer/issues/349>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: Yoshi Ri

1.12.1 (2024-01-23)
-------------------
* chore: update rviz (`#346 <https://github.com/tier4/driving_log_replayer/issues/346>`_)
* Contributors: Hayato Mizushima

1.12.0 (2024-01-15)
-------------------
* feat: perception criteria upper limit (`#344 <https://github.com/tier4/driving_log_replayer/issues/344>`_)
* feat!: criteria per distance (`#339 <https://github.com/tier4/driving_log_replayer/issues/339>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: Hayato Mizushima, Kotaro Uetake

1.11.1 (2023-12-20)
-------------------
* feat: add maph criteria (`#337 <https://github.com/tier4/driving_log_replayer/issues/337>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: kminoda

1.11.0 (2023-12-19)
-------------------
* feat: cli allow arbitrary arguments (`#333 <https://github.com/tier4/driving_log_replayer/issues/333>`_)
* Contributors: Hayato Mizushima

1.10.6 (2023-12-15)
-------------------
* fix: `#331 <https://github.com/tier4/driving_log_replayer/issues/331>`_ check footprint length (`#332 <https://github.com/tier4/driving_log_replayer/issues/332>`_)
* Contributors: Hayato Mizushima

1.10.5 (2023-12-08)
-------------------
* chore: Stop PLAYER after standing for 1 second.
* refactor: cli
* Contributors: Hayato Mizushima

1.10.4 (2023-12-07)
-------------------
* fix: overwrite pose_source and twist_source (`#327 <https://github.com/tier4/driving_log_replayer/issues/327>`_)
* refactor: launch arg (`#326 <https://github.com/tier4/driving_log_replayer/issues/326>`_)
* Contributors: Hayato Mizushima

1.10.3 (2023-12-04)
-------------------
* feat: bag controller (`#319 <https://github.com/tier4/driving_log_replayer/issues/319>`_)
* feat: save the log displayed in the console as a file (`#320 <https://github.com/tier4/driving_log_replayer/issues/320>`_)
* fix: github actions deprecating command (`#321 <https://github.com/tier4/driving_log_replayer/issues/321>`_)
* Contributors: Hayato Mizushima

1.10.2 (2023-12-01)
-------------------
* fix: perception mode default (`#317 <https://github.com/tier4/driving_log_replayer/issues/317>`_)
* chore: test perception criteria custom level (`#316 <https://github.com/tier4/driving_log_replayer/issues/316>`_)
* Contributors: Hayato Mizushima

1.10.1 (2023-11-30)
-------------------
* fix: perception criteria validation bug (`#314 <https://github.com/tier4/driving_log_replayer/issues/314>`_)
* fix: fix ruff S602 rule (`#313 <https://github.com/tier4/driving_log_replayer/issues/313>`_)
* chore: type hint (`#312 <https://github.com/tier4/driving_log_replayer/issues/312>`_)
* Contributors: Hayato Mizushima

1.10.0 (2023-11-28)
-------------------
* feat: override record topics (`#301 <https://github.com/tier4/driving_log_replayer/issues/301>`_)
* feat: scenario class (`#306 <https://github.com/tier4/driving_log_replayer/issues/306>`_)
* Contributors: Hayato Mizushima

1.9.1 (2023-11-21)
------------------
* fix no data criteria (`#305 <https://github.com/tier4/driving_log_replayer/issues/305>`_)
  Co-authored-by: YoshiRi <YoshiRi@users.noreply.github.com>
* refactor: diag (`#303 <https://github.com/tier4/driving_log_replayer/issues/303>`_)
* Contributors: Hayato Mizushima, Yoshi Ri

1.9.0 (2023-11-14)
------------------
* feat: obstacle segmentation test (`#273 <https://github.com/tier4/driving_log_replayer/issues/273>`_)
* Contributors: Hayato Mizushima

1.8.4 (2023-11-08)
------------------
* feat: parameterize perception mode (`#299 <https://github.com/tier4/driving_log_replayer/issues/299>`_)
* Contributors: Hayato Mizushima

1.8.3 (2023-11-07)
------------------
* docs: update result format (`#297 <https://github.com/tier4/driving_log_replayer/issues/297>`_)
* Contributors: Hayato Mizushima

1.8.2 (2023-11-07)
------------------
* feat: perception 2d test (`#295 <https://github.com/tier4/driving_log_replayer/issues/295>`_)
* fix: cli create output directory (`#294 <https://github.com/tier4/driving_log_replayer/issues/294>`_)
* feat: perception test (`#292 <https://github.com/tier4/driving_log_replayer/issues/292>`_)
* Contributors: Hayato Mizushima

1.8.1 (2023-11-02)
------------------
* feat: traffic light test (`#255 <https://github.com/tier4/driving_log_replayer/issues/255>`_)
* refactor: common module (`#288 <https://github.com/tier4/driving_log_replayer/issues/288>`_)
* chore: delete meaningless joinpath (`#287 <https://github.com/tier4/driving_log_replayer/issues/287>`_)
* refactor: use pathlib (`#286 <https://github.com/tier4/driving_log_replayer/issues/286>`_)
* Contributors: Hayato Mizushima

1.8.0 (2023-10-19)
------------------
* perf: fixed to use `/localization/pose_estimator/initial_to_result_relative_pose` (`#282 <https://github.com/tier4/driving_log_replayer/issues/282>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* docs: update (`#283 <https://github.com/tier4/driving_log_replayer/issues/283>`_)
* Contributors: SakodaShintaro

1.7.0 (2023-10-16)
------------------
* feat(perception): allow to specify perception mode in scenario (`#279 <https://github.com/tier4/driving_log_replayer/issues/279>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* fix: TCH002 (`#278 <https://github.com/tier4/driving_log_replayer/issues/278>`_)
* Contributors: Hayato Mizushima, Kotaro Uetake

1.6.7 (2023-10-12)
------------------
* fix(perception): remove `typing_extensions` (`#277 <https://github.com/tier4/driving_log_replayer/issues/277>`_)
* Contributors: Kotaro Uetake

1.6.6 (2023-10-06)
------------------
* feat(perception): update perception criteria (`#272 <https://github.com/tier4/driving_log_replayer/issues/272>`_)
  Co-authored-by: ktro2828 <ktro2828@users.noreply.github.com>
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* fix: dependency (`#274 <https://github.com/tier4/driving_log_replayer/issues/274>`_)
* feat: eval_conversions add test (`#271 <https://github.com/tier4/driving_log_replayer/issues/271>`_)
* feat: diag test (`#269 <https://github.com/tier4/driving_log_replayer/issues/269>`_)
* Contributors: Hayato Mizushima, Kotaro Uetake

1.6.5 (2023-09-29)
------------------
* feat: poetry add group docs (`#265 <https://github.com/tier4/driving_log_replayer/issues/265>`_)
* build: add requirements and install operation to overwrite python libraries (`#266 <https://github.com/tier4/driving_log_replayer/issues/266>`_)
* Contributors: Kotaro Uetake

1.6.4 (2023-09-28)
------------------
* fix: mkdocs github actions library install
* Contributors: Hayato Mizushima

1.6.3 (2023-09-28)
------------------
* fix(yabloc): fix rosbag url (`#261 <https://github.com/tier4/driving_log_replayer/issues/261>`_)
* Contributors: kminoda

1.6.2 (2023-09-27)
------------------
* feat: add ar_tag_based_localizer evaluation (`#258 <https://github.com/tier4/driving_log_replayer/issues/258>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* feat: eagleye test (`#253 <https://github.com/tier4/driving_log_replayer/issues/253>`_)
* feat: yabloc test (`#252 <https://github.com/tier4/driving_log_replayer/issues/252>`_)
* chore: update variable name (`#257 <https://github.com/tier4/driving_log_replayer/issues/257>`_)
* feat: add frame success (`#256 <https://github.com/tier4/driving_log_replayer/issues/256>`_)
* chore: evaluation item (`#254 <https://github.com/tier4/driving_log_replayer/issues/254>`_)
* feat: update localization availability (`#251 <https://github.com/tier4/driving_log_replayer/issues/251>`_)
* chore: change topic result success initial value (`#250 <https://github.com/tier4/driving_log_replayer/issues/250>`_)
* feat: topic result (`#249 <https://github.com/tier4/driving_log_replayer/issues/249>`_)
* feat: localization test (`#248 <https://github.com/tier4/driving_log_replayer/issues/248>`_)
* feat: result test (`#246 <https://github.com/tier4/driving_log_replayer/issues/246>`_)
* Contributors: Hayato Mizushima, SakodaShintaro

1.6.1 (2023-09-12)
------------------
* fix: restore default value (`#244 <https://github.com/tier4/driving_log_replayer/issues/244>`_)
* Contributors: Hayato Mizushima

1.6.0 (2023-09-11)
------------------
* feat!: drop galactic support (`#242 <https://github.com/tier4/driving_log_replayer/issues/242>`_)
* refactor: apply ruff rules (`#241 <https://github.com/tier4/driving_log_replayer/issues/241>`_)
* refactor: apply ruff rules (`#240 <https://github.com/tier4/driving_log_replayer/issues/240>`_)
* refactor: comma (`#239 <https://github.com/tier4/driving_log_replayer/issues/239>`_)
* refactor: type hint (`#238 <https://github.com/tier4/driving_log_replayer/issues/238>`_)
* refactor: add type hint
* refactor: add type hint to main method
* fix: annotate void function
* refactor: apply ruff rules (`#237 <https://github.com/tier4/driving_log_replayer/issues/237>`_)
* fix: ERA
* fix: PLR0911
* refactor: evaluator abstract base class (`#236 <https://github.com/tier4/driving_log_replayer/issues/236>`_)
* refactor: obstacle segmentation abc (`#234 <https://github.com/tier4/driving_log_replayer/issues/234>`_)
* refactor: lookup transform (`#233 <https://github.com/tier4/driving_log_replayer/issues/233>`_)
* refactor: traffic light abc (`#232 <https://github.com/tier4/driving_log_replayer/issues/232>`_)
* refactor: 2d abc (`#231 <https://github.com/tier4/driving_log_replayer/issues/231>`_)
* refactor: perception abc (`#230 <https://github.com/tier4/driving_log_replayer/issues/230>`_)
* refactor: diag abc (`#229 <https://github.com/tier4/driving_log_replayer/issues/229>`_)
* refactor: localization abstract base class (`#228 <https://github.com/tier4/driving_log_replayer/issues/228>`_)
* Contributors: Hayato Mizushima

1.5.4 (2023-09-01)
------------------
* chore: update mkdocs i18n setting
* docs: fix eagleye downlaod link
* Contributors: Hayato Mizushima, kminoda

1.5.3 (2023-08-31)
------------------
* chore: update pyproject.toml
* docs: add eagleye tutorial
* Contributors: Hayato Mizushima, kminoda

1.5.2 (2023-08-21)
------------------
* fix: handle 2d evaluation task error (`#218 <https://github.com/tier4/driving_log_replayer/issues/218>`_)
* refactor: apply ruff specific RUF rules (`#217 <https://github.com/tier4/driving_log_replayer/issues/217>`_)
* refactor: apply simplify SIM rules (`#216 <https://github.com/tier4/driving_log_replayer/issues/216>`_)
* refactor: apply pyupgrade (`#215 <https://github.com/tier4/driving_log_replayer/issues/215>`_)
* refactor: apply type checking TCH rules (`#214 <https://github.com/tier4/driving_log_replayer/issues/214>`_)
* refactor: apply private-member-access slf rules
* refactor: apply return ret rules (`#213 <https://github.com/tier4/driving_log_replayer/issues/213>`_)
* refactor: apply errmsg em rules (`#211 <https://github.com/tier4/driving_log_replayer/issues/211>`_)
* Contributors: Hayato Mizushima

1.5.1 (2023-08-17)
------------------
* feat: use ruff linter (`#208 <https://github.com/tier4/driving_log_replayer/issues/208>`_)
* fix: store fp result in result.jsonl (`#206 <https://github.com/tier4/driving_log_replayer/issues/206>`_)
* Contributors: Hayato Mizushima

1.5.0 (2023-08-07)
------------------
* feat: update sample scenario and set None if dict key is not found (`#204 <https://github.com/tier4/driving_log_replayer/issues/204>`_)
* feat: add eagleye evaluation (`#203 <https://github.com/tier4/driving_log_replayer/issues/203>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* feat: support multiple object shapes (`#198 <https://github.com/tier4/driving_log_replayer/issues/198>`_)
  Co-authored-by: ktro2828 <kotaro.uetake@tier4.jp>
  Co-authored-by: ktro2828 <ktro2828@users.noreply.github.com>
  Co-authored-by: Kotaro Uetake <60615504+ktro2828@users.noreply.github.com>
* feat: `#199 <https://github.com/tier4/driving_log_replayer/issues/199>`_ perception fp validation (`#200 <https://github.com/tier4/driving_log_replayer/issues/200>`_)
* Contributors: Hayato Mizushima, kminoda

1.4.1 (2023-08-01)
------------------
* feat: add yabloc scenario (`#201 <https://github.com/tier4/driving_log_replayer/issues/201>`_)
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: kminoda

1.4.0 (2023-07-06)
------------------
* feat: map height fitter for diag (`#179 <https://github.com/tier4/driving_log_replayer/issues/179>`_)
* feat: `#175 <https://github.com/tier4/driving_log_replayer/issues/175>`_ map height fitter (`#176 <https://github.com/tier4/driving_log_replayer/issues/176>`_)
  closes: `#175 <https://github.com/tier4/driving_log_replayer/issues/175>`_
* Contributors: Hayato Mizushima

1.3.17 (2023-07-06)
-------------------
* feat: `#192 <https://github.com/tier4/driving_log_replayer/issues/192>`_ delete converged condition to start evaluation (`#193 <https://github.com/tier4/driving_log_replayer/issues/193>`_)
* Contributors: Hayato Mizushima

1.3.16 (2023-07-05)
-------------------
* fix(localization): update NDT availability monitoring topic (`#187 <https://github.com/tier4/driving_log_replayer/issues/187>`_)
  Co-authored-by: kminoda <kminoda@users.noreply.github.com>
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* feat: localization likelihood average std_dev (`#184 <https://github.com/tier4/driving_log_replayer/issues/184>`_)
  Co-authored-by: kminoda <44218668+kminoda@users.noreply.github.com>
* fix: colcon build error (`#185 <https://github.com/tier4/driving_log_replayer/issues/185>`_)
* Contributors: Hayato Mizushima, kminoda

1.3.15 (2023-07-04)
-------------------
* ci: add tier4 cspell-dicts
* Contributors: Hayato Mizushima

1.3.14 (2023-07-03)
-------------------
* feat(localization): add component_state_monitor in localization scenario (`#178 <https://github.com/tier4/driving_log_replayer/issues/178>`_)
  Co-authored-by: kminoda <kminoda@users.noreply.github.com>
  Co-authored-by: Hayato Mizushima <hayato-m126@users.noreply.github.com>
* Contributors: kminoda

1.3.13 (2023-06-30)
-------------------
* fix: localization scenario
* Contributors: Hayato Mizushima

1.3.12 (2023-06-23)
-------------------
* docs: t4_dataset conversion tool
* Contributors: Hayato Mizushima

1.3.11 (2023-06-09)
-------------------
* fix: catch transform exception (`#169 <https://github.com/tier4/driving_log_replayer/issues/169>`_)
  closes: `#168 <https://github.com/tier4/driving_log_replayer/issues/168>`_
* Contributors: Hayato Mizushima

1.3.10 (2023-05-31)
-------------------
* fix: link
* Contributors: Makoto Tokunaga

1.3.9 (2023-05-29)
------------------
* feat: apply ShutdownOnce (`#163 <https://github.com/tier4/driving_log_replayer/issues/163>`_)
  closes: `#162 <https://github.com/tier4/driving_log_replayer/issues/162>`_
* Contributors: Hayato Mizushima

1.3.8 (2023-05-29)
------------------
* docs: update document
* Contributors: Hayato Mizushima

1.3.7 (2023-05-19)
------------------
* fix: `#156 <https://github.com/tier4/driving_log_replayer/issues/156>`_ initialpose service call (`#157 <https://github.com/tier4/driving_log_replayer/issues/157>`_)
  closes: `#156 <https://github.com/tier4/driving_log_replayer/issues/156>`_
* fix: Handling incompatible scenario (`#155 <https://github.com/tier4/driving_log_replayer/issues/155>`_)
* fix: typo
* fix: Handling incompatible scenario
* feat: check if input polygon clockwise (`#153 <https://github.com/tier4/driving_log_replayer/issues/153>`_)
  closes `#143 <https://github.com/tier4/driving_log_replayer/issues/143>`_
* feat: `#147 <https://github.com/tier4/driving_log_replayer/issues/147>`_ perception 2d support multi camera (`#148 <https://github.com/tier4/driving_log_replayer/issues/148>`_)
  Co-authored-by: Kotaro Uetake <60615504+ktro2828@users.noreply.github.com>
  closes: `#147 <https://github.com/tier4/driving_log_replayer/issues/147>`_
* feat: `#145 <https://github.com/tier4/driving_log_replayer/issues/145>`_ perception support ignore attributes (`#146 <https://github.com/tier4/driving_log_replayer/issues/146>`_)
  Co-authored-by: Kotaro Uetake <60615504+ktro2828@users.noreply.github.com>
  closes: `#145 <https://github.com/tier4/driving_log_replayer/issues/145>`_
* Contributors: Hayato Mizushima

1.3.6 (2023-04-25)
------------------
* feat: use on_exit delete event handler
* Contributors: Hayato Mizushima

1.3.5 (2023-04-20)
------------------
* feat: tracking2d evaluation (`#142 <https://github.com/tier4/driving_log_replayer/issues/142>`_)
  closes: `#141 <https://github.com/tier4/driving_log_replayer/issues/141>`_
* Revert "feat: add shutdown"
  This reverts commit e2928caf26950efccace6194dc2be48823643e30.
* Revert "feat: check if input polygon is clockwise"
  This reverts commit ca994e709d811816a547ed1185b2b8806fc91611.
* feat: add shutdown
* feat: check if input polygon is clockwise
* Contributors: Hayato Mizushima

1.3.4 (2023-04-17)
------------------
* feat: update linter and formatter settings
* docs: update sample scenario
* Contributors: Hayato Mizushima

1.3.3 (2023-04-03)
------------------
* feat(diag): delete fit map height service call
* Contributors: Hayato Mizushima

1.3.2 (2023-03-30)
------------------
* chore: fix result.jsonl msg format
* Contributors: Hayato Mizushima

1.3.1 (2023-03-28)
------------------
* fix: disable perception in localization launch (`#132 <https://github.com/tier4/driving_log_replayer/issues/132>`_)
  closes: `#131 <https://github.com/tier4/driving_log_replayer/issues/131>`_
* Contributors: Hayato Mizushima

1.3.0 (2023-03-24)
------------------
* feat: delete fit_map_height service call (`#129 <https://github.com/tier4/driving_log_replayer/issues/129>`_)
  closes: `#128 <https://github.com/tier4/driving_log_replayer/issues/128>`_
* Contributors: Hayato Mizushima

1.2.0 (2023-03-23)
------------------
* feat: `#104 <https://github.com/tier4/driving_log_replayer/issues/104>`_ 2d perception (`#122 <https://github.com/tier4/driving_log_replayer/issues/122>`_)
* Contributors: Hayato Mizushima

1.1.22 (2023-03-17)
-------------------
* chore: drop camera image (`#123 <https://github.com/tier4/driving_log_replayer/issues/123>`_)
* Contributors: Hayato Mizushima

1.1.21 (2023-03-09)
-------------------
* docs: update input bag topic list
* Contributors: Hayato Mizushima

1.1.20 (2023-03-06)
-------------------
* fix: lint
* fix: lint and comment out debug code
* chore: comment out analyzer
* chore: add debug code
* chore: add debug code to count traffic singal cb
* feat: update condition
* fix: convert dict
* feat: add 2d analyzer
* feat: update 3d analyzer
* fix: rename
* feat: update traffic light node
* feat: update traffic light node
* feat: update
* feat: output metrics score
* fix: TP FP FN count
* fix: work
* fix: data access
* feat: set camera no from camera type
* feat: update 2d detection
* feat: set perception_mode
* fix: lint
* feat: add traffice light evaluator
* fix: rviz file
* feat: update node
* feat: update scenario
* fix: CMakeList
* WIP
* feat: add file
* Contributors: Hayato Mizushima

1.1.19 (2023-02-24)
-------------------
* fix: count tp fp fn (`#116 <https://github.com/tier4/driving_log_replayer/issues/116>`_)
* Contributors: Hayato Mizushima

1.1.18 (2023-02-17)
-------------------
* feat: update for perception_eval PR `#12 <https://github.com/tier4/driving_log_replayer/issues/12>`_ (`#113 <https://github.com/tier4/driving_log_replayer/issues/113>`_)
* fix: add cli dependency (`#114 <https://github.com/tier4/driving_log_replayer/issues/114>`_)
* Contributors: Hayato Mizushima

1.1.17 (2023-02-14)
-------------------
* feat: update rviz (`#111 <https://github.com/tier4/driving_log_replayer/issues/111>`_)
* Contributors: Hayato Mizushima

1.1.16 (2023-02-08)
-------------------
* fix: `#108 <https://github.com/tier4/driving_log_replayer/issues/108>`_ perception json value (`#109 <https://github.com/tier4/driving_log_replayer/issues/109>`_)
  closes: `#108 <https://github.com/tier4/driving_log_replayer/issues/108>`_
* Contributors: Hayato Mizushima

1.1.15 (2023-02-01)
-------------------
* docs: fix lint
* Contributors: Hayato Mizushima

1.1.14 (2023-01-31)
-------------------
* docs: update mkdocs setting
* Contributors: Hayato Mizushima

1.1.13 (2023-01-31)
-------------------
* feat: `#93 <https://github.com/tier4/driving_log_replayer/issues/93>`_ update obstacle segmentation analyzer (`#94 <https://github.com/tier4/driving_log_replayer/issues/94>`_)
  closes: `#93 <https://github.com/tier4/driving_log_replayer/issues/93>`_
* Contributors: Hayato Mizushima

1.1.12 (2023-01-30)
-------------------
* feat: `#96 <https://github.com/tier4/driving_log_replayer/issues/96>`_ topic stop reasons (`#99 <https://github.com/tier4/driving_log_replayer/issues/99>`_)
  closes: `#96 <https://github.com/tier4/driving_log_replayer/issues/96>`_
* feat: `#97 <https://github.com/tier4/driving_log_replayer/issues/97>`_ update perception eval (`#98 <https://github.com/tier4/driving_log_replayer/issues/98>`_)
  closes: `#97 <https://github.com/tier4/driving_log_replayer/issues/97>`_
* refactor: `#88 <https://github.com/tier4/driving_log_replayer/issues/88>`_ analyzer (`#89 <https://github.com/tier4/driving_log_replayer/issues/89>`_)
  closes: `#88 <https://github.com/tier4/driving_log_replayer/issues/88>`_
* Contributors: Hayato Mizushima

1.1.11 (2023-01-17)
-------------------
* fix: cli kill zombie process
* Contributors: Hayato Mizushima

1.1.10 (2023-01-12)
-------------------
* fix: catch TransformException (`#85 <https://github.com/tier4/driving_log_replayer/issues/85>`_)
* fix: add exec depend (`#83 <https://github.com/tier4/driving_log_replayer/issues/83>`_)
* chore: license (`#82 <https://github.com/tier4/driving_log_replayer/issues/82>`_)
* Contributors: Hayato Mizushima

1.1.9 (2022-12-25)
------------------
* fix: no module named plotly (`#78 <https://github.com/tier4/driving_log_replayer/issues/78>`_)
* Contributors: Hayato Mizushima

1.1.8 (2022-12-22)
------------------
* fix(performance_diag): infinite wait at initialization
* Feat/`#57 <https://github.com/tier4/driving_log_replayer/issues/57>`_ obstacle segmentation visualization (`#73 <https://github.com/tier4/driving_log_replayer/issues/73>`_)
* fix: change bounding box color (`#72 <https://github.com/tier4/driving_log_replayer/issues/72>`_)
* Contributors: Hayato Mizushima

1.1.7 (2022-12-20)
------------------
* feat(performance_diag): use map fit
* feat(localization): use map fit
* fix: delete uninitialized publisher (`#68 <https://github.com/tier4/driving_log_replayer/issues/68>`_)
* feat: `#57 <https://github.com/tier4/driving_log_replayer/issues/57>`_ obstacle segmentation visualization (`#67 <https://github.com/tier4/driving_log_replayer/issues/67>`_)
* Contributors: Hayato Mizushima

1.1.6 (2022-12-19)
------------------
* fix: lint
* feat: apply initial pose service for performance diag
* fix: service callback
* feat(WIP): time cb works but response is not ready
* feat(WIP): use ad-api
* Contributors: Hayato Mizushima

1.1.5 (2022-12-14)
------------------
* fix: marker color
* Contributors: Hayato Mizushima

1.1.4 (2022-12-13)
------------------
* chore: git mv
* feat: delete perception_starter
* feat: delete onnx file convert wait
* Contributors: Hayato Mizushima

1.1.3 (2022-12-13)
------------------
* feat: `#51 <https://github.com/tier4/driving_log_replayer/issues/51>`_ set evaluation period for each bbox (`#54 <https://github.com/tier4/driving_log_replayer/issues/54>`_)
  closes: `#51 <https://github.com/tier4/driving_log_replayer/issues/51>`_
* feat: `#52 <https://github.com/tier4/driving_log_replayer/issues/52>`_-output-timestamp-of-bbox-and-pcd (`#53 <https://github.com/tier4/driving_log_replayer/issues/53>`_)
  closes: `#52 <https://github.com/tier4/driving_log_replayer/issues/52>`_
* Contributors: Hayato Mizushima

1.1.2 (2022-12-07)
------------------
* feat(cli): kill zombie process
* fix: lint check (`#49 <https://github.com/tier4/driving_log_replayer/issues/49>`_)
* Contributors: Hayato Mizushima

1.1.1 (2022-12-01)
------------------
* feat: analyzer (`#44 <https://github.com/tier4/driving_log_replayer/issues/44>`_)
* fix: pre-commit-check (`#43 <https://github.com/tier4/driving_log_replayer/issues/43>`_)
* add driving_log_replayer_analyzer (`#42 <https://github.com/tier4/driving_log_replayer/issues/42>`_)
* Contributors: Hayato Mizushima, Keisuke Shima

1.1.0 (2022-11-29)
------------------
* feat(obstacle_segmentation): `#39 <https://github.com/tier4/driving_log_replayer/issues/39>`_ update diagnostic status name (`#40 <https://github.com/tier4/driving_log_replayer/issues/40>`_)
  closes: `#39 <https://github.com/tier4/driving_log_replayer/issues/39>`_
* Contributors: Hayato Mizushima

1.0.12 (2022-11-11)
-------------------
* fix: obstacle segmentation frame result (`#37 <https://github.com/tier4/driving_log_replayer/issues/37>`_)
* Contributors: Hayato Mizushima

1.0.11 (2022-11-11)
-------------------
* feat: `#33 <https://github.com/tier4/driving_log_replayer/issues/33>`_ test mode for obstacle segmentation (`#35 <https://github.com/tier4/driving_log_replayer/issues/35>`_)
  closes: `#33 <https://github.com/tier4/driving_log_replayer/issues/33>`_
* Contributors: Hayato Mizushima

1.0.10 (2022-11-07)
-------------------
* docs: update Japanese Documentation
* Contributors: Hayato Mizushima

1.0.9 (2022-11-04)
------------------
* fix: MkDocs Dependency
* Contributors: Hayato Mizushima

1.0.8 (2022-11-04)
------------------
* docs: English document
* Contributors: Hayato Mizushima

1.0.7 (2022-10-30)
------------------
* fix: frame pass fail logic (`#25 <https://github.com/tier4/driving_log_replayer/issues/25>`_)
  closes: `#24 <https://github.com/tier4/driving_log_replayer/issues/24>`_
* Contributors: Hayato Mizushima

1.0.6 (2022-10-27)
------------------
* fix: cast number from yaml file (`#22 <https://github.com/tier4/driving_log_replayer/issues/22>`_)
  closes: `#21 <https://github.com/tier4/driving_log_replayer/issues/21>`_
* Contributors: Hayato Mizushima

1.0.5 (2022-10-19)
------------------
* Fix/`#16 <https://github.com/tier4/driving_log_replayer/issues/16>`_ database result node failure 1 (`#18 <https://github.com/tier4/driving_log_replayer/issues/18>`_)
  * chore: git mv
  * fix: change database result generation command
* Feat/`#16 <https://github.com/tier4/driving_log_replayer/issues/16>`_ perception database evaluation result (`#17 <https://github.com/tier4/driving_log_replayer/issues/17>`_)
  * feat: save database result as file
  * fix: add command
  * fix: parameter
  * fix: arg name
  * fix: typo
  * fix: get pkl file and add debug program
  * fix: shutdown
  * fix: lint
  * fix: lint
* Contributors: Hayato Mizushima

1.0.4 (2022-10-14)
------------------
* docs: use MkDocs
* Contributors: Hayato Mizushima

1.0.3 (2022-10-13)
------------------
* feat: delete use pointcloud container false (`#12 <https://github.com/tier4/driving_log_replayer/issues/12>`_)
  closes: `#11 <https://github.com/tier4/driving_log_replayer/issues/11>`_
* Contributors: Hayato Mizushima

1.0.2 (2022-10-12)
------------------
* docs: update sample
* Contributors: Hayato Mizushima

1.0.1 (2022-10-11)
------------------
* Feat/obstacle segmentation remap topic in t4 dataset bag (`#4 <https://github.com/tier4/driving_log_replayer/issues/4>`_)
  * feat(obstacle_segmentation): remap concatenated_pointcloud
  * feat(obstacle_segmentation): remap tf_static
  * feat: use tf_static in bag
* Revert "chore: remap tf in bag (`#3 <https://github.com/tier4/driving_log_replayer/issues/3>`_)"
  This reverts commit e6dac86f53fa239f53df069f7da9b3bc66c31f07.
* chore: remap tf in bag (`#3 <https://github.com/tier4/driving_log_replayer/issues/3>`_)
* Chore/perception UUID (`#2 <https://github.com/tier4/driving_log_replayer/issues/2>`_)
  * feat(perception): shorten bounding box uuid
  * chore: change log
* Contributors: Hayato Mizushima

1.0.0 (2022-09-28)
------------------
* oss
* Contributors: Hayato Mizushima
