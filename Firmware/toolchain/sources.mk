# Shared by native tests and the ARM build. No test/fake sources in firmware.
HUIYA_SOURCES := Core/Src/route_opt.c Core/Src/route_retime.c Core/Src/route_smooth.c Core/Src/route_width.c Core/Src/route_straight.c Core/Src/route_load.c Core/Src/route_follow.c Core/Src/route_path.c Core/Src/second_run.c Core/Src/route_memory.c Core/Src/route_match.c Core/Src/route_plan.c Core/Src/second_plan.c Core/Src/fault.c Core/Src/fault_map.c \
 Core/Src/crc32.c \
 Core/Src/doctor.c Core/Src/watchdog.c \
 Core/Src/param_registry.c \
 Core/Src/param_journal.c \
 Core/Src/uart_transport.c \
 Core/Src/uart_frame.c \
 Core/Src/uart_session.c \
 Core/Src/uart_service.c \
 Core/Src/trace.c \
 Core/Src/trace_codes.c \
 Core/Src/trace_signal.c \
 Core/Src/diag_record.c \
 Core/Src/route_store.c \
 Core/Src/route_store_flash.c \
 Core/Src/route_store_owner.c \
 Core/Src/record_flash.c \
 Core/Src/planner_job.c \
 Core/Src/idle_work.c \
 Core/Src/planner_task.c \
 Core/Src/plan_bench.c \
 Core/Src/trace_board.c \
 Core/Src/marker_object.c \
 Core/Src/speed_estimate.c \
 Core/Src/accel_forward.c \
 Core/Src/slip_limit.c \
 Core/Src/speed_source.c \
 Core/Src/line_phase.c \
 Core/Src/route_exclusion.c \
 Core/Src/route_exclusion_capture.c \
 Core/Src/line_marker.c \
 Core/Src/lsm6dsv16x_protocol.c \
 Core/Src/imu_latest.c \
 Core/Src/gyro_cal.c \
 Core/Src/lsm6dsv16x.c \
 Core/Src/foc.c \
 Core/Src/foc_run.c \
 Core/Src/run_policy.c \
 Core/Src/run_stop.c \
 Core/Src/motor_heat.c \
 Core/Src/foc_trig.c \
 Core/Src/motor_sample.c \
 Core/Src/chassis.c \
 Core/Src/yaw_reference.c \
 Core/Src/velocity.c \
 Core/Src/speed_profile.c \
 Core/Src/line_process.c \
 Core/Src/line_follow.c \
 Core/Src/line_track.c \
 Core/Src/line_steer.c \
 Core/Src/line_config.c \
 Core/Src/marker.c \
 Core/Src/run_gate.c \
 Core/Src/line_cross.c \
 Core/Src/odometry.c \
 Core/Src/route_record.c \
 Core/Src/route_guard.c \
 Core/Src/route_start.c \
 Core/Src/run_markers.c \
 Core/Src/run_record.c \
 Core/Src/run_record_state.c \
 Core/Src/run_step.c \
 Core/Src/run_pose_log.c \
 Core/Src/device.c \
 Core/Src/sensor.c \
 Core/Src/optics_demand.c \
 Core/Src/panel_attitude.c \
 Core/Src/panel_view.c \
 Core/Src/operation.c \
 Core/Src/line_cal.c \
 Core/Src/ui.c \
 Core/Src/sound.c \
 Core/Src/sound_bank.c \
 Core/Src/sound_player.c \
 Core/Src/load_meter.c Core/Src/load_probe.c Core/Src/timing_probe.c

HUIYA_SOURCES += Core/Src/tuning.c Core/Src/param_envelope.c Core/Src/uart_raw_storage.c
# Portable tuning-mode sources: host-tested here, linked into firmware only by
# TUNING=1 (toolchain/project.mk). Not part of HUIYA_SOURCES.
HUIYA_TUNING_SOURCES := Core/Src/tune_log.c Core/Src/tune_move.c
