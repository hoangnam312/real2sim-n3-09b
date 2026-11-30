import threading

import pytest


def test_wall_deadline_stops_running_scenario_and_reports_timeout():
    from real2sim_carla.target_runtime import run_with_deadline

    stopped = threading.Event()
    with pytest.raises(TimeoutError):
        run_with_deadline(lambda: stopped.wait(1), stopped.set, seconds=0.02)
    assert stopped.is_set()


def test_fast_run_finishes_without_stop_request():
    from real2sim_carla.target_runtime import run_with_deadline

    stopped = threading.Event()
    assert run_with_deadline(lambda: 7, stopped.set, seconds=1) == 7
    assert not stopped.is_set()


def test_cleanup_continues_after_system_exit_and_callback_failure():
    from real2sim_carla.target_runtime import cleanup_operations

    attempted = []
    def callback():
        attempted.append("callback")
        raise RuntimeError("disconnected")
    def destroy():
        attempted.append("destroy")
        raise SystemExit(-1)
    def restore():
        attempted.append("restore")
    errors = cleanup_operations([("callback", callback), ("destroy", destroy), ("restore", restore)])
    assert attempted == ["callback", "destroy", "restore"]
    assert len(errors) == 2
