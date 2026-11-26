import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "scripts"))
import start_gates as g  # noqa: E402

WS = os.path.join(os.path.dirname(__file__), "..", "..", "..")


def test_real_mocap_chain():
    env, pipe, ctrl = g.pipeline_of(g.load_profile(WS, "real-mocap"))
    assert (env, pipe, ctrl) == ("real", ["mocap", "drones"], True)
    items = g.all_items(env, pipe, [1, 3], ["camera", "drone1", "drone3", "aruco_marker1"])
    topics = [i["topic"] for i in items]
    assert "/real/mocap/drone3/pose" in topics and "/drone3/magisros/state" in topics and "/drone1/odom" in topics
    opt = [i["topic"] for i in items if i["optional"]]
    assert "/real/mocap/camera/pose" in opt and "/real/mocap/drone1/pose" not in opt


def test_camera_profiles_use_ekf():
    for name, cam in (("real-camera", "/real/camera/markers"), ("gazebo-camera", "/gazebo/camera/markers")):
        env, pipe, ctrl = g.pipeline_of(g.load_profile(WS, name))
        assert pipe == ["camera", "drones", "ekf_fusion"] and ctrl
        topics = [i["topic"] for i in g.all_items(env, pipe, [1], [])]
        assert cam in topics and "/ekf2/drone1/odom" in topics
        assert topics.count("/drone1/odom") == 1 and "/drone1/odom" in [i["topic"] for i in g.gate_items("ekf_fusion", env, pipe, [1], [])]


def test_missing_body_is_found_before_start():
    assert "drone3" in g.problems("real", ["mocap"], [1, 3], ["drone1"])
    assert "camera" in g.problems("real", ["mocap"], [1], ["drone1"], vision=True)
    assert g.problems("real", ["mocap"], [1], ["drone1"]) == ""


def test_evaluate_freshness_and_connected():
    items = g.gate_items("drones", "real", ["drones"], [1], [])
    ob = {it["topic"]: {"last": 100.0, "connected": True} for it in items}
    assert g.evaluate(items, ob, 100.5)[0]
    assert not g.evaluate(items, ob, 105.0)[0]                              # stale
    ob["/drone1/magisros/state"]["connected"] = False
    assert [i["topic"] for i in g.evaluate(items, ob, 100.5)[1]] == ["/drone1/magisros/state"]  # not connected


def test_vision_test_panes_and_sets():
    prof = g.load_profile(WS, "real-vision-test")
    env, pipe, ctrl = g.pipeline_of(prof)
    assert g.is_vision(prof) and pipe == ["mocap", "camera", "drones", "ekf_fusion"] and not ctrl
    items = g.all_items(env, pipe, [1], ["camera", "drone1", "aruco_marker1"], True)
    by = dict((i["topic"], i) for i in items)
    assert not by["/real/mocap/camera/pose"]["optional"] and not by["/real/mocap/aruco_marker1/pose"]["optional"]
    assert by["/real/mocap/drone1/pose"]["optional"]                    # nobody flies the drone: the body is only shown
    assert [grp for grp, _ in g.groups(items)] == ["mocap", "camera", "raw", "drones", "ekf", "odom"]
