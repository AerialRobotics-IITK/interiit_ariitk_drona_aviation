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
    mocap = sorted(i["topic"] for i in items if i["group"] == "mocap")
    assert mocap == ["/real/mocap/drone1/pose", "/real/mocap/drone1/velocity", "/real/mocap/drone3/pose", "/real/mocap/drone3/velocity"]
    assert not any(i["optional"] and i["group"] == "mocap" for i in items)       # the other bodies (camera, drone2, ...) are not shown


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
    assert "1 to 4" in g.problems("real", ["mocap"], [1, 2, 3, 4, 5], ["drone1"])        # at most 4 drones
    assert "1 to 4" in g.problems("real", ["mocap"], [1, 1], ["drone1"])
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
    bodies = ["camera", "drone1", "drone2", "aruco_marker1"]
    items = g.all_items(env, pipe, [2], bodies, True)
    mocap = sorted(i["topic"] for i in items if i["group"] == "mocap")
    # the camera and the listed drone only: not drone1 (not listed), not aruco_marker1
    assert mocap == ["/real/mocap/camera/pose", "/real/mocap/camera/velocity", "/real/mocap/drone2/pose", "/real/mocap/drone2/velocity"]
    assert [grp for grp, _ in g.groups(items)] == ["mocap", "camera", "drones", "raw", "ekf", "odom"]
    assert "/raw_aruco_detection/drone2/odom" not in [i["topic"] for i in g.gate_items("camera", env, pipe, [2], bodies, True)]   # the camera step does not wait for a marker
    assert g.problems(env, pipe, [2], ["camera", "drone1"], True) != ""                   # drone2 is not in body_names


def test_camera_test_sets():
    items = g.all_items("real", ["camera"], [], [], False, True)
    assert [grp for grp, _ in g.groups(items)] == ["camera", "detection"]
    assert [i["topic"] for i in items if i["group"] == "detection"] == ["/real/camera/markers", "/real/camera/debug_image"]
