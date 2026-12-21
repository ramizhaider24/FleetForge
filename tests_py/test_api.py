import pytest
from fastapi.testclient import TestClient

from fleetforge_api.app import app
from fleetforge_api.scenarios import list_scenarios, load_scenario


@pytest.fixture(scope="module")
def client():
    with TestClient(app) as c:
        yield c


def test_scenario_library_has_required_scenarios():
    names = {s["name"] for s in list_scenarios()}
    for n in ["single_robot", "intersection_conflicts", "narrow_aisle_congestion", "opposing_corridor", "dynamic_obstacles", "high_order_volume",
              "battery_depletion", "charging_surge", "robot_failure_mid_task", "localization_noise", "warehouse_bottleneck", "fleet_stress_100"]:
        assert n in names
    assert any(s["limitation"] for s in list_scenarios())


def test_corridor_pattern_expands():
    s = load_scenario("opposing_corridor")
    assert [3, 0] in s["obstacles"] and [3, 9] not in s["obstacles"]


def test_unknown_scenario_rejected():
    with pytest.raises(KeyError):
        load_scenario("../etc/passwd")


def test_health_and_state(client):
    h = client.get("/api/health").json()
    assert h["status"] == "ok" and h["engine_alive"]
    s = client.get("/api/state").json()
    assert s["static"]["robots"] == 1 and s["snapshot"]["tick"] == 0


def test_step_advances_deterministically(client):
    client.post("/api/control", json={"cmd": "load", "name": "intersection_conflicts"})
    client.post("/api/control", json={"cmd": "step", "n": 200})
    a = client.get("/api/state").json()["snapshot"]["metrics"]
    client.post("/api/control", json={"cmd": "reset"})
    client.post("/api/control", json={"cmd": "step", "n": 200})
    b = client.get("/api/state").json()["snapshot"]["metrics"]
    for k in ("completed", "released", "replans", "total_distance", "collisions", "nodes_expanded"):
        assert a[k] == b[k]
    assert a["collisions"] == 0


def test_orders_and_validation(client):
    client.post("/api/control", json={"cmd": "load", "name": "single_robot"})
    r = client.post("/api/orders", json={"pickup": [0, 4], "dropoff": [39, 4], "priority": 2})
    assert r.status_code == 200 and r.json()["order_id"] >= 0
    assert client.post("/api/orders", json={"pickup": [5, 3], "dropoff": [39, 4]}).status_code == 422  # rack cell
    assert client.post("/api/orders", json={"pickup": [0, 4], "dropoff": [39, 4], "priority": 9}).status_code == 422
    assert client.delete("/api/orders/99999").status_code == 404
    assert client.delete(f"/api/orders/{r.json()['order_id']}").status_code == 200


def test_fault_injection(client):
    client.post("/api/control", json={"cmd": "load", "name": "robot_failure_mid_task"})
    assert client.post("/api/faults", json={"robot": 1, "fail": True}).status_code == 200
    assert client.post("/api/faults", json={"robot": 1, "fail": True}).status_code == 409
    snap = client.get("/api/state").json()["snapshot"]
    assert snap["robots"][1]["mode"] == "dead"
    assert client.post("/api/faults", json={"robot": 1, "fail": False}).status_code == 200
    assert client.post("/api/faults", json={"robot": 99, "fail": True}).status_code == 409


def test_scenario_unknown_load_404(client):
    assert client.post("/api/control", json={"cmd": "load", "name": "nope"}).status_code == 404


def test_custom_configure_and_clamping(client):
    r = client.post("/api/configure", json={"config": {"robots": 4, "width": 3, "height": 3, "seed": 5}, "name": "custom"})
    assert r.status_code == 200
    st = client.get("/api/state").json()["static"]
    assert st["width"] >= 8 and st["height"] >= 8


def test_websocket_receives_snapshots(client):
    client.post("/api/control", json={"cmd": "load", "name": "single_robot"})
    with client.websocket_connect("/ws") as ws:
        first = ws.receive_json()
        assert first["type"] == "configured"
        assert ws.receive_json()["type"] == "snapshot"
        ws.send_json({"cmd": "step", "n": 3})
        got = {ws.receive_json()["type"] for _ in range(2)}
        assert "snapshot" in got and "reply" in got
        ws.send_json({"cmd": "bogus"})
        assert ws.receive_json()["type"] in ("error", "reply")


def test_prometheus_metrics(client):
    t = client.get("/metrics").text
    assert "fleetforge_engine_up 1" in t and "fleetforge_step_latency_seconds_p95" in t


def test_lab_run_compares_planners(client):
    r = client.post("/api/lab/run", json={"scenario": "intersection_conflicts", "ticks": 150, "seeds": [1, 2],
                                          "variants": [{"label": "prioritized", "config": {}}, {"label": "hungarian", "config": {"scheduler": "hungarian"}}]})
    assert r.status_code == 200
    agg = {a["label"]: a for a in r.json()["aggregate"]}
    assert set(agg) == {"prioritized", "hungarian"} and all(a["collisions"] == 0 for a in agg.values())
    assert client.post("/api/lab/run", json={"scenario": "x", "variants": []}).status_code == 404
    assert client.post("/api/lab/run", json={"scenario": "single_robot", "ticks": 10 ** 6, "variants": [{"label": "a"}]}).status_code == 400


def test_results_whitelist(client):
    assert client.get("/api/results/..%2Fsecrets").status_code == 404
    assert client.get("/api/results/perception_eval.md").status_code == 200
