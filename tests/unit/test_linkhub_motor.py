from unittest.mock import Mock

import pytest

from linkhub_client.client import LinkHubClient, LinkHubError, LinkHubMotorController


def test_motor_command_binds_device_identity():
    client = LinkHubClient.__new__(LinkHubClient)
    client._request_json = Mock(return_value={"running": True})

    client.motor_set("motor-2", "control-2", "experiment-2", 15, "forward", timeout_ms=2000)

    client._request_json.assert_called_once_with("PUT", "/v1/motor", {
        "device_id": "motor-2",
        "control_id": "control-2",
        "experiment_id": "experiment-2",
        "speed_percent": 15,
        "direction": "forward",
        "timeout_ms": 2000,
    })


def test_calibration_motor_retains_experiment_and_connection_for_renewal(monkeypatch: pytest.MonkeyPatch):
    client = Mock()
    client.motor_status.return_value = {
        "available": True, "connected": True, "device": "BLDC B", "device_id": "motor-2",
        "control_id": "control-2", "running": False, "stopping": False,
    }
    client.experiment_status.return_value = {"active": {"id": "experiment-2", "stopping": False}}
    monkeypatch.setattr("linkhub_client.client.threading.Thread", Mock())
    motor = LinkHubMotorController(client, speed=15)
    assert motor.connect() == "BLDC B"
    client.motor_stop.assert_called_once_with()
    motor.start()
    client.motor_set.reset_mock()
    client.experiment_status.return_value = {"active": {"id": "experiment-3", "stopping": False}}
    motor._renew()
    client.motor_set.assert_called_once_with(
        "motor-2", "control-2", "experiment-2", 15, "forward", timeout_ms=2000,
    )


def test_calibration_motor_rejects_missing_device_identity():
    client = Mock()
    client.motor_status.return_value = {"available": True, "connected": True}
    motor = LinkHubMotorController(client)
    with pytest.raises(LinkHubError, match="connected device ID"):
        motor.connect()
    with pytest.raises(LinkHubError, match="Connect the Bluetooth motor"):
        motor.start()
    assert not motor.enabled
    client.motor_set.assert_not_called()


@pytest.mark.parametrize("active", [None, {"id": "experiment-2", "stopping": True}])
def test_calibration_motor_requires_running_experiment(active: dict[str, object] | None):
    client = Mock()
    client.motor_status.return_value = {
        "available": True, "connected": True, "device_id": "motor-2",
    }
    client.experiment_status.return_value = {"active": active}
    motor = LinkHubMotorController(client)
    motor.connect()
    with pytest.raises(LinkHubError, match="running experiment"):
        motor.start()
    client.motor_set.assert_not_called()
