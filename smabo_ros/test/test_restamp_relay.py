"""restamp_relay's clock mapping (needs rclpy importable): python3 -m pytest smabo_ros/test"""
import pytest

from smabo_ros.restamp_relay import ClockSync


def test_phone_stamps_land_on_host_time_whatever_the_phone_clock():
    # the phone's clock is 2.7 s behind the host; messages take 5-40 ms, in bursts
    sync = ClockSync()
    delays = [0.040, 0.012, 0.005, 0.030, 0.005, 0.021]
    out = []
    for i, d in enumerate(delays):
        taken_host = 100.0 + i * 0.01
        out.append(sync.to_host(taken_host - 2.7, taken_host + d))
    # from the fastest one on, stamps are the measurement time + that 5 ms
    for i in range(2, len(delays)):
        assert out[i] == pytest.approx(100.0 + i * 0.01 + 0.005)
    # they never come out later than the arrival
    assert all(t <= 100.0 + i * 0.01 + d + 1e-9 for i, (t, d) in enumerate(zip(out, delays)))


def test_each_device_keeps_its_own_offset():
    esp32, phone = ClockSync(), ClockSync()
    # ESP32: seconds since boot; phone: wall clock 0.3 s ahead of the host
    assert esp32.to_host(12.0, 1000.004) == pytest.approx(1000.004)
    assert phone.to_host(1000.3, 1000.006) == pytest.approx(1000.006)
    # a later message from each maps with its own offset
    assert esp32.to_host(13.0, 1001.010) == pytest.approx(1001.004)
    assert phone.to_host(1001.3, 1001.020) == pytest.approx(1001.006)
