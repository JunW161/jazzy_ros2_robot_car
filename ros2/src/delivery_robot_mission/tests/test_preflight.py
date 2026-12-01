"""No ROS environment needed for the strict Mission Manager safety policy."""
from delivery_robot_mission.preflight import evaluate_streams


def healthy():
    return evaluate_streams(100.0, 1800000000.0,
                            {'/scan': (99.95, 1799999999.95),
                             '/odometry/filtered': (99.96, 1799999999.96)},
                            {'map->odom': -0.45, 'odom->base_link': 0.02},
                            True, 'STOP')


def test_healthy_streams_permit_direct_mission():
    assert healthy() == []


def test_scan_stopped_blocks_start():
    bad = evaluate_streams(100., 1800000000.,
        {'/scan': (98., 1799999999.95), '/odometry/filtered': (99.98, 1799999999.98)},
        {'map->odom': 0.1, 'odom->base_link': 0.1}, True, 'STOP')
    assert any('/scan' in issue for issue in bad)


def test_clock_jump_and_tf_stale_fail_closed():
    bad = evaluate_streams(100., 1800000000.,
        {'/scan': (99.9, 1800000100.), '/odometry/filtered': (99.9, 1799999999.9)},
        {'map->odom': 3., 'odom->base_link': 0.02}, True, 'STOP')
    assert any('stamp' in issue for issue in bad)
    assert any('map->odom' in issue for issue in bad)


def test_mcu_agent_disconnected_and_scan_tf_missing_block_start():
    bad = evaluate_streams(100., 1800000000., {},
        {'map->odom': None, 'odom->base_link': None}, False, None)
    assert len(bad) >= 6


def test_tolerate_amcl_tf_published_slightly_in_future_only():
    base = {'/scan': (99.9, 1799999999.9),
            '/odometry/filtered': (99.9, 1799999999.9)}
    assert not evaluate_streams(100., 1800000000., base,
                               {'map->odom': -.5, 'odom->base_link': 0.1}, True, 'MANUAL')
    assert any('map->odom' in s for s in evaluate_streams(100.,1800000000.,base,
                           {'map->odom': -2.0, 'odom->base_link':0.1}, True, 'STOP'))


def test_existing_navigation_authority_blocks_start():
    base = {'/scan': (99.9, 1799999999.9),
            '/odometry/filtered': (99.9, 1799999999.9)}
    issues = evaluate_streams(100., 1800000000., base,
                  {'map->odom': .1, 'odom->base_link': .1}, True, 'NAVIGATION')
    assert any('Command Mux' in s for s in issues)


def test_runtime_preflight_allows_navigation_mux_but_keeps_sensor_gates():
    streams = {'/scan': (99.95, 1799999999.95),
               '/odometry/filtered': (99.96, 1799999999.96)}
    assert evaluate_streams(100.0, 1800000000.0, streams,
                           {'map->odom': -0.45, 'odom->base_link': 0.02},
                           True, 'NAVIGATION', require_idle_mux=False) == []
    bad = evaluate_streams(100.0, 1800000000.0,
                           {'/scan': (98.0, 1799999999.95),
                            '/odometry/filtered': (99.96, 1799999999.96)},
                           {'map->odom': 2.0, 'odom->base_link': 0.02},
                           False, 'NAVIGATION', require_idle_mux=False)
    assert any('/scan' in issue for issue in bad)
    assert any('map->odom' in issue for issue in bad)
    assert any('LiDAR' in issue for issue in bad)
