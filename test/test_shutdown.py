"""Signals stop the executor before invalidating the ROS context."""
import signal
from unittest.mock import MagicMock, patch

import pytest
from ros2_amr_nmpc_telemetry import managed_spin


@pytest.mark.parametrize('signum', [signal.SIGINT, signal.SIGTERM])
def test_shutdown_waits_for_active_callback_before_invalidating_context(signum):
    context, executor, node = MagicMock(), MagicMock(), MagicMock()
    events = []
    handlers = {}
    context.ok.return_value = True

    def signal_handler(sig, callback):
        handlers[sig] = callback
        return signal.SIG_DFL

    def spin_once(*, timeout_sec):
        handlers[signum](signum, None)
        assert 'context' not in events
        events.append('spin')

    executor.spin_once.side_effect = spin_once
    executor.shutdown.side_effect = lambda: events.append('executor')
    node.destroy_node.side_effect = lambda: events.append('node')
    context.try_shutdown.side_effect = lambda: events.append('context')
    factory = MagicMock(return_value=node)
    with (
        patch.object(managed_spin.rclpy, 'Context', return_value=context),
        patch.object(managed_spin.rclpy, 'init') as init,
        patch.object(managed_spin, 'SingleThreadedExecutor', return_value=executor),
        patch.object(managed_spin.signal, 'signal', side_effect=signal_handler),
    ):
        managed_spin.run_node(factory)
    assert events == ['spin', 'executor', 'node', 'context']
    factory.assert_called_once_with(context=context)
    assert init.call_args.kwargs['signal_handler_options'] == managed_spin.SignalHandlerOptions.NO
    assert set(handlers.values()) == {signal.SIG_DFL}


def test_runtime_exception_is_not_suppressed():
    executor, node = MagicMock(), MagicMock()
    error = RuntimeError('unrelated runtime failure')
    executor.spin_once.side_effect = error
    with (
        patch.object(managed_spin.rclpy, 'Context'),
        patch.object(managed_spin.rclpy, 'init'),
        patch.object(managed_spin, 'SingleThreadedExecutor', return_value=executor),
        patch.object(managed_spin.signal, 'signal'),
        pytest.raises(RuntimeError) as exc,
    ):
        managed_spin.run_node(MagicMock(return_value=node))
    assert exc.value is error
    node.destroy_node.assert_called_once()
