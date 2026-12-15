"""Keep the ROS context valid until the current callback finishes at shutdown."""
import signal

import rclpy
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.signals import SignalHandlerOptions


def run_node(factory, args=None):
    stopping = False

    def request_stop(_signum, _frame):
        nonlocal stopping
        stopping = True

    handlers = {}
    context = rclpy.Context()
    node = executor = None
    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            handlers[signum] = signal.signal(signum, request_stop)
        rclpy.init(args=args, context=context, signal_handler_options=SignalHandlerOptions.NO)
        node = factory(context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        while not stopping and context.ok():
            executor.spin_once(timeout_sec=0.1)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            if executor is not None:
                executor.shutdown()
            if node is not None:
                node.destroy_node()
            context.try_shutdown()
        finally:
            for signum, handler in handlers.items():
                signal.signal(signum, handler)
