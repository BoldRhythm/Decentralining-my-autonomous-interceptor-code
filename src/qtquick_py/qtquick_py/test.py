import sys
from pathlib import Path

from PySide6.QtGui import QGuiApplication
from PySide6.QtQuick import QQuickView
from PySide6.QtCore import QTimer

import rclpy
from rclpy.node import Node


class UI(Node):
    def __init__(self):
        super().__init__('UI')
        self.get_logger().info("UI node initialized.")

# Both rclpy.spin() and app.exec() are blocking functions, ie "blocking functions pause the calling thread or execution flow until an operation finishes"
# ROS2 node is running at a 100Hz frequency inside a qt event loop. All this is on a single thread, so no multithreading.
# So alternatively, I could also use multithreading and just run both the event loops on separate threads.

def main(args=None):
    rclpy.init(args=args)
    node = UI()

    app = QGuiApplication(sys.argv)
    view = QQuickView()

    view.engine().addImportPath(str(Path(__file__).resolve().parent))
    view.loadFromModule("App", "Main")

    # Check whether QML loaded successfully
    if view.status() == QQuickView.Status.Error:
        for error in view.errors():
            print(error.toString())

        sys.exit(1)

    view.show()

    # Process ROS callbacks periodically
    timer = QTimer()
    timer.timeout.connect(
        lambda: rclpy.spin_once(node, timeout_sec=0)
    )
    timer.start(10)

    # Run Qt event loop
    try:
        ex = app.exec()
    finally:
        timer.stop()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()

    del view
    sys.exit(ex)


if __name__ == "__main__":
    main()