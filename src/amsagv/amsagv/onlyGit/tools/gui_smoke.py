"""Exercise the actual Qt map in an isolated ROS domain, without motors."""

import json
import os
from pathlib import Path
from types import SimpleNamespace

os.environ['ROS_DOMAIN_ID'] = '227'
os.environ['QT_QPA_PLATFORM'] = 'offscreen'
os.environ['XDG_CURRENT_DESKTOP'] = ''
os.environ['QT_QPA_PLATFORMTHEME'] = ''
os.environ['QT_STYLE_OVERRIDE'] = 'Fusion'

import rclpy
from PyQt5.QtWidgets import QApplication
from amsagv.ams import Node
from amsagv.display import ApplicationWindow, AmsEvent
from amsagv.planning import Planning
from amsagv_msgs.msg import TagsStamped, TagStamped


def main():
    rclpy.init()
    node = Node('display_test', namespace='/isolated')
    app = QApplication([])
    window = ApplicationWindow(node)
    canvas = window.canvas
    requests = []
    canvas._pub_start_goal = SimpleNamespace(
        publish=lambda msg: requests.append([tag.tag.id for tag in msg.tags])
    )
    canvas._on_button_press(AmsEvent(*canvas._graph.tags[2].p, button=3))
    canvas._on_button_press(AmsEvent(*canvas._graph.tags[12].p, button=1))
    assert requests[-1] == [2, 12]
    path = Planning().find_path(2, 12)
    message = TagsStamped()
    for tag in path:
        value = TagStamped()
        value.tag.id = tag
        message.tags.append(value)
    canvas._handle_path(message)
    assert canvas._path == path
    canvas._current_tag = 12
    canvas._on_button_press(AmsEvent(*canvas._graph.tags[19].p, button=1))
    assert requests[-1] == [12, 19]
    window.show()
    app.processEvents()
    canvas.grab().save('onlyGit/artifacts/map_smoke.png')
    window.close()
    app.processEvents()
    node.destroy_node()
    rclpy.shutdown()
    report = {'requests': requests, 'first_path': path,
              'manual_start': True, 'resume_from_goal': True, 'close_without_recursion': True}
    Path('onlyGit/artifacts/gui_smoke.json').write_text(json.dumps(report, indent=2))
    print(json.dumps(report))


if __name__ == '__main__':
    main()
