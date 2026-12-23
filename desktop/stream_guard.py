"""Prepended to the ROS recorder inside docker exec -i. End on loss of SSH input."""

import os
import select
import threading


def watch_input():
    while select.select([0], [], [], 8)[0] and os.read(0, 4096):
        pass
    os._exit(0)


threading.Thread(target=watch_input, daemon=True).start()
