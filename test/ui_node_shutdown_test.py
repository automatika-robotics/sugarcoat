"""Tests for how the UI node of a recipe shuts down.

The UI node runs a web server beside its ROS node, which spins in a thread of
its own. On Ctrl-C the server shuts down and raises the signal again, and the
node keeps spinning, so the executable has to end both. A process that ends
while the node's thread is still in rclpy prints a traceback and aborts. The
same holds when a secure UI is not served and only the node runs.
"""

import os
import signal
import socket
import subprocess
import sys
import textwrap
import time

import pytest

RECIPE = textwrap.dedent(
    """
    from ros_sugar import Launcher
    from ros_sugar.core import BaseComponent
    from ros_sugar.io.topic import Topic


    class Idle(BaseComponent):
        def _execution_step(self):
            pass


    heard = Topic(name="heard", msg_type="String")
    said = Topic(name="said", msg_type="String")
    launcher = Launcher()
    launcher.add_pkg(
        components=[Idle(component_name="idle", inputs=[heard], outputs=[said])]
    )
    launcher.enable_ui(inputs=[heard], outputs=[said], port={port}, secure={secure})
    launcher.bringup()
    """
)


@pytest.mark.parametrize("served", [True, False])
def test_ctrl_c_ends_the_ui_node_cleanly(tmp_path, served):
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    with socket.socket() as free:
        free.bind(("", 0))
        port = free.getsockname()[1]
    script = tmp_path / "recipe.py"
    script.write_text(RECIPE.format(port=port, secure=not served))
    # A certificate without its key keeps a secure UI from being served
    env = dict(os.environ, SUGARCOAT_UI_TLS_CERT=str(tmp_path / "cert.pem"))
    env.pop("SUGARCOAT_UI_TLS_KEY", None)
    log = tmp_path / "recipe.log"
    # Run the recipe as a terminal's foreground job: in a process group of its
    # own, which takes Ctrl-C
    with open(log, "w") as output:
        recipe = subprocess.Popen(
            [sys.executable, "-u", str(script)],
            stdout=output,
            stderr=subprocess.STDOUT,
            env=env,
            start_new_session=True,
            preexec_fn=lambda: signal.signal(signal.SIGINT, signal.SIG_DFL),
        )
    try:
        # Wait until the UI is served, or said not to be, and its node is active
        up = "Uvicorn running" if served else "The UI is not served"
        ready = False
        deadline = time.time() + 60
        while not ready and time.time() < deadline:
            time.sleep(0.2)
            lines = log.read_text().splitlines()
            ready = any(up in line for line in lines) and any(
                "ui_node" in line and "Transitioning to 'active'" in line
                for line in lines
            )
        assert ready, log.read_text()

        # Press Ctrl-C, which a terminal sends to every process of the recipe
        os.killpg(recipe.pid, signal.SIGINT)
        deadline = time.time() + 30
        while recipe.poll() is None and time.time() < deadline:
            time.sleep(0.2)

        # Look at the UI node alone: what it printed, and how launch saw it end
        ui_node = [line for line in log.read_text().splitlines() if "ui_node" in line]
        assert not any("Traceback" in line for line in ui_node), log.read_text()
        assert not any("terminate called" in line for line in ui_node), log.read_text()
        assert any(
            "process has finished cleanly" in line for line in ui_node
        ), log.read_text()
    finally:
        if recipe.poll() is None:
            os.killpg(recipe.pid, signal.SIGKILL)
