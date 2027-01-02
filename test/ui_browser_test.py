"""Tests for the FastHTML browser front-end of the UI node."""

import pytest

from ros_sugar.io.topic import Topic


class _BrowserNode:
    """Fake UINode exposing the surface the browser log pane uses."""

    def __init__(self, in_topics):
        self.in_topics = in_topics  # recipe outputs, shown in the log
        self.out_topics = []
        self.config = type("Config", (), {"components": {}, "hide_settings": True})()
        self.latest = {}  # topic_name -> get_latest_output result
        self.output_listeners = {}  # topic_name -> set of push listeners
        self.actions = []  # action_clients_inputs_dicts result
        self.feedback = None  # get_action_feedback result
        self.feedback_listeners = {}  # action_name -> set of push listeners
        self.routines = []  # routine_names result
        self.routine_states = {}  # routine name -> get_routine_state result
        self.routine_listeners = {}  # routine name -> set of push listeners
        self.routine_result = (True, "done")  # control_routine return value
        self.routine_error = None  # exception to raise from control_routine
        self.routine_calls = []  # (name, command, reason) given to control_routine

    def srv_clients_inputs_dicts(self):
        return []

    def update_configs(self, data):
        """No component answers a change of its settings"""
        return None

    def action_clients_inputs_dicts(self):
        return self.actions

    def get_action_feedback(self, name):
        return self.feedback

    def add_action_feedback_listener(self, name, listener):
        self.feedback_listeners.setdefault(name, set()).add(listener)
        return True

    def remove_action_feedback_listener(self, name, listener):
        self.feedback_listeners.get(name, set()).discard(listener)

    def set_feedback(self, name, **feedback):
        """Simulate an action client update"""
        self.feedback = feedback
        for listener in list(self.feedback_listeners.get(name, ())):
            listener()

    def get_latest_output(self, name):
        return self.latest.get(name)

    def add_output_listener(self, name, listener):
        self.output_listeners.setdefault(name, set()).add(listener)
        return True

    def remove_output_listener(self, name, listener):
        self.output_listeners.get(name, set()).discard(listener)

    def publish(self, name, content):
        """Simulate a message arriving on an output topic"""
        self.latest[name] = content
        for listener in list(self.output_listeners.get(name, ())):
            listener()

    def routine_names(self):
        return list(self.routines)

    def get_routine_state(self, name):
        return self.routine_states.get(name)

    def add_routine_listener(self, name, listener):
        if name not in self.routines:
            return False
        self.routine_listeners.setdefault(name, set()).add(listener)
        return True

    def remove_routine_listener(self, name, listener):
        self.routine_listeners.get(name, set()).discard(listener)

    def control_routine(self, name, command, reason=None):
        self.routine_calls.append((name, command, reason))
        if self.routine_error is not None:
            raise self.routine_error
        return self.routine_result

    def set_routine_state(self, routine, state):
        """Simulate the Monitor publishing a new state for a routine"""
        self.routine_states[routine] = state
        for listener in list(self.routine_listeners.get(routine, ())):
            listener()


def test_log_shows_false_and_zero(tmp_path, monkeypatch):
    """False and 0 are values: the log must show them, not skip them as empty"""
    import time

    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([
        Topic(name="flag", msg_type="Bool"),
        Topic(name="level", msg_type="Float32"),
        Topic(name="note", msg_type="String"),
    ])
    client = TestClient(build_browser_app(node))
    with client.websocket_connect("/ws") as ws:
        # The log pane registers its listeners once the socket is connected
        deadline = time.time() + 5.0
        while len(node.output_listeners) < 3 and time.time() < deadline:
            time.sleep(0.01)
        node.publish("flag", False)
        node.publish("level", 0.0)
        # A non-empty message last, so a log that skips False and 0 still
        # sends something and the test fails instead of waiting forever
        node.publish("note", "done")
        log = ws.receive_text()
        while "done" not in log:
            log = ws.receive_text()

    # Each frame is the whole log card, so the last one holds every entry
    assert "</strong>False</span>" in log
    assert "</strong>0.0</span>" in log


def test_log_leaves_out_a_type_without_a_log_element(tmp_path, monkeypatch):
    """A type with no log element is not subscribed, so it cannot flood or
    stop the log, and the other topics are still logged"""
    import time

    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([
        Topic(name="joints", msg_type="JointState"),
        Topic(name="note", msg_type="String"),
    ])
    client = TestClient(build_browser_app(node))
    with client.websocket_connect("/ws") as ws:
        deadline = time.time() + 5.0
        while not node.output_listeners and time.time() < deadline:
            time.sleep(0.01)
        assert set(node.output_listeners) == {"note"}
        node.publish("note", "done")
        log = ws.receive_text()

    assert "done" in log


def test_a_line_of_the_log_is_under_the_name_of_the_component_it_is_from(
    tmp_path, monkeypatch
):
    """With several components that answer, the log shows which one did"""
    import time

    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([
        Topic(name=name, msg_type="String") for name in ("reply", "seen", "note")
    ])

    def publishes(name):
        return {"in_topics": [], "out_topics": [{"name": name, "msg_type": "String"}]}

    system_info = {
        "components": {"assistant": publishes("reply"), "vision": publishes("seen")}
    }
    client = TestClient(build_browser_app(node, system_info=system_info))
    with client.websocket_connect("/ws") as ws:
        deadline = time.time() + 5.0
        while len(node.output_listeners) < 3 and time.time() < deadline:
            time.sleep(0.01)
        node.publish("reply", "I am well.")
        node.publish("seen", "A red mug.")
        node.publish("note", "done")
        log = ws.receive_text()
        while "done" not in log:
            log = ws.receive_text()

    assert "&gt; assistant: </strong>I am well.</span>" in log
    assert "&gt; vision: </strong>A red mug.</span>" in log
    # a topic that no component of the recipe publishes is the robot's
    assert "&gt; Robot: </strong>done</span>" in log


def test_a_log_element_of_a_derived_package_gets_the_style_of_a_component():
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from ros_sugar.ui_node.elements import DEFAULT_STYLE, LOG_STYLES

    # as a derived package looks up the style of a line by its source
    assert LOG_STYLES.get("vision", DEFAULT_STYLE) == {
        **LOG_STYLES["robot"],
        "prefix": "> vision:",
    }
    assert LOG_STYLES.get("user", DEFAULT_STYLE)["prefix"] == "> User:"
    assert LOG_STYLES.get("info", DEFAULT_STYLE) == DEFAULT_STYLE


def test_action_result_is_logged_once_when_it_arrives_after_the_end(
    tmp_path, monkeypatch
):
    """The status can end before the result arrives: the result is still
    logged, and only once"""
    import threading
    import time

    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient
    from tf2_msgs.action import LookupTransform

    from ros_sugar.io.supported_types import get_ros_msg_fields_dict
    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    name = "tf/lookup"
    node = _BrowserNode([])
    node.actions = [{
        "name": name,
        "type": "LookupTransform",
        "fields": get_ros_msg_fields_dict(LookupTransform.Goal),
    }]
    client = TestClient(build_browser_app(node))
    ended = {"status": "completed", "timestep": 3, "duration_secs": 1.0, "feedback": None}
    result = LookupTransform.Result()
    result.transform.child_frame_id = "gripper"

    with client.websocket_connect("/ws_actions") as ws:

        def _receive_until(text):
            """Frames up to the first holding text, or those received in 5 s"""
            frames = []

            def _read():
                while not frames or text not in frames[-1]:
                    frames.append(ws.receive_text())

            # The test client has no receive timeout, so read from a thread
            reader = threading.Thread(target=_read, daemon=True)
            reader.start()
            reader.join(timeout=5.0)
            return frames

        deadline = time.time() + 5.0
        while not node.feedback_listeners and time.time() < deadline:
            time.sleep(0.01)
        node.set_feedback(name, result=None, **ended)
        assert _receive_until("completed"), "no card for the ended goal"
        node.set_feedback(name, result=result, **ended)
        logged = _receive_until("result")
        # Nothing new: the result must not be logged again
        node.set_feedback(name, result=result, **ended)
        time.sleep(0.3)  # handled on its own, not merged with the next update
        node.set_feedback(
            name, status="running", result=None, timestep=0, duration_secs=0.0,
            feedback=None,
        )
        later = _receive_until("running")

    assert logged and "child_frame_id: gripper" in logged[-1], "the result was not logged"
    assert not [f for f in later if "result" in f], "the result was logged twice"


def test_a_browser_command_from_another_site_is_refused(tmp_path, monkeypatch):
    """The front end's form routes take commands, and a page on another site can
    make a browser post a form to them. The robot's own page is unaffected."""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient
    from tf2_msgs.action import LookupTransform

    from ros_sugar.io.supported_types import get_ros_msg_fields_dict
    from ros_sugar.ui_node.api import build_api_app
    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([])
    node.actions = [{
        "name": "tf/lookup",
        "type": "LookupTransform",
        "fields": get_ros_msg_fields_dict(LookupTransform.Goal),
        "goal_class": LookupTransform.Goal,
    }]
    cancelled = []
    node.cancel_action = lambda name: (cancelled.append(name), (True, "cancelled"))[1]
    # Served the way the UI node serves it: the front end mounted under the API
    client = TestClient(build_api_app(node, build_browser_app(node)))

    form = {"action_name": "tf/lookup"}
    foreign = client.post("/action/cancel", data=form, headers={"Origin": "http://evil.example"})
    assert foreign.status_code == 403
    assert not cancelled

    own = client.post("/action/cancel", data=form, headers={"Origin": "http://testserver"})
    assert own.status_code == 200
    assert cancelled == ["tf/lookup"]


def test_other_sites_cannot_frame_the_ui(tmp_path, monkeypatch):
    """Another site could show the UI in a hidden frame and trick an operator
    into clicking its controls, so browsers are told to allow only the UI's own
    pages to frame it"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.api import build_api_app
    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([])
    # Served the way the UI node serves it: the front end mounted under the API
    client = TestClient(build_api_app(node, build_browser_app(node)))

    page = client.get("/")

    assert page.status_code == 200
    assert page.headers["x-frame-options"] == "SAMEORIGIN"
    assert page.headers["content-security-policy"] == "frame-ancestors 'self'"


def test_a_boolean_request_field_is_a_checkbox_sending_true():
    """The schema names the type 'boolean'. Matched as 'bool', it rendered as a
    text box, where typing 'false' sent true"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from fasthtml.common import to_xml

    from ros_sugar.ui_node.elements import _generic_message_form

    form = to_xml(_generic_message_form({"data": "boolean"}))

    assert 'type="checkbox"' in form
    assert 'name="data"' in form and 'value="true"' in form


def test_a_form_value_a_field_cannot_hold_is_shown(tmp_path, monkeypatch):
    """The error names the field, instead of the goal being reported as rejected
    or the page failing"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient
    from tf2_msgs.action import LookupTransform

    from ros_sugar.io.supported_types import get_ros_msg_fields_dict
    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([])
    node.actions = [{
        "name": "tf/lookup",
        "type": "LookupTransform",
        "fields": get_ros_msg_fields_dict(LookupTransform.Goal),
    }]

    def _refuse(data):
        raise ValueError(
            "Invalid value for field 'sec' (int32): expected a whole number, got '2.5'"
        )

    node.send_action_goal = _refuse
    client = TestClient(build_browser_app(node))

    page = client.post("/action/goal", data={"action_name": "tf/lookup", "sec": "2.5"})

    assert page.status_code == 200
    assert "expected a whole number" in page.text


def test_the_robots_page_gives_its_browser_the_api(tmp_path, monkeypatch):
    """A secure UI needs keys on its API, but the front end's scripts call the API
    too: loading the page gives the browser a cookie for it, which other sites'
    pages and other clients do not have"""
    import logging

    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.api import build_api_app
    from ros_sugar.ui_node.browser import build_browser_app
    from ros_sugar.ui_node.security import ApiKeys, session_key

    monkeypatch.chdir(tmp_path)
    state = tmp_path / "state"
    state.mkdir()
    secret = session_key(state)
    node = _BrowserNode([Topic(name="note", msg_type="String")])
    node.get_logger = lambda: logging.getLogger("ui_browser_test")
    node.publish("note", "hello")
    app = build_api_app(
        node,
        build_browser_app(node, session_key=secret),
        keys=ApiKeys(state),
        session_key=secret,
    )
    browser = TestClient(app, base_url="https://testserver")

    assert browser.get("/api/outputs/note/latest").status_code == 401

    page = browser.get("/")
    assert page.status_code == 200
    cookie = next(
        c for c in page.headers.get_list("set-cookie") if c.startswith("sugarcoat_ui=")
    )
    assert {"HttpOnly", "Secure", "SameSite=Strict"} <= set(cookie.split("; "))

    assert browser.get("/api/outputs/note/latest").json()["payload"] == "hello"
    # The test client opens WebSockets over ws://, where it holds back a Secure
    # cookie that a browser sends over wss://, so the cookie is given explicitly
    with browser.websocket_connect(
        "/api/outputs/note", headers={"Cookie": cookie.split("; ")[0]}
    ) as ws:
        assert ws.receive_json()["payload"] == "hello"

    forged = TestClient(app, base_url="https://testserver", cookies={"sugarcoat_ui": "forged"})
    assert forged.get("/api/outputs/note/latest").status_code == 401

    # The front end's session is signed with the given secret, not a key file
    # written to the working directory
    assert not (tmp_path / ".sesskey").exists()


def test_the_page_loads_nothing_from_other_hosts(tmp_path, monkeypatch):
    """Scripts on the page can use the robot's API, and robots are often offline,
    so every script, style and image comes from the UI itself"""
    import re
    from urllib.parse import urlsplit

    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([
        Topic(name="map", msg_type="OccupancyGrid"),
        Topic(name="camera", msg_type="Image"),
    ])
    client = TestClient(build_browser_app(node))
    page = client.get("/").text

    urls = re.findall(r'<(?:script|link|img)\b[^>]*?\b(?:src|href)="([^"]+)"', page)
    assert len(urls) > 10
    for url in urls:
        if url.startswith(("http://", "https://")):
            # The canonical link names the page itself
            assert urlsplit(url).hostname == "testserver", url
        else:
            assert client.get("/" + url.lstrip("/")).status_code == 200, url


def test_a_map_keeps_its_element_when_the_main_page_is_swapped(tmp_path, monkeypatch):
    """Routine, service and action buttons answer with the whole main page. A
    map element swapped for a new one opens a new stream, which sends the whole
    grid again, so htmx is told to keep the element it has"""
    import re

    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([Topic(name="map", msg_type="OccupancyGrid")])
    page = TestClient(build_browser_app(node)).get("/").text

    (element,) = re.findall(r'<div\b[^>]*\bname="map-canvas"[^>]*>', page)
    assert "hx-preserve" in element
    # htmx finds the element to keep by its id
    assert 'id="map"' in element


def test_the_page_serves_no_file_outside_its_static_folder(tmp_path, monkeypatch):
    """A URL climbing out of the static folder with '..' must not reach other
    files, as FastHTML's own static route lets it"""
    import os

    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    import ros_sugar.ui_node.frontend as frontend
    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    secret = tmp_path / "secret.txt"
    secret.write_text("not for the network")
    static = os.path.join(os.path.dirname(os.path.realpath(frontend.__file__)), "static")
    climb = os.path.relpath(secret, static)
    client = TestClient(build_browser_app(_BrowserNode([])))

    assert client.get("/custom.css").status_code == 200
    for path in (
        climb.replace("..", "%2E%2E"),
        climb.replace("/", "%2F"),
        "%2F" + str(secret).lstrip("/").replace("/", "%2F"),
    ):
        response = client.get(f"/{path}")
        assert response.status_code == 404, path
        assert "not for the network" not in response.text


def test_a_derived_package_adds_static_files_and_scripts(tmp_path, monkeypatch):
    """The page loads the scripts a package names, and the other files of its
    folder can be fetched, such as a module one of the scripts loads"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    folder = tmp_path / "package_static"
    folder.mkdir()
    (folder / "talk.js").write_text("// talk")
    (folder / "worklet.js").write_text("// worklet")
    (tmp_path / "secret.js").write_text("// not for the network")
    static = [("my_package", str(folder), ["talk.js"])]
    client = TestClient(build_browser_app(_BrowserNode([]), additional_static=static))

    page = client.get("/").text
    assert 'src="ext/my_package/talk.js"' in page
    assert "worklet.js" not in page
    assert client.get("/ext/my_package/talk.js").text == "// talk"
    assert client.get("/ext/my_package/worklet.js").text == "// worklet"
    # beside the files of the UI itself
    assert client.get("/custom.css").status_code == 200
    # and nothing from outside the package's folder
    for path in (
        "/ext/my_package/%2E%2E/secret.js",
        "/ext/my_package/..%2Fsecret.js",
        "/ext/another_package/talk.js",
    ):
        response = client.get(path)
        assert response.status_code == 404, path
        assert "not for the network" not in response.text


def test_fasthtml_and_monsterui_ask_for_the_bundled_front_end_files():
    """The browser front end serves copies of the files FastHTML and MonsterUI
    load from CDNs. Their Python code generates markup for those exact files, so
    a release asking for other ones may no longer fit the copies, and needs the
    copies updated or its version bounded"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from fasthtml.core import fhjsscr, htmx_exts, htmxsrc, scopesrc, surrsrc
    from monsterui.all import Theme

    from ros_sugar.ui_node.frontend import _THEME_FILES

    def urls(headers):
        return {
            h.attrs.get("src") or h.attrs.get("href")
            for h in headers
            if (h.attrs.get("src") or h.attrs.get("href") or "").startswith("http")
        }

    # The files of htmx 2, which the front end serves whatever FastHTML's default
    fasthtml_files = {
        # One call differs from the 1.0.12 copy, and does the same with htmx 2
        url.replace("fasthtml-js@1.0.13", "fasthtml-js@1.0.12")
        for url in urls([htmxsrc, fhjsscr, surrsrc, scopesrc]) | {htmx_exts["ws"]}
    }
    assert fasthtml_files == {
        "https://cdn.jsdelivr.net/npm/htmx.org@2.0.7/dist/htmx.js",
        "https://cdn.jsdelivr.net/gh/answerdotai/fasthtml-js@1.0.12/fasthtml.js",
        "https://cdn.jsdelivr.net/gh/answerdotai/surreal@main/surreal.js",
        "https://cdn.jsdelivr.net/gh/gnat/css-scope-inline@main/script.js",
        "https://cdn.jsdelivr.net/npm/htmx-ext-ws@2.0.3/ws.js",
    }, "FastHTML loads other files than static/vendor has copies of"
    assert urls(Theme.red.headers()) == _THEME_FILES, (
        "MonsterUI's theme loads other files than static/vendor has copies of"
    )


def test_a_toast_is_sent_the_way_htmx_2_takes_it(tmp_path, monkeypatch):
    """The page loads htmx 2 from static/vendor, which shows a toast that comes
    as an out-of-band swap. From 0.15 on FastHTML answers for htmx 4 by default,
    in a format htmx 2 leaves alone"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    # No component answers the node, which the page tells in a toast
    client = TestClient(build_browser_app(_BrowserNode([])))

    page = client.post(
        "/settings/submit",
        data={"component_name": "echo"},
        headers={"HX-Request": "true"},
    )

    assert "No answer from the component" in page.text
    assert 'hx-swap-oob="beforeend:#fh-toast-container"' in page.text


# ---------------------------------------------------------------------------
# Routines
# ---------------------------------------------------------------------------
def _routine_state(status, index=0, **extra):
    return {
        "name": "patrol",
        "status": status,
        "index": index,
        "active_step": ["go_home", "scan", "back_home"][min(index, 2)],
        "steps": ["go_home", "scan", "back_home"],
        "step_message": "",
        "abort_reason": "",
        "elapsed": 65.0,
        **extra,
    }


def _routine_card(status, **extra):
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from fasthtml.common import to_xml

    from ros_sugar.ui_node.elements import RoutineTask

    task = RoutineTask("patrol")
    task.update_state(_routine_state(status, **extra))
    return task, to_xml(task.card)


def test_the_routines_are_among_the_tasks_with_no_action_configured(
    tmp_path, monkeypatch
):
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([])
    node.routines = ["patrol"]
    client = TestClient(build_browser_app(node))

    page = client.get("/").text

    assert 'id="all_actions"' in page
    assert "patrol" in page and 'id="routine-patrol-info-btn"' in page
    # Its live card comes over the Tasks socket, served for the routine alone
    with client.websocket_connect("/ws_actions") as ws:
        node.set_routine_state("patrol", _routine_state("idle"))
        assert 'id="routine-patrol"' in ws.receive_text()


@pytest.mark.parametrize(
    "status, controls",
    [
        ("unknown", ["start"]),
        ("idle", ["start"]),
        ("running", ["pause", "abort"]),
        ("paused", ["resume", "abort"]),
        ("completed", ["start"]),
        ("failed", ["start"]),
        ("aborted", ["start"]),
    ],
)
def test_a_routine_card_offers_the_controls_its_status_allows(status, controls):
    import re

    _, card = _routine_card(status)

    assert re.findall(r'hx-post="/routine/(\w+)"', card) == controls
    assert 'name="routine_name"' in card and 'value="patrol"' in card


def test_a_routine_card_checks_off_its_steps():
    _, running = _routine_card(
        "running",
        index=1,
        step_feedback={
            "target": "scan",
            "server_status": "running",
            "feedback_count": 3,
        },
    )
    assert running.index("routine-step done") < running.index("routine-step active")
    assert running.index("routine-step active") < running.index("routine-step pending")
    # How the step's action is doing, on the step under way
    assert "running, 3 feedback" in running
    assert "1:05" in running  # the elapsed time

    _, failed = _routine_card("failed", index=1, step_message="scan timed out")
    assert "routine-step stopped" in failed and "routine-step active" not in failed
    # What the step it failed at returned
    assert "Failed at 'scan': scan timed out" in failed

    _, aborted = _routine_card("aborted", index=1, abort_reason="operator stop")
    assert "routine-step stopped" in aborted
    assert "Aborted: operator stop" in aborted

    _, done = _routine_card("completed", index=3)
    assert done.count("routine-step done") == 3


def test_a_routine_card_logs_each_step_and_starts_a_new_log_for_a_new_run():
    pytest.importorskip("fasthtml")
    from ros_sugar.ui_node.elements import RoutineTask

    task = RoutineTask("patrol")
    for state in (
        _routine_state("running", 0),
        _routine_state("running", 0, elapsed=66.0),  # only the time moved on
        _routine_state("running", 1),
        _routine_state("paused", 1),
        _routine_state("running", 1),
        _routine_state("completed", 3),
    ):
        task.update_state(state)
    assert task._feedback == [
        "Step 1/3: go_home",
        "Step 2/3: scan",
        "Paused at 'scan'",
        "Step 2/3: scan",
        "Completed",
    ]

    task.update_state(_routine_state("running", 0))
    assert task._feedback == ["Step 1/3: go_home"]


def test_a_routine_card_follows_the_routine(tmp_path, monkeypatch):
    import threading

    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([])
    node.routines = ["patrol"]
    # Where it had got to before the page opened
    node.routine_states = {"patrol": _routine_state("running", 0)}
    client = TestClient(build_browser_app(node))

    with client.websocket_connect("/ws_actions") as ws:

        def _receive_until(text):
            """Frames up to the first holding text, or those received in 5 s"""
            frames = []

            def _read():
                while not frames or text not in frames[-1]:
                    frames.append(ws.receive_text())

            # The test client has no receive timeout, so read from a thread
            reader = threading.Thread(target=_read, daemon=True)
            reader.start()
            reader.join(timeout=5.0)
            return frames

        first = _receive_until("Step 1/3")
        assert first and "Step 1/3: go_home" in first[-1], "no card on connecting"
        node.set_routine_state("patrol", _routine_state("running", 2))
        moved = _receive_until("Step 3/3")
        assert moved and "Step 3/3: back_home" in moved[-1], "the card did not move on"
        node.set_routine_state("patrol", _routine_state("completed", 3))
        ended = _receive_until("Completed")
        assert ended and 'hx-post="/routine/start"' in ended[-1]


def test_a_routine_control_reaches_the_monitor_from_its_own_page_only(
    tmp_path, monkeypatch
):
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.api import build_api_app
    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([])
    node.routines = ["patrol"]
    node.routine_result = (True, "Routine 'patrol' aborted")
    # Served the way the UI node serves it: the front end mounted under the API
    client = TestClient(build_api_app(node, build_browser_app(node)))
    form = {"routine_name": "patrol"}

    foreign = client.post(
        "/routine/abort", data=form, headers={"Origin": "http://evil.example"}
    )
    assert foreign.status_code == 403
    assert not node.routine_calls

    own = client.post(
        "/routine/abort", data=form, headers={"Origin": "http://testserver"}
    )
    assert own.status_code == 200
    assert node.routine_calls == [("patrol", "abort", "aborted from the UI")]
    assert "Routine 'patrol' aborted" in own.text  # the Monitor's answer, as a toast


def test_a_routine_control_the_monitor_refuses_is_shown(tmp_path, monkeypatch):
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([])
    node.routines = ["patrol"]
    client = TestClient(build_browser_app(node))

    node.routine_result = (False, "is not running")
    refused = client.post("/routine/pause", data={"routine_name": "patrol"})
    node.routine_error = RuntimeError("The Monitor is not available")
    unreachable = client.post("/routine/start", data={"routine_name": "patrol"})

    assert refused.status_code == 200 and "is not running" in refused.text
    assert unreachable.status_code == 200
    assert "The Monitor is not available" in unreachable.text


def test_a_header_in_a_generic_form_shows_only_its_frame_id():
    """The UI node stamps headers when it sends, so the form asks for the frame
    alone. Every input is named by its path, so nested fields reach the message"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from fasthtml.common import to_xml
    from nav_msgs.srv import GetPlan

    from ros_sugar.io.supported_types import get_ros_msg_fields_dict
    from ros_sugar.ui_node.elements import _generic_message_form

    form = to_xml(_generic_message_form(get_ros_msg_fields_dict(GetPlan.Request)))

    assert 'name="start.header.frame_id"' in form
    assert 'name="goal.pose.position.x"' in form
    assert 'name="tolerance"' in form
    assert "stamp" not in form and "nanosec" not in form


def test_a_generic_form_reaches_the_ui_node_as_the_nested_message(tmp_path, monkeypatch):
    """A service request, an action goal and a topic message submitted through a
    generic form arrive shaped like the message, instead of losing every field
    below the top level"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from nav_msgs.srv import GetPlan
    from starlette.testclient import TestClient

    from ros_sugar.ui_node.browser import _form_to_schema, build_browser_app

    monkeypatch.chdir(tmp_path)  # FastHTML writes its session key to the cwd
    node = _BrowserNode([])
    node.actions = [{"name": "plan", "type": "PlanPath", "fields": {}}]
    calls, goals = [], []
    node.send_srv_call = lambda data: (calls.append(data), GetPlan.Response())[1]
    node.send_action_goal = lambda data: (goals.append(data), False)[1]
    client = TestClient(build_browser_app(node))

    form = {
        "start.header.frame_id": "map",
        "start.pose.position.x": "1.5",
        "tolerance": "0.1",
    }
    nested = {
        "start": {"header": {"frame_id": "map"}, "pose": {"position": {"x": "1.5"}}},
        "tolerance": "0.1",
    }
    assert client.post("/service/call", data={"srv_name": "plan", **form}).status_code == 200
    assert calls == [{"srv_name": "plan", **nested}]

    assert client.post("/action/goal", data={"action_name": "plan", **form}).status_code == 200
    assert goals == [{"action_name": "plan", **nested}]

    # A topic form arrives over the socket with htmx's own headers beside it
    submitted = {"topic_name": "plan", "topic_type": "GetPlanRequest", "HEADERS": {}, **form}
    assert _form_to_schema("GetPlanRequest", submitted) == nested


@pytest.mark.parametrize("msg_type", ["PoseWithCovariance", "PoseWithCovarianceStamped"])
def test_a_pose_with_covariance_input_can_be_picked_on_the_map(msg_type):
    """It gets the pose widget, with the button that publishes a point clicked
    on the map, instead of a generic form"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from fasthtml.common import to_xml
    from geometry_msgs import msg as geometry_msgs

    from ros_sugar.ui_node.elements import input_topic_card

    card = to_xml(
        input_topic_card(
            "initial_pose", msg_type, getattr(geometry_msgs, msg_type), ft_has_map_element=True
        )
    )

    assert "togglePublishPoint(this)" in card
    assert f'data-type="{msg_type}"' in card
    assert 'name="ori_w"' in card
    assert ('name="frame_id"' in card) == msg_type.endswith("Stamped")


def test_a_pose_entered_by_hand_keeps_its_frame_and_gets_a_covariance():
    """The manual entry of the pose widget, for every pose type it serves. The
    frame the form asks for reaches the header, and a pose with covariance
    gets the pose estimate one rather than zeros"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from ros_sugar.ui_node.browser import _POSE_ESTIMATE_COVARIANCE, _form_to_schema

    form = {"x": "1.5", "y": "-2", "z": "", "ori_w": "", "frame_id": "map"}
    pose = {
        "position": {"x": 1.5, "y": -2.0, "z": 0.0},
        "orientation": {"w": 1.0, "x": 0.0, "y": 0.0, "z": 0.0},
    }
    header = {"frame_id": "map"}

    assert _form_to_schema("Pose", form) == pose
    assert _form_to_schema("PoseStamped", form) == {"header": header, "pose": pose}
    assert _form_to_schema("PoseWithCovariance", form) == {
        "pose": pose,
        "covariance": _POSE_ESTIMATE_COVARIANCE,
    }
    assert _form_to_schema("PoseWithCovarianceStamped", form) == {
        "header": header,
        "pose": {"pose": pose, "covariance": _POSE_ESTIMATE_COVARIANCE},
    }
    assert _form_to_schema("PointStamped", form)["header"] == header
    assert _POSE_ESTIMATE_COVARIANCE[0] == _POSE_ESTIMATE_COVARIANCE[7] == 0.25


def test_the_orientation_toggle_shows_only_the_orientation_fields():
    """It used to flip every field from the seventh on, which took in the frame
    id and the form's Submit button"""
    pytest.importorskip("fasthtml")
    pytest.importorskip("monsterui")
    from fasthtml.common import to_xml

    from ros_sugar.ui_node.elements import _in_pose_element

    form = to_xml(_in_pose_element("goal", "PoseStamped", stamped=True, has_map=True))

    assert "this.form.elements[name]" in form
    assert "this.form.length" not in form
