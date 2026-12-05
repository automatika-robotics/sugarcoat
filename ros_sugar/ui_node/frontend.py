import logging
import os
from datetime import datetime
from typing import Dict, List, Optional, Sequence, Tuple

from ros_sugar.io.topic import Topic

from . import elements

try:
    from fasthtml.common import *
    from monsterui.all import *

except ModuleNotFoundError as e:
    raise ModuleNotFoundError(
        "In order to use the dynamic web UI for your recipe, please install FastHTML & MonsterUI with `pip install python-fasthtml MonsterUI`"
    ) from e


_POINT_LIKE_TYPES = ("Point", "PointStamped", "Pose", "PoseStamped", "PoseWithCovariance", "PoseWithCovarianceStamped")

# Third-party scripts and styles
_VENDOR = "/vendor"
# The CDN files MonsterUI's theme loads
_THEME_FILES = {
    "https://cdn.jsdelivr.net/npm/franken-ui@2.0.0/dist/css/core.min.css",
    "https://cdn.jsdelivr.net/npm/franken-ui@2.0.0/dist/js/core.iife.js",
    "https://cdn.tailwindcss.com/3.4.17",
    "https://cdn.jsdelivr.net/npm/franken-ui@2.0.0/dist/js/icon.iife.js",
    "https://cdn.jsdelivr.net/npm/daisyui@4.12.24/dist/full.min.css",
}


def _static_file(directory: Path, name: str):
    """The file ``name`` in ``directory``, or 404 when the name leads out of it"""
    root = os.path.abspath(directory)
    # Normalised without resolving symlinks
    path = os.path.normpath(os.path.join(root, name))
    if os.path.commonpath([root, path]) != root or not os.path.isfile(path):
        return Response("404 Not Found", status_code=404)
    return FileResponse(path)


def _local_headers() -> List:
    """The page headers, with third-party files served by the UI itself."""
    theme = []
    for header in Theme.red.headers():
        url = header.attrs.get("src") or header.attrs.get("href") or ""
        if not url.startswith(("http://", "https://")):
            theme.append(header)
        elif url not in _THEME_FILES:
            logging.warning(
                f"The UI does not load '{url}', which MonsterUI's theme asks for: "
                "static/vendor has no copy of it"
            )
    return [
        Meta(charset="utf-8"),
        Meta(
            name="viewport",
            content="width=device-width, initial-scale=1, viewport-fit=cover",
        ),
        Script(src=f"{_VENDOR}/htmx-2.0.7.min.js"),
        Script(src=f"{_VENDOR}/fasthtml-js-1.0.12.js"),
        Script(src=f"{_VENDOR}/surreal-c68a69a.js"),
        Script(src=f"{_VENDOR}/css-scope-inline-14e835e.js"),
        Script(src=f"{_VENDOR}/htmx-ext-ws-2.0.3.js"),
        Link(rel="stylesheet", href=f"{_VENDOR}/franken-ui-2.0.0-core.min.css"),
        Script(type="module", src=f"{_VENDOR}/franken-ui-2.0.0-core.iife.js"),
        Script(src=f"{_VENDOR}/tailwindcss-play-3.4.17.js"),
        Script(type="module", src=f"{_VENDOR}/franken-ui-2.0.0-icon.iife.js"),
        Link(rel="stylesheet", href=f"{_VENDOR}/daisyui-4.12.24-full.css"),
        *theme,
        # Map rendering
        Script(src=f"{_VENDOR}/easeljs-1.0.0.min.js"),
        Script(src=f"{_VENDOR}/eventemitter2-6.4.9.js"),
        Script(src=f"{_VENDOR}/roslib-1.4.1.min.js"),
        Script(src=f"{_VENDOR}/ros2d-0.10.0.min.js"),
    ]


class FHApp:
    def __init__(
        self,
        configs: Dict,
        in_topics: Sequence[Topic],
        out_topics: Sequence[Topic],
        srv_clients_configs: Optional[Sequence[Dict]] = None,
        action_clients_configs: Optional[Sequence[Dict]] = None,
        additional_input_elements: Optional[List[Tuple]] = None,
        additional_output_elements: Optional[List[Tuple]] = None,
        additional_task_elements: Optional[List[Tuple]] = None,
        additional_static: Optional[List[Tuple]] = None,
        hide_settings_panel: bool = False,
        system_info: Optional[Dict] = None,
        session_key: Optional[str] = None,
        routines: Optional[Sequence[str]] = None,
    ):
        # --- Application Setup ---
        static_src = Path(__file__).resolve().parent / "static"

        has_audio = any(
            t.msg_type.__name__ == "Audio"
            for t in (in_topics or []) + (out_topics or [])
        )
        hdrs = [
            *_local_headers(),
            Script(
                src="custom.js",
            ),
            Script(
                src="ros_maps.js",
            ),
            Script(
                src="video_manager.js",
            ),
            Link(rel="stylesheet", href="custom.css", type="text/css"),
        ]
        if has_audio:
            hdrs.append(Script(src="audio_manager.js"))
        if system_info is not None:
            hdrs.append(Script(src="system_graph.js"))
        # The static files of derived packages, each package under ext/<name>/
        static_folders = {}
        for name, folder, scripts in additional_static or []:
            static_folders[name] = Path(folder)
            hdrs.extend(Script(src=f"ext/{name}/{script}") for script in scripts)
        # A secure UI signs its session with its own key and sends the cookie
        # over HTTPS only
        session = (
            {"secret_key": session_key, "same_site": "strict", "sess_https_only": True}
            if session_key
            else {}
        )
        self.app = FastHTML(
            hdrs=hdrs,
            # Loaded from static/vendor by the headers instead
            default_hdrs=False,
            **session,
        )
        # Answer in the format of htmx 2, the version served from static/vendor.
        # Set as an attribute: older FastHTML takes no such argument
        self.app.htmx4 = False  # pyright: ignore[reportAttributeAccessIssue]
        self.rt = self.app.route

        @self.app.get("/{fname:path}.{ext:static}")
        def _static(fname: str, ext: str):
            # A file of a derived package is served from the package's folder
            prefix, _, rest = fname.partition("/")
            name, _, rest = rest.partition("/")
            if prefix == "ext" and name in static_folders:
                return _static_file(static_folders[name], f"{rest}.{ext}")
            return _static_file(static_src, f"{fname}.{ext}")

        if not configs:
            logging.warning("No component configs provided to the UI")

        # Add any additional UI elements from derived packages (if any)
        # This method will populate the global elements._INPUT_ELEMENTS and elements._OUTPUT_ELEMENTS dictionaries
        # with the additional elements coming from derived packages
        elements.add_additional_ui_elements(
            input_elements=additional_input_elements,
            output_elements=additional_output_elements,
            task_elements=additional_task_elements,
        )

        # Create settings UI
        self.configs = configs
        self.hide_settings_panel: bool = hide_settings_panel
        self.toggle_settings = False

        # System visualization
        self.system_info: Optional[Dict] = system_info
        self.toggle_system = False

        # Inputs and Outputs
        self.in_topics = in_topics
        self.out_topics = out_topics
        # Declared point-like input topics (button hidden when there are none)
        self.point_input_topics = [
            (t.name, t.msg_type.__name__)
            for t in (in_topics or [])
            if t.msg_type.__name__ in _POINT_LIKE_TYPES
        ]
        self.outputs = self._create_output_topics_ui(out_topics) if out_topics else None
        self.inputs = self._create_input_topics_ui(in_topics) if in_topics else None

        # Setup service clients
        self.srv_clients = (
            elements.styled_main_service_clients_container(
                srv_clients_configs, container_name="Services"
            )
            if srv_clients_configs
            else None
        )

        # Setup action clients
        self.action_clients_ft: Dict[str, elements.Task] = {}
        if action_clients_configs:
            for client in action_clients_configs:
                # The card of an action type a derived package owns, or the one
                # every action client gets
                card = elements._TASK_ELEMENTS.get(client["type"], elements.Task)
                self.action_clients_ft[client["name"]] = card(
                    name=client["name"],
                    client_type=client["type"],
                    fields=client["fields"],
                )

        # Routines, shown among the Tasks
        self.routines_ft: Dict[str, elements.RoutineTask] = {
            name: elements.RoutineTask(name) for name in routines or []
        }

        setup_toasts(self.app)

        # persistent elements
        self.outputs_log = elements.initial_logging_card()

    @property
    def action_clients(self) -> Optional[FT]:
        if not self.action_clients_ft and not self.routines_ft:
            return None
        all_clients_cards = Div(id="all_actions")
        tasks = list(self.action_clients_ft.values()) + list(self.routines_ft.values())
        for value in tasks:
            all_clients_cards(
                Card(
                    value.card_static,
                    value.card,
                    cls="m-2 max-h-[40vh] overflow-y-auto inner-main-card",
                )
            )
        actions_main_card = Card(
            DivHStacked(
                H4("Tasks", cls="cool-subtitle-mini"),
                elements._toggle_button(div_to_toggle="all_actions"),
                cls="space-x-0 drag-handle",
            ),
            cls="main-card max-h-[80vh] overflow-y-auto draggable",
            id="actions",
            # NOTE: It is important to add these two variables to link this DOM element to the websocket.
            # This way any 'send' function applied from this websocket callback will update the element with the same class 'id'
            hx_ext="ws_actions",
            ws_connect="/ws_actions",
        )
        return actions_main_card(all_clients_cards)

    @property
    def _settings_button(self) -> str:
        return "Exit Settings" if self.toggle_settings else "Components Settings"

    def get_app(self):
        """Get the FastHTML app"""
        return self.app, self.rt

    def toasting(self, msg, session, toast_type="info", duration: int = 5000):
        session["duration"] = duration
        dismiss = (
            duration >= 20000
        )  # Id duration is more than 20seconds -> activate dismiss by default
        add_toast(session, f"{msg}", toast_type, dismiss)

    def get_all_stream_outputs(self) -> List[Tuple]:
        """Return all topics that connect to their own websocket for streaming"""
        return [
            (o.name, o.msg_type.__name__)
            for o in self.out_topics
            if (
                elements._OUTPUT_ELEMENTS.get(o.msg_type.__name__, None)
                == elements._out_image_element
            )
        ]

    def get_all_map_outputs(self) -> List[Tuple]:
        """Return all topics that connect to their own websocket for streaming"""
        return [
            (o.name, o.msg_type.__name__)
            for o in self.out_topics
            if (
                elements._OUTPUT_ELEMENTS.get(o.msg_type.__name__, None)
                == elements._out_map_element
            )
        ]

    def get_all_map_overlay_outputs(self) -> List[Tuple]:
        """Return all topics that should connect to the map websocket for displaying on the map
        This includes: (Point, PointStamped, Pose, PoseStamped, Odometry)"""
        # If a map element is present -> Get all point-like and path outputs to output as map markers
        if self.get_all_map_outputs():
            return [
                (o.name, o.msg_type.__name__)
                for o in self.out_topics
                if (
                    o.msg_type.__name__
                    in [
                        "Point",
                        "PointStamped",
                        "Pose",
                        "PoseStamped",
                        "Odometry",
                        "Path",
                    ]
                )
            ]
        return []

    def update_configs_from_data(self, data: Dict):
        """Update configs from a UI form data dict

        :param data: Component settings form data
        :type data: Dict
        """
        component_to_update = data["component_name"]
        for param in self.configs[component_to_update].keys():
            if param_value := data.get(param):
                self.configs[component_to_update][param]["value"] = param_value

    def _create_input_topics_ui(self, inputs: Sequence[Topic]):
        """Creates cards for Input Topics"""

        input_divs = []
        grid_id = "inputs-grid"
        inputs_container = elements.styled_main_inputs_container(grid_id)

        # Create a styled grid
        input_grid, inputs_columns_cls = elements.styled_inputs_grid(
            number_of_inputs=len(inputs)
        )

        has_map = True if self.get_all_map_outputs() else False

        for idx, inp in enumerate(inputs):
            input_divs.append(
                elements.input_topic_card(
                    topic_name=inp.name,
                    topic_type=inp.msg_type.__name__,
                    ros_msg_type=inp.ros_msg_type,
                    column_class=inputs_columns_cls[idx],
                    ft_has_map_element=has_map,
                ),
            )
        return inputs_container(input_grid(*input_divs, id=grid_id))

    def _create_output_topics_ui(self, outputs: Sequence[Topic]):
        """Creates cards for Output Topics"""
        displayed_outputs = [
            out
            for out in outputs
            if (
                (elm := elements._OUTPUT_ELEMENTS.get(out.msg_type.__name__, None))
                and (elm.__name__.startswith("_out"))
            )
        ]  # Get output elements that have specific display cards
        if not displayed_outputs:
            return None
        output_divs = []
        grid_id = "outputs-grid"
        outputs_container = elements.styled_main_outputs_container(grid_id)
        # Create a grid with max 2 outputs per line (1 per line for small views)
        output_grid, outputs_columns_cls = elements.styled_outputs_grid(
            number_of_outputs=len(displayed_outputs)
        )

        if map_overlays := self.get_all_map_overlay_outputs():
            map_outputs = {
                key: "path" if value == "Path" else "overlay"
                for (key, value) in map_overlays
            }
        else:
            map_outputs = None

        for idx, out in enumerate(displayed_outputs):
            output_divs.append(
                elements.output_topic_card(
                    out.name,
                    out.msg_type.__name__,
                    outputs_columns_cls[idx],
                    map_output_markers=map_outputs,
                    point_inputs=self.point_input_topics,
                )
            )
        return outputs_container(output_grid(*output_divs, id=grid_id))

    def _create_component_settings_ui(self, settings: Dict):
        """Creates a Div for component settings from a dictionary."""
        grid_num_cols = 1
        item_col_cls = "col-span-full"
        last_col_cls = "col-span-full"

        main_container = Grid(cols=grid_num_cols)

        all_component_forms = []
        for count, (component_name, component_settings) in enumerate(settings.items()):
            simple_ui_elements = []
            nested_ui_elements = []
            for setting_name, setting_details in component_settings.items():
                elements.parse_ui_elements_to_simple_and_nested(
                    component_name,
                    setting_name,
                    setting_details,
                    simple_ui_elements,
                    nested_ui_elements,
                )

            # Create an element for each component and add to the settings display
            all_component_forms.append(
                elements.component_settings_div(
                    component_name,
                    settings_col_cls=item_col_cls
                    if count < len(settings) - 1
                    else last_col_cls,
                    ui_elements=simple_ui_elements,
                    nested_ui_elements=nested_ui_elements,
                )
            )
        main_container(*all_component_forms)
        return main_container

    def _get_current_time(self):
        """Returns the current time as HH:MM."""
        return datetime.now().strftime("%H:%M")

    @property
    def settings(self):
        """Get components settings"""
        return (
            self._create_component_settings_ui(self.configs)
            if not self.hide_settings_panel
            else None
        )

    @property
    def _system_content(self):
        """Build the system visualization page from system info"""
        system_grid = Grid(cols=1, id="system-view", cls="gap-4 p-2")

        # Component Graph
        # The graph container uses absolute positioning — layout is computed by system_graph.js
        graph_container = Div(
            id="system-graph-container",
            cls="system-graph-container",
        )

        # SVG layer for connection edges (drawn by system_graph.js)
        svg_overlay = NotStr('<svg id="topic-connections-svg"></svg>')
        graph_container(svg_overlay)

        # All graph nodes — components, events, and recipe actions — positioned by JS
        graph_nodes = Div(id="graph-nodes")

        # Component nodes
        components_data = self.system_info.get("components", {})
        for node_name, comp_meta in components_data.items():
            is_managed = node_name in self.configs
            is_monitor = "monitor" in node_name
            graph_nodes(
                elements.system_component_card(
                    node_name,
                    comp_meta,
                    is_managed,
                    is_monitor,
                )
            )

        # Event nodes and their recipe-level action nodes
        events = self.system_info.get("events", [])
        for event_data in events:
            graph_nodes(elements.system_event_node(event_data))
            # Add recipe-level action ovals
            for action in event_data.get("actions", []):
                if not action.get("component"):
                    graph_nodes(
                        elements.system_recipe_action_node(action, event_data["id"])
                    )

        graph_container(graph_nodes)

        # Detail panel (populated on component click)
        detail_panel = Div(id="component-detail-panel", cls="p-2")

        architecture_card = Card(
            DivHStacked(
                H4("System Architecture", cls="cool-subtitle-mini"),
                cls="space-x-0",
            ),
            graph_container,
            detail_panel,
            cls="main-card",
            # Trigger SVG drawing after this content is swapped in
            hx_on__after_swap="if(typeof drawTopicConnections==='function') drawTopicConnections()",
        )
        system_grid(architecture_card)

        return Main(
            system_grid,
            id="main",
            cls="pt-2 pb-2",
        )

    @property
    def _main_content(self):
        """Get the current main page content"""
        # Return the system visualization if toggle is active
        if self.toggle_system and self.system_info is not None:
            return self._system_content

        # Return the settings page if toggle button is pressed and settings display is allowed
        if self.toggle_settings and not self.hide_settings_panel:
            return self.settings

        # Otherwise return the main page
        main_grid = Grid(id="modal-container", cols=2, name="draggables-grid")
        if self.outputs:
            main_grid(
                Div(
                    elements.output_logging_card(self.outputs_log),
                    id="log-frontend",
                ),
                Div(self.outputs, id="outputs-frontend"),
            )
        else:
            main_grid(
                Div(
                    elements.output_logging_card(self.outputs_log),
                    cls="col-span-full",
                    id="log-frontend",
                ),
            )
        if self.inputs:
            main_grid(
                Div(
                    self.inputs,
                    cls="col-span-full",
                    id="inputs-frontend",
                ),
            )
        if self.srv_clients:
            main_grid(
                Div(
                    self.srv_clients,
                    cls="col-span-full",
                    id="srv-frontend",
                )
            )
        if self.action_clients:
            main_grid(
                Div(
                    self.action_clients,
                    cls="col-span-full",
                    id="actions-frontend",
                )
            )

        return Main(
            main_grid,
            Div(id="result"),
            id="main",
            cls="pt-2 pb-2",
            # connect to the default websocket
            hx_ext="ws",
            ws_connect="/ws",
            # NOTE: Function defined in custon js to reconnect streaming websockets
            # HTMX fires "htmx:afterSwap" after content is swapped into the DOM,
            # and "htmx:afterOnLoad" / "htmx:afterRequest" for other lifecycle stages
            # Respond to afterSwap and afterOnLoad to be safe.
            hx_on__after_on_load="ensureConnectionsForPresentFrames(); if(typeof ensureMapConnections==='function') ensureMapConnections()",
            hx_on__after_swap="ensureConnectionsForPresentFrames(); if(typeof ensureMapConnections==='function') ensureMapConnections()",
        )

    @property
    def _system_button(self):
        if self.toggle_system:
            return UkIcon("x")
        return "Visualize"

    @property
    def _nav_bar(self) -> FT:
        # Case 1: Settings page is displayed
        if self.toggle_settings and not self.hide_settings_panel:
            nav_bar_items = [
                Button(
                    self._settings_button,
                    id="settings-button",
                    hx_get="/settings/show",
                    hx_target="#main",
                    hx_swap="outerHTML",
                    cls="primary-button",
                ),
            ]
            if self.system_info is not None:
                nav_bar_items.append(
                    Button(
                        self._system_button,
                        id="system-button",
                        hx_get="/system/show",
                        hx_target="#main",
                        hx_swap="outerHTML",
                        cls="glass-icon-btn"
                        if self.toggle_system
                        else "secondary-button",
                        uk_tooltip="title: Close View; pos: bottom"
                        if self.toggle_system
                        else None,
                    ),
                )
        # Case 2: System page is displayed
        elif self.toggle_system:
            nav_bar_items = [
                Button(
                    self._system_button,
                    id="system-button",
                    hx_get="/system/show",
                    hx_target="#main",
                    hx_swap="outerHTML",
                    cls="secondary-button",
                ),
            ]
            if not self.hide_settings_panel:
                nav_bar_items.append(
                    Button(
                        self._settings_button,
                        id="settings-button",
                        hx_get="/settings/show",
                        hx_target="#main",
                        hx_swap="outerHTML",
                        cls="primary-button",
                    ),
                )
        # Case 3: Main page
        else:
            nav_bar_items = [
                elements.filter_tag_button(name="log", div_to_hide="log-frontend")
            ]
            if self.outputs:
                nav_bar_items.append(
                    elements.filter_tag_button(
                        name="outputs", div_to_hide="outputs-frontend"
                    ),
                )
            if self.inputs:
                nav_bar_items.append(
                    elements.filter_tag_button(
                        name="inputs", div_to_hide="inputs-frontend"
                    ),
                )
            if self.srv_clients:
                nav_bar_items.append(
                    elements.filter_tag_button(
                        name="services", div_to_hide="srv-frontend"
                    ),
                )
            if self.action_clients:
                nav_bar_items.append(
                    elements.filter_tag_button(
                        name="tasks", div_to_hide="actions-frontend"
                    ),
                )
            if not self.hide_settings_panel:
                nav_bar_items.append(
                    Button(
                        self._settings_button,
                        id="settings-button",
                        hx_get="/settings/show",
                        hx_target="#main",
                        hx_swap="outerHTML",
                        cls="primary-button",
                    ),
                )
            if self.system_info is not None:
                nav_bar_items.append(
                    Button(
                        self._system_button,
                        id="system-button",
                        hx_get="/system/show",
                        hx_target="#main",
                        hx_swap="outerHTML",
                        cls="glass-icon-btn"
                        if self.toggle_system
                        else "secondary-button",
                        uk_tooltip="title: Close View; pos: bottom"
                        if self.toggle_system
                        else None,
                    ),
                )
        nav_bar = NavBar(
            *nav_bar_items,
            Button(
                UkIcon("sun", cls="dark:hidden"),
                UkIcon("moon", cls="hidden dark:block"),
                onclick="toggleTheme()",  # from custom.js
                type="button",
                cls="glass-icon-btn",
                uk_tooltip="title: Change Theme; pos: left",
            ),
            brand=Div(
                # Dark Mode Logo (Visible by default)
                Img(
                    src="/Emos_dark.png",
                    cls="brand-logo brand-dark",
                ),
                # Light Mode Logo (Hidden by default, shown when html.light exists)
                Img(
                    src="/Emos_light.png",
                    cls="brand-logo brand-light",
                ),
            ),
        )
        return nav_bar

    def get_main_page(self):
        """Serves the main page of the UI"""
        # Serve main page
        return (
            Favicon(light_icon="automatika-icon.png", dark_icon="automatika-icon.png"),
            Title("EMOS UI"),
            Div(
                Container(
                    self._nav_bar,
                    self._main_content,
                    id="main",
                    cls="mt-0 mb-0",
                ),
                cls="grid-section",
            ),
        )
