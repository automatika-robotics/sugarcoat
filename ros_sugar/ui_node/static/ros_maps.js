/**
 * ros_maps.js
 * - Handles Map Visualization with EaselJS.
 * - Automatically reconnects maps after HTMX DOM swaps.
 */

// State to track if we are in "Publish Point" mode
const mapInteractionState = {}; // { topicName: { isPublishing: boolean, btn: HTMLElement } }

// Registry of active map connections:
// topicName -> { ws, resizeObserver, listeners, viewer, reconnectTimer }
// Persists across DOM swaps so we can clean up the resources of a replaced element.
const mapConnections = new Map();

const MAX_MAP_RETRIES = 10;

// The grid is drawn from a pyramid of tiles. Level 0 has a texel per cell and
// each level above halves the resolution. A redraw draws only the tiles in
// view, from the level that matches the zoom, so what it costs follows the
// size of the canvas and not the size of the map.
const MAP_TILE_SIZE = 512; // texels on a tile's side
const MAP_TILE_LIMIT = 64; // painted tiles kept, about 1 MB each
// A cell is unknown (0), free (1) or occupied (2). The numbers rank them. A
// texel that stands for several cells shows the highest of them, so a wall
// stays visible however far the map is zoomed out. The shades are ABGR words.
const MAP_SHADES = new Uint32Array([0xFF7F7F7F, 0xFFFFFFFF, 0xFF000000]);
// Canvas pixels drawn around a marker's bounds, for its shadow and soft edges
const MAP_MARKER_MARGIN = 8;


document.addEventListener("DOMContentLoaded", () => {
    ensureMapConnections();

    // MutationObserver: re-check whenever the DOM changes (e.g. HTMX swap)
    let mapMoTimer = null;
    const mapMo = new MutationObserver(() => {
        if (mapMoTimer) clearTimeout(mapMoTimer);
        mapMoTimer = setTimeout(() => {
            ensureMapConnections();
        }, 150);
    });
    mapMo.observe(document.body, { childList: true, subtree: true, attributes: false });

    // Visibility handling: close on hide, reconnect on show
    document.addEventListener("visibilitychange", () => {
        if (document.visibilityState === "visible") {
            ensureMapConnections();
        } else {
            closeAllMapConnections();
        }
    });

    window.addEventListener("pageshow", (event) => {
        if (event.persisted) ensureMapConnections();
    });

    window.addEventListener("pagehide", () => {
        closeAllMapConnections();
    });
});


/**
 * Ensures every map-canvas element in the DOM has an active, initialized connection.
 * Initializes new elements and cleans up connections whose elements have been removed.
 */
function ensureMapConnections() {
    const mapElements = Array.from(document.getElementsByName('map-canvas'));
    const presentIds = new Set(mapElements.map(el => el.id).filter(Boolean));

    // Initialize maps that are present in DOM but not yet connected
    mapElements.forEach((container) => {
        if (!container.id) return;
        if (container.mapViewer) {
            // This exact DOM element already has a viewer (no swap happened):
            // only reopen its stream, if hiding the page closed it
            const conn = mapConnections.get(container.id);
            if (conn && !conn.ws && document.visibilityState === "visible") {
                conn.ws = connectMapWebSocket(container, 0);
            }
            return;
        }

        // A swap happened: the old element was replaced. Clean up old connection and re-init.
        const oldConn = mapConnections.get(container.id);
        if (oldConn) {
            cleanupMapConnection(container.id, oldConn);
        }
        initSingleMap(container);
    });

    // Remove connections whose elements are no longer in the DOM
    for (const [id, conn] of mapConnections) {
        if (!presentIds.has(id)) {
            cleanupMapConnection(id, conn);
            mapConnections.delete(id);
        }
    }
}


/**
 * Closes the stream of a map connection, without reconnecting.
 */
function closeMapSocket(conn) {
    try {
        if (conn.ws) {
            conn.ws.onclose = null;
            conn.ws.onmessage = null;
            conn.ws.close();
        }
    } catch (e) { /* ignore */ }
    conn.ws = null;
    if (conn.reconnectTimer) clearTimeout(conn.reconnectTimer);
    conn.reconnectTimer = null;
}


/**
 * Cleans up resources for a single map connection whose element is gone.
 */
function cleanupMapConnection(id, conn) {
    closeMapSocket(conn);
    try {
        if (conn.resizeObserver) conn.resizeObserver.disconnect();
    } catch (e) { /* ignore */ }
    // The stage listens on the window and polls for hovers, as our own
    // interactions listen on the window: unless all of it is let go the stage
    // and its tiles are never freed
    conn.listeners.abort();
    conn.viewer.scene.enableMouseOver(0);
    conn.viewer.scene.enableDOMEvents(false);
}


/**
 * Closes the streams of all maps (used on page hide/unload). The viewers stay,
 * and ensureMapConnections reopens their streams when the page is shown again.
 */
function closeAllMapConnections() {
    for (const conn of mapConnections.values()) {
        closeMapSocket(conn);
    }
}

// --- GLOBAL FUNCTIONS (called from Python-generated onclick attributes) ---
// Top-level declarations are window globals.
function zoomMap(topicName, zoomFactor) {
    const container = document.getElementById(topicName);
    if (!container || !container.mapViewer) return;

    const viewer = container.mapViewer;
    applyZoom(viewer, zoomFactor, null); // Null center means zoom to center of view
    redrawMap(container);
}

function readClickedPointTarget(form) {
    // The target topic dropdown lists declared point-like UI inputs. Read the
    // LIVE control the uk-select component keeps in sync (its hidden input or
    // the native select).
    const valueEl = form.querySelector(
        'input[name="clicked_point_topic"], select[name="clicked_point_topic"]'
    );
    if (!valueEl || !valueEl.value) return null;
    const topic = valueEl.value;
    // The declared msg type rides on the selected option's data-type attribute
    let type = 'PointStamped';
    for (const opt of form.querySelectorAll('option[data-type]')) {
        if (opt.value === topic) { type = opt.dataset.type; break; }
    }
    return { topic: topic, type: type };
}

function togglePublishPoint(btn) {
    const mapElements = document.getElementsByName('map-canvas');
    if (mapElements.length === 0) {
        if (typeof UIkit !== 'undefined') {
            UIkit.notification({
                message: "<span uk-icon='icon: warning'></span> No available input map elements found.",
                status: 'danger',
                pos: 'top-center',
                timeout: 5000
            });
        } else {
            console.warn("No map elements found.");
        }
        return;
    }

    // Determine if we are turning ON or OFF based on button state
    const isActive = btn.classList.contains('active-brand-red');
    const isTurningOn = !isActive;

    // --- Click Outside Handler ---
    // We define this handler to detect clicks outside the map/button
    const handleOutsideClick = (event) => {
        // Check if click was inside ANY map container
        const isClickOnMap = Array.from(mapElements).some(el => el.contains(event.target));
        const isClickOnBtn = btn.contains(event.target);

        // If click is outside map AND outside the toggle button, turn off
        if (!isClickOnMap && !isClickOnBtn) {
            togglePublishPoint(btn);
        }
    };
    // ----------------------------------------

    // Update Button UI
    if (isTurningOn) {
        btn.classList.remove('uk-button-default', 'bg-white/80', 'dark:bg-gray-800/80', 'backdrop-blur');
        btn.classList.add('active-brand-red');

        // Add global listener for clicking outside (Timeout prevents immediate trigger from the current click)
        setTimeout(() => {
            document.addEventListener('click', handleOutsideClick);
            // Store reference on button so we can remove it later
            btn._outsideClickHandler = handleOutsideClick;
        }, 10);

    } else {
        btn.classList.remove('active-brand-red');
        btn.classList.add('uk-button-default', 'bg-white/80', 'dark:bg-gray-800/80', 'backdrop-blur');

        // Clean up global listener
        if (btn._outsideClickHandler) {
            document.removeEventListener('click', btn._outsideClickHandler);
            btn._outsideClickHandler = null;
        }
    }

    // Apply to ALL Maps
    mapElements.forEach(container => {
        const topicName = container.id;

        if (!mapInteractionState[topicName]) {
            mapInteractionState[topicName] = { isPublishing: false, btn: null };
        }
        const state = mapInteractionState[topicName];

        state.isPublishing = isTurningOn;
        state.btn = btn;

        // Force cursor on the Canvas specifically
        // because setupInteractions modifies the canvas style directly.
        if (container.mapViewer && container.mapViewer.scene.canvas) {
            container.mapViewer.scene.canvas.style.cursor = isTurningOn ? 'crosshair' : 'default';
        }
        container.style.cursor = isTurningOn ? 'crosshair' : 'default';

        // Custom buttons carry a fixed target on data attributes. The standard
        // publish button has NO cached target: the settings dropdown is read
        // live at click time so a changed selection is always respected.
        if (isTurningOn && btn.id !== `${topicName}-publish-btn`) {
            const customTopic = btn.getAttribute('data-topic') || 'clicked_point';
            const customType = btn.getAttribute('data-type') || 'PointStamped';
            state[btn.id] = { topic: customTopic, type: customType };
        }
    });
}

function openMapSettings(topicName) {
    const modal = document.getElementById(`${topicName}-settings-modal`);
    if (!modal) return;

    // Show Modal
    modal.style.display = 'grid';

    // NOTE: The target-topic dropdown needs no restore: the modal is only
    // hidden/shown, so the DOM select keeps the user's selection, and the
    // publish flow reads it live at click time.
}

function saveMapSettings(topicName) {
    const modal = document.getElementById(`${topicName}-settings-modal`);
    const form = document.getElementById(`${topicName}-settings-form`);

    if (form) {
        // Initialize State
        if (!mapInteractionState[topicName]) mapInteractionState[topicName] = {};
        // Save Visual Settings
        if (!mapInteractionState[topicName].visuals) mapInteractionState[topicName].visuals = {};

        // Get the Wrapper
        const wrapper = document.getElementById(`visual-selector-${topicName}`);

        // Get the Native Select inside the wrapper
        const nativeSelect = wrapper ? wrapper.querySelector('select') : null;

        if (nativeSelect && nativeSelect.options) {
            const formData = new FormData(form);

            Array.from(nativeSelect.options).forEach(opt => {
                const oid = opt.value;
                const visualConfig = {};

                // We use 'width' to detect if it's a path because ranges always have a value.
                // 'style' might be an empty string if unselected, which evaluates to false in if(style).
                const width = formData.get(`width_${oid}`);
                const style = formData.get(`style_${oid}`);
                const color = formData.get(`color_${oid}`);

                // Determine Type based on which fields exist in the form data
                // formData.get returns null if the field doesn't exist for that ID
                if (width !== null) {
                    // It's a Path
                    visualConfig.type = 'path';
                    visualConfig.style = style || 'solid'; // Default to solid if empty
                    visualConfig.width = width;
                    visualConfig.color = color;
                } else {
                    // It's a Point/Overlay
                    visualConfig.type = 'overlay';
                    visualConfig.color = color;
                }

                if (visualConfig.type) {
                    mapInteractionState[topicName].visuals[oid] = visualConfig;
                }
            });
        }

        // Force Redraw
        const container = document.getElementById(topicName);
        if (container && container.overlays) {
            Object.values(container.overlays).forEach(m => m.graphics.clear());
        }
        if (container && container.paths) {
            Object.values(container.paths).forEach(p => p.graphics.clear());
        }
        if (container && container.mapViewer) redrawMap(container);
    }

    if (modal) modal.style.display = 'none';
}


/**
 * Toggles the visibility of markers setting blocks in the map settings modal.
 * * @param {string} mapId - The ID of the map (e.g. 'map_1')
 */
function updateVisualSettingsVisibility(target, mapId) {
    // RETRIEVE VALUE
    // Since 'target' is the custom <uk-select> wrapper (LabelSelect), we look inside it.
    // We try the hidden input first (most reliable), then fallback to direct .value
    let selectedId;

    if (!target) return;

    const hiddenInput = target.querySelector('input[name="selected_visual_id"]');
    if (hiddenInput) {
        selectedId = hiddenInput.value;
    } else {
        // Fallback: Try getting .value directly from the custom element
        selectedId = target.value;
    }


    if (!selectedId) return;

    // Scope the query to the specific modal if possible, or use the unique map ID classes
    const blocks = document.querySelectorAll(`.visual-settings-block-${mapId}`);

    blocks.forEach(el => {
        const targetId = `visuals-${mapId}-${selectedId}`;

        if (el.id === targetId) {
            el.classList.remove('hidden');
            el.style.display = 'block';
        } else {
            el.classList.add('hidden');
            el.style.display = 'none';
        }
    });
}


/**
 * Sets up a watcher on the selector to trigger updates automatically.
 * Call this ONCE when the modal opens.
 */
function initVisualSettingsObserver(mapId) {
    const selector = document.getElementById(`visual-selector-${mapId}`);
    if (!selector || selector._hasObserver) return; // Prevent double binding

    // Find the source of truth (the hidden input)
    const hiddenInput = selector.querySelector('input[name="selected_visual_id"]');
    if (!hiddenInput) return;

    // Create an observer instance
    const observer = new MutationObserver((mutations) => {
        mutations.forEach((mutation) => {
            if (mutation.type === 'attributes' && mutation.attributeName === 'value') {
                // Value changed! Trigger the update.
                updateVisualSettingsVisibility(selector, mapId);
            }
        });
    });

    // Start observing the hidden input for 'value' attribute changes
    observer.observe(hiddenInput, { attributes: true, attributeFilter: ['value'] });

    // Mark as observed so we don't attach multiple times
    selector._hasObserver = true;
}

function initSingleMap(container) {
    const topicName = container.id;
    if (!topicName) return;
    container.topicName = topicName;

    // --- Setup Viewer ---
    // The canvas, the EaselJS stage that draws on it and the canvas' size in
    // physical pixels. Nothing draws the stage on a timer: redrawMap() does
    // when something changes
    const canvas = document.createElement('canvas');
    canvas.width = 1;
    canvas.height = 1;
    canvas.style.background = '#7f7f7f';
    canvas.style.display = 'block';
    container.appendChild(canvas);
    const viewer = { scene: new createjs.Stage(canvas), width: 1, height: 1 };

    viewer.scene.enableMouseOver(10); // Check for hovers 10 times per second

    container.mapViewer = viewer;

    const ctx = canvas.getContext("2d");
    if (ctx) ctx.imageSmoothingEnabled = false;

    // --- Setup Layers to allow adding markers on the map ---
    const mapGroup = new createjs.Container(); // The main wrapper
    container.mapGroup = mapGroup;
    viewer.scene.addChild(mapGroup);

    // Layer 1: The Map (Bottom)
    // In map image pixels: one unit is a cell, (0, 0) the map's top-left.
    // layGridTiles fills it with the tiles each redraw needs
    const gridLayer = new createjs.Container();
    container.mapGrid = { layer: gridLayer, levels: null, tiles: new Map() };
    mapGroup.addChild(gridLayer);

    // Layer 2: The Overlays (Top)
    // Anything added here will ALWAYS be drawn on top of the map
    const overlayLayer = new createjs.Container();
    container.overlayLayer = overlayLayer;
    container.mapDrawn = new Map();
    mapGroup.addChild(overlayLayer);

    const ws = connectMapWebSocket(container, 0);

    // Aborted on cleanup, to drop the listeners the interactions put on the window
    const listeners = new AbortController();
    setupInteractions(viewer, container, listeners.signal);
    const resizeObserver = new ResizeObserver(() => resizeMap(container));
    resizeObserver.observe(container);

    // Register in the connection registry
    mapConnections.set(topicName, {
        ws: ws,
        resizeObserver: resizeObserver,
        listeners: listeners,
        viewer: viewer,
        reconnectTimer: null,
    });
}


/**
 * Reads the occupancy data of a grid (a byte a cell, row-major from the map's
 * bottom row) into the levels of its pyramid: each { cells, width, height },
 * the cells ranked as MAP_SHADES has them. Level 0 has the grid's own
 * resolution and each next level half of the one before, down to a single
 * texel, so that any zoom has a level to draw from.
 */
function decodeGridLevels(data, width, height) {
    let cells = new Uint8Array(width * height);
    for (let i = 0; i < cells.length; i++) {
        // 100 is occupied, 0 is free, the rest unknown
        const value = data[i];
        cells[i] = value === 100 ? 2 : (value === 0 ? 1 : 0);
    }
    const levels = [{ cells: cells, width: width, height: height }];
    while (width > 1 || height > 1) {
        const pooledWidth = Math.ceil(width / 2);
        const pooledHeight = Math.ceil(height / 2);
        const pooled = new Uint8Array(pooledWidth * pooledHeight);
        for (let y = 0; y < height; y++) {
            const row = y * width;
            const pooledRow = (y >> 1) * pooledWidth;
            for (let x = 0; x < width; x++) {
                const rank = cells[row + x];
                if (rank > pooled[pooledRow + (x >> 1)]) pooled[pooledRow + (x >> 1)] = rank;
            }
        }
        levels.push({ cells: pooled, width: pooledWidth, height: pooledHeight });
        cells = pooled;
        width = pooledWidth;
        height = pooledHeight;
    }
    return levels;
}


/**
 * Paints one tile of a pyramid level, as a bitmap for the grid layer.
 */
function paintGridTile(level, col, row) {
    const left = col * MAP_TILE_SIZE;
    const top = row * MAP_TILE_SIZE;
    // A texel more than its share where there is one: neighbours overlap,
    // and no seam shows between them at any zoom
    const width = Math.min(MAP_TILE_SIZE + 1, level.width - left);
    const height = Math.min(MAP_TILE_SIZE + 1, level.height - top);

    const canvas = document.createElement('canvas');
    canvas.width = width;
    canvas.height = height;
    const ctx = canvas.getContext('2d');
    const image = ctx.createImageData(width, height);
    const pixels = new Uint32Array(image.data.buffer);
    for (let y = 0; y < height; y++) {
        // The image's rows run down, the grid's run up
        const cellsRow = (level.height - 1 - (top + y)) * level.width + left;
        const pixelsRow = y * width;
        for (let x = 0; x < width; x++) {
            pixels[pixelsRow + x] = MAP_SHADES[level.cells[cellsRow + x]];
        }
    }
    ctx.putImageData(image, 0, 0);
    return new createjs.Bitmap(canvas);
}


/**
 * The box around the corners of a rectangle, once `transform` has taken each
 * of them to another space (the canvas, the grid...).
 */
function cornersBox(x, y, width, height, transform) {
    const corners = [[x, y], [x + width, y], [x, y + height], [x + width, y + height]]
        .map(([cornerX, cornerY]) => transform(cornerX, cornerY));
    const xs = corners.map(c => c.x);
    const ys = corners.map(c => c.y);
    return {
        left: Math.min(...xs), top: Math.min(...ys),
        right: Math.max(...xs), bottom: Math.max(...ys),
    };
}


/**
 * Puts on the grid layer the tiles the view needs: those in sight, from the
 * coarsest level whose texels are no smaller than a screen pixel.
 */
function layGridTiles(container) {
    const { layer, levels, tiles } = container.mapGrid;
    layer.removeAllChildren();
    if (!levels) return;

    // Screen pixels to a cell, whatever scales the stage and its groups carry
    const toCanvas = layer.getConcatenatedMatrix();
    const pixelsPerCell = Math.hypot(toCanvas.a, toCanvas.b);
    const index = Math.min(
        levels.length - 1, Math.max(0, Math.ceil(-Math.log2(pixelsPerCell)))
    );
    const level = levels[index];
    const cellsPerTexel = 2 ** index;
    // Levels are pooled from the grid's first row, the image's bottom one: a
    // level whose height is not a whole number of texels starts above the image
    const levelTop = levels[0].height - level.height * cellsPerTexel;

    // The view in cells, and the tiles of the level it takes in
    const canvas = container.mapViewer.scene.canvas;
    const toCells = toCanvas.clone().invert();
    const view = cornersBox(0, 0, canvas.width, canvas.height, (x, y) => toCells.transformPoint(x, y));
    const tileCells = MAP_TILE_SIZE * cellsPerTexel; // cells on a tile's side
    const firstCol = Math.max(0, Math.floor(view.left / tileCells));
    const lastCol = Math.min(Math.ceil(level.width / MAP_TILE_SIZE) - 1, Math.floor(view.right / tileCells));
    const firstRow = Math.max(0, Math.floor((view.top - levelTop) / tileCells));
    const lastRow = Math.min(Math.ceil(level.height / MAP_TILE_SIZE) - 1, Math.floor((view.bottom - levelTop) / tileCells));

    for (let row = firstRow; row <= lastRow; row++) {
        for (let col = firstCol; col <= lastCol; col++) {
            const key = `${index}/${col}/${row}`;
            let tile = tiles.get(key);
            if (tile) {
                tiles.delete(key);
            } else {
                tile = paintGridTile(level, col, row);
                tile.x = col * tileCells;
                tile.y = levelTop + row * tileCells;
                tile.scaleX = cellsPerTexel;
                tile.scaleY = cellsPerTexel;
            }
            tiles.set(key, tile); // the last used are the last listed
            layer.addChild(tile);
        }
    }

    // Forget the tiles that went unused the longest
    for (const key of tiles.keys()) {
        if (tiles.size <= MAP_TILE_LIMIT) break;
        tiles.delete(key);
    }
}


/**
 * Asks for the map to be drawn again. Whatever changes what it shows calls 
 * this, and the calls made within one frame end in one drawing.
 *
 * As little of the canvas as possible is painted. Given the marker that 
 * changed, only the area it left and the one it takes.
 */
function redrawMap(container, marker) {
    const change = pendingMapChange(container);
    if (marker && marker.getBounds()) change.markers.add(marker);
    else change.all = true;
}


/**
 * Moves the view by whole canvas pixels. What is drawn is moved with it, and
 * only the strips that come into view are painted.
 */
function panMap(container, dx, dy) {
    const scene = container.mapViewer.scene;
    scene.x += dx;
    scene.y += dy;
    const change = pendingMapChange(container);
    change.dx += dx;
    change.dy += dy;
}


/**
 * What changed on the map since it was last drawn. The first change of a
 * frame books the drawing that ends it.
 */
function pendingMapChange(container) {
    if (!container.mapChange) {
        container.mapChange = { all: false, markers: new Set(), dx: 0, dy: 0 };
        requestAnimationFrame(() => drawMap(container));
    }
    return container.mapChange;
}


/**
 * The area of the canvas a marker covers.
 */
function markerArea(marker) {
    const { x, y, width, height } = marker.getBounds();
    const toCanvas = marker.getConcatenatedMatrix();
    const box = cornersBox(x, y, width, height, (cornerX, cornerY) => toCanvas.transformPoint(cornerX, cornerY));
    const left = Math.floor(box.left) - MAP_MARKER_MARGIN;
    const top = Math.floor(box.top) - MAP_MARKER_MARGIN;
    return new createjs.Rectangle(
        left, top,
        Math.ceil(box.right) + MAP_MARKER_MARGIN - left,
        Math.ceil(box.bottom) + MAP_MARKER_MARGIN - top
    );
}


/**
 * Draws what changed since the last frame.
 */
function drawMap(container) {
    const change = container.mapChange;
    container.mapChange = null;
    const stage = container.mapViewer.scene;
    const canvas = stage.canvas;
    const drawn = container.mapDrawn; // marker -> the area it was last drawn in
    const { dx, dy } = change;
    if (change.all || dx || dy) layGridTiles(container);

    if (change.all || Math.abs(dx) >= canvas.width || Math.abs(dy) >= canvas.height) {
        stage.update();
        drawn.clear();
        for (const marker of container.overlayLayer.children) {
            if (marker.getBounds()) drawn.set(marker, markerArea(marker));
        }
        return;
    }

    const areas = [];
    if (dx || dy) {
        // What is drawn moves with the view, which leaves a strip to paint
        // along each side it moved away from
        const ctx = canvas.getContext('2d');
        ctx.setTransform(1, 0, 0, 1, 0, 0);
        ctx.globalCompositeOperation = 'copy';
        ctx.drawImage(canvas, dx, dy);
        ctx.globalCompositeOperation = 'source-over';
        for (const area of drawn.values()) {
            area.x += dx;
            area.y += dy;
        }
        if (dx) {
            areas.push(new createjs.Rectangle(dx > 0 ? 0 : canvas.width + dx, 0, Math.abs(dx), canvas.height));
        }
        if (dy) {
            areas.push(new createjs.Rectangle(0, dy > 0 ? 0 : canvas.height + dy, canvas.width, Math.abs(dy)));
        }
    }
    for (const marker of change.markers) {
        // The area the marker leaves and, unless it was taken off the map,
        // the one it takes
        if (drawn.has(marker)) areas.push(drawn.get(marker));
        drawn.delete(marker);
        if (marker.parent) {
            drawn.set(marker, markerArea(marker));
            areas.push(drawn.get(marker));
        }
    }
    for (const area of areas) {
        stage.drawRect = area;
        stage.update();
    }
    stage.drawRect = null;
}


/**
 * Takes the grid the stream announced. What places it comes in the
 * announcement `g` and is used at once, so that the markers the stream sends
 * next can be placed. Its cells are fetched from the address `g` gives.
 * The stream announces its grid again on every reconnect: nothing is done for
 * the version already taken.
 */
function loadGrid(container, g) {
    const grid = container.mapGrid;
    if (grid.version === g.version) return;
    grid.version = g.version;

    const placed = container.mapInfo; // of the grid on show, if any
    // The nested shape of a ROS OccupancyGrid, which the transforms expect
    container.mapInfo = {
        resolution: g.resolution,
        width: g.width,
        height: g.height,
        origin: {
            position: { x: g.origin_x, y: g.origin_y, z: 0 },
            orientation: {
                x: 0, y: 0,
                z: Math.sin(g.origin_yaw / 2),
                w: Math.cos(g.origin_yaw / 2),
            },
        },
    };
    container.mapHeader = { frame_id: g.frame_id };
    if (!placed || placed.width !== g.width || placed.height !== g.height) {
        // Not the size of the grid on show. Its cells go, and the view is
        // fitted to the new one. Otherwise the view stays where the user put it
        grid.levels = null;
        grid.tiles.clear();
        resizeMap(container);
    }

    fetch(g.cells)
        .then((response) => {
            if (!response.ok) throw new Error(`HTTP ${response.status}`);
            return response.arrayBuffer();
        })
        .then((buffer) => {
            // Another grid was announced while this one was on its way
            if (grid.version !== g.version) return;
            if (buffer.byteLength !== g.width * g.height) {
                throw new Error(`${buffer.byteLength} cells for a ${g.width} x ${g.height} grid`);
            }
            grid.levels = decodeGridLevels(new Uint8Array(buffer), g.width, g.height);
            grid.tiles.clear();
            redrawMap(container);
        })
        .catch((e) => {
            console.error(`[map:${container.id}] Could not load the grid:`, e);
            // Asked for again the next time the stream announces it
            if (grid.version === g.version) grid.version = null;
        });
}


/**
 * Creates (or reconnects) the WebSocket for a map and wires up message handling.
 * On close, automatically retries with exponential backoff.
 */
function connectMapWebSocket(container, attempt) {
    const topicName = container.id;
    const protocol = window.location.protocol === "https:" ? "wss:" : "ws:";
    const wsUrl = `${protocol}//${window.location.host}/api/world/${topicName}`;
    const ws = new WebSocket(wsUrl);
    ws.binaryType = 'arraybuffer';

    ws.onopen = () => {
        console.log(`[map:${topicName}] WebSocket connected`);
        attempt = 0;
    };

    ws.onmessage = (event) => {
        try {
            let msgData;
            if (event.data instanceof ArrayBuffer) {
                const decoder = new TextDecoder("utf-8");
                msgData = JSON.parse(decoder.decode(event.data));
            } else {
                msgData = JSON.parse(event.data);
            }
            // --- Handle Grid ---
            if (msgData.op === 'publish') {
                loadGrid(container, msgData.msg);
                return;
            }
            // A point or path that names a frame other than the map's is not shown
            if (container.mapHeader && (msgData.frame_id != "") && (container.mapHeader.frame_id != msgData.frame_id)) {
                return;
            }
            // --- Handle Points ---
            if (msgData.op === 'overlay') {
                updateMapOverlay(container, msgData.id, {
                    x: msgData.x,
                    y: msgData.y,
                    rotation: msgData.theta
                }, 'red', 'arrow');
            }
            // --- Handle Path ---
            else if (msgData.op === 'path') {
                updateMapPath(container, msgData.id, msgData.points);
            }
        } catch (e) { console.error(e); }
    };

    ws.onerror = (err) => {
        console.error(`[map:${topicName}] WebSocket error:`, err);
    };

    ws.onclose = () => {
        console.warn(`[map:${topicName}] WebSocket closed`);

        // Only reconnect if the element is still in the DOM
        if (attempt < MAX_MAP_RETRIES) {
            const delay = Math.min(1000 * Math.pow(2, attempt), 30000);
            console.log(`[map:${topicName}] Reconnecting in ${delay / 1000}s...`);

            const timer = setTimeout(() => {
                const el = document.getElementById(topicName);
                if (el && el.getAttribute("name") === "map-canvas" && el.mapViewer) {
                    const newWs = connectMapWebSocket(container, attempt + 1);
                    const conn = mapConnections.get(topicName);
                    if (conn) conn.ws = newWs;
                } else {
                    console.log(`[map:${topicName}] Element gone or re-initialized; aborting reconnect.`);
                }
            }, delay);

            const conn = mapConnections.get(topicName);
            if (conn) conn.reconnectTimer = timer;
        } else {
            console.error(`[map:${topicName}] Max reconnect attempts reached`);
        }
    };

    return ws;
}


/**
 * Helper: Safely retrieves the visual settings object for a specific ID on a specific Map.
 */
function getVisualSettings(mapId, objectId) {
    if (mapId && mapInteractionState[mapId] && mapInteractionState[mapId].visuals) {
        return mapInteractionState[mapId].visuals[objectId];
    }
    return null;
}

/**
 * Helper: Gets the color for a map marker object from the saved map settings
 * If the objectId is not found in the settings -> Gets a random color
 */
function getColorForId(mapId, objectId) {
    const settings = getVisualSettings(mapId, objectId);
    // If settings exist, check if we should use the fixed color
    if (settings && settings.color) {
        return settings.color;
    }

    // Fallback: Generate consistent Auto Color from ID
    const palette = [
        '#E83F3F', '#2ECC71', '#3498DB', '#F1C40F', '#9B59B6',
        '#E67E22', '#1ABC9C', '#FF00FF', '#BFFF00', '#FF69B4'
    ];

    let hash = 0;
    for (let i = 0; i < objectId.length; i++) {
        hash = objectId.charCodeAt(i) + ((hash << 5) - hash);
    }
    const index = Math.abs(hash) % palette.length;
    return palette[index];
}


/**
 * Helper: Gets the line style for a path marker on the map
 * Returns: { width: number, dash: Array|null }
 */
function getPathStyleForId(mapId, objectId) {
    const settings = getVisualSettings(mapId, objectId);

    // Default Values
    let width = 3;
    let dash = null; // Solid line

    if (settings) {
        if (settings.width) width = parseInt(settings.width, 10);

        if (settings.style === 'dashed') dash = [10, 5]; // 10px line, 5px gap
        else if (settings.style === 'dots') dash = [2, 4]; // 2px dot, 4px gap
    }

    return { width, dash };
}



/**
 * Updates or Creates a dynamic marker on the map.
 * @param {string} id - Unique ID for this object (e.g., 'robot_pose')
 * @param {object} pose - {x, y, rotation} (Rotation in degrees, optional)
 * @param {string} type - 'circle' or 'arrow'
 */
function updateMapOverlay(container, id, pose, _ignoredColor, type = 'arrow') {
    // Safety Checks
    if (!container.overlayLayer) return;

    // Transform Coordinates
    const pixelCoords = transformRosToGridPixels(container, pose.x, pose.y);
    if (!pixelCoords) return;

    // Calculate Proportional Size
    const info = container.mapInfo;
    let sizePx = 25;

    if (info) {
        const resolution = info.resolution;
        const mapWidthMeters = info.width * resolution;
        const targetSizeMeters = Math.max(mapWidthMeters * 0.02, 0.6);
        sizePx = targetSizeMeters / resolution;
    }

    // --- COLOR & HEADING ---
    // We use container.id (the map topic) to look up the settings
    const assignedColor = getColorForId(container.id, id);

    let showHeading = false;
    let rotationDegrees = 0;

    // Check heading (0 to 2PI):
    // Other values of heading (minus) will be used for point objects i.e. no heading
    if (type === 'arrow' && pose.rotation !== undefined && typeof pose.rotation === 'number') {
        showHeading = true;
        rotationDegrees = pose.rotation * (180 / Math.PI);
    }

    // Get or Create Marker
    if (!container.overlays) container.overlays = {};
    let marker = container.overlays[id];

    if (!marker) {
        marker = new createjs.Shape();
        container.overlayLayer.addChild(marker);
        container.overlays[id] = marker;

        // --- TOOLTIP LOGIC ---
        marker.cursor = "pointer";
        marker.addEventListener("mouseover", (evt) => {
            const tip = document.createElement('div');
            tip.id = `tooltip-${id}`;
            tip.className = 'uk-tooltip uk-active';

            // Get latest pose stored on the marker (prevents stale data)
            const currentPose = marker._rosPose || { x: 0, y: 0 };

            // Format HTML: ID on line 1, Coords on line 2 (small & semi-transparent)
            tip.innerHTML = `
                <div>${id}</div>
                <div style="font-size: 0.85em; opacity: 0.8; font-family: monospace; margin-top: 2px;">
                    (${currentPose.x.toFixed(3)}, ${currentPose.y.toFixed(3)})
                </div>
            `;

            // Styling
            tip.style.position = 'fixed';
            tip.style.zIndex = 10000;
            tip.style.pointerEvents = 'none';
            tip.style.transform = 'translate(-50%, -150%)';
            tip.style.border = `1px solid ${assignedColor}`;
            tip.style.color = assignedColor;
            tip.style.textAlign = 'center'; // Center align the text

            if (evt.nativeEvent) {
                tip.style.left = `${evt.nativeEvent.clientX}px`;
                tip.style.top = `${evt.nativeEvent.clientY}px`;
            }
            document.body.appendChild(tip);
            marker._tooltipElement = tip;
        });

        marker.addEventListener("mousemove", (evt) => {
            if (marker._tooltipElement && evt.nativeEvent) {
                marker._tooltipElement.style.left = `${evt.nativeEvent.clientX}px`;
                marker._tooltipElement.style.top = `${evt.nativeEvent.clientY}px`;
            }
        });

        marker.addEventListener("mouseout", () => {
            if (marker._tooltipElement) {
                marker._tooltipElement.remove();
                marker._tooltipElement = null;
            }
        });
    }

    // We save the pose to the marker object so the tooltip always sees the CURRENT location
    marker._rosPose = pose;

    // Redraw Custom Graphics
    marker.graphics.clear();

    const dotRadius = sizePx * 0.2;

    if (showHeading) {
        // Full Arrow
        const gap = sizePx * 0.15;
        const arrowStart = dotRadius + gap;
        const arrowLength = sizePx * 0.6;
        const arrowWidth = sizePx * 0.5;

        marker.graphics
            .beginFill(assignedColor)
            .drawCircle(0, 0, dotRadius)
            .endStroke();

        marker.graphics
            .beginFill(assignedColor)
            .moveTo(arrowStart, -arrowWidth / 2)
            .lineTo(arrowStart + arrowLength, 0)
            .lineTo(arrowStart, arrowWidth / 2)
            .lineTo(arrowStart + (arrowLength * 0.25), 0)
            .closePath();

        marker.shadow = new createjs.Shadow("rgba(0,0,0,0.4)", 1, 1, 3);
        // APPLY ROTATION
        marker.rotation = -rotationDegrees;

    } else {
        // Point Only
        marker.graphics
            .beginFill(assignedColor)
            .drawCircle(0, 0, dotRadius)
            .endStroke();

        marker.shadow = new createjs.Shadow("rgba(0,0,0,0.2)", 1, 1, 2);
        marker.rotation = 0;
    }

    // Update Position
    marker.x = pixelCoords.x;
    marker.y = pixelCoords.y;

    marker.visible = true;
    // Whichever way it points, the marker stays within its size of its centre
    marker.setBounds(-sizePx, -sizePx, 2 * sizePx, 2 * sizePx);
    redrawMap(container, marker);
}


/**
 * Helper: Renders a path (trajectory) on the map efficiently.
 * Expects 'points' to be a flat array [x1, y1, x2, y2, ...]
 */
function updateMapPath(container, id, points) {
    // Safety Checks
    if (!container.overlayLayer) return;
    if (!points || points.length < 4) return; // Need at least 2 points (4 coords) to draw a line

    // --- FETCH STYLES ---
    const assignedColor = getColorForId(container.id, id);
    const styleSettings = getPathStyleForId(container.id, id)

    // Get or Create Path Shape
    if (!container.paths) container.paths = {};
    let pathShape = container.paths[id];

    if (!pathShape) {
        pathShape = new createjs.Shape();

        // Add to overlay layer (Draw paths below markers?)
        // If you want paths BELOW the robot marker, use 'addChildAt(pathShape, 0)'
        container.overlayLayer.addChildAt(pathShape, 0);
        container.paths[id] = pathShape;
    }

    // Clear old graphics
    pathShape.graphics.clear();

    // Calculate Stroke Width (Meters -> Pixels)
    const info = container.mapInfo;
    let strokeWidthPx = 2;
    if (info) {
        // Map user setting (1-10) to physical size (e.g. 5cm to 50cm)
        // Default (3) becomes ~15cm wide
        const baseMeters = styleSettings.width * 0.05;
        strokeWidthPx = Math.max(baseMeters / info.resolution, 1);
    }

    // Apply Styles
    pathShape.graphics.setStrokeStyle(strokeWidthPx, "round", "round");

    // Apply Dash Pattern
    if (styleSettings.dash) {
        // Scale dashes by stroke width for consistent look
        const scaledDash = styleSettings.dash.map(x => x * strokeWidthPx);
        pathShape.graphics.setStrokeDash(scaledDash);
    } else {
        pathShape.graphics.setStrokeDash(null);
    }

    // Start Drawing
    pathShape.graphics.beginStroke(assignedColor);


    // Loop through points and convert to Grid Pixels

    // Transform First Point
    let p0 = transformRosToGridPixels(container, points[0], points[1]);
    if (!p0) return; // Map info likely missing

    pathShape.graphics.moveTo(p0.x, p0.y);
    let left = p0.x, right = p0.x, top = p0.y, bottom = p0.y;

    for (let i = 2; i < points.length; i += 2) {
        const rosX = points[i];
        const rosY = points[i + 1];

        // calling the helper is cleaner and usually fast enough for <1000 points.
        const px = transformRosToGridPixels(container, rosX, rosY);

        if (px) {
            pathShape.graphics.lineTo(px.x, px.y);
            left = Math.min(left, px.x);
            right = Math.max(right, px.x);
            top = Math.min(top, px.y);
            bottom = Math.max(bottom, px.y);
        }
    }

    pathShape.graphics.endStroke();

    pathShape.visible = true;
    pathShape.setBounds(
        left - strokeWidthPx, top - strokeWidthPx,
        right - left + 2 * strokeWidthPx, bottom - top + 2 * strokeWidthPx
    );
    redrawMap(container, pathShape);
}


/**
 * Coordinate Transformation Logic
 * Uses EaselJS built-in matrix math to convert Screen -> Grid Pixels -> ROS
 */
function transformScreenToRos(container, screenX, screenY) {
    // Convert Screen (Logical) to Canvas (Physical) coordinates
    // We must match the physical resolution used in resizeViewer
    const dpr = window.devicePixelRatio || 1;
    const physX = screenX * dpr;
    const physY = screenY * dpr;

    // Use EaselJS to transform from Canvas space -> Local Grid Image space
    // This automatically handles the Viewer Zoom, Scene Pan, Grid Rotation,
    // Grid Centering offsets (x/y), and Registration Points (regX/regY).
    const localPt = container.mapGrid.layer.globalToLocal(physX, physY);

    // localPt.x and localPt.y are now the pixel coordinates on the original map image
    const imageX = localPt.x;
    const imageY = localPt.y;

    // Convert Grid Pixels -> ROS Coordinates
    const info = container.mapInfo;

    if (!info) {
        console.warn("[Map] Metadata missing.");
        return null;
    }

    const res = info.resolution;
    const originX = info.origin.position.x;
    const originY = info.origin.position.y;
    const mapHeight = info.height;

    // ROS Map Standard: (0,0) is bottom-left. Image: (0,0) is top-left.
    // Invert Y axis to match ROS convention
    const rosX = (imageX * res) + originX;
    const rosY = ((mapHeight - imageY) * res) + originY;

    return { x: rosX, y: rosY, z: 0.0 };
}

/**
 * Transforms Real-World ROS coordinates (Meters) -> Map Image Pixels
 * Used to place overlays (robots, paths) on the map.
 */
function transformRosToGridPixels(container, rosX, rosY) {
    const info = container.mapInfo;
    if (!info) return null;

    const res = info.resolution;
    const originX = info.origin.position.x;
    const originY = info.origin.position.y;
    const mapHeight = info.height; // Height in pixels

    // Calculate X (Standard: Left to Right)
    const x = (rosX - originX) / res;

    // Calculate Y (Inverted: Map Bottom is Image Bottom)
    // ROS Origin (ymin) corresponds to Image Bottom (y = height)
    // ROS Max (ymax) corresponds to Image Top (y = 0)
    const y = mapHeight - ((rosY - originY) / res);

    return { x: x, y: y };
}

/**
 * Apply Zoom helper
 * @param {Object} center - {x, y} in screen coordinates (optional)
 */
function applyZoom(viewer, factor, center) {
    const scene = viewer.scene;
    // Without a point to zoom towards, the centre of the view
    if (!center) center = { x: viewer.width / 2, y: viewer.height / 2 };

    const newScale = scene.scaleX * factor;
    const localX = (center.x - scene.x) / scene.scaleX;
    const localY = (center.y - scene.y) / scene.scaleY;

    scene.scaleX = newScale;
    scene.scaleY = newScale;

    scene.x = center.x - localX * newScale;
    scene.y = center.y - localY * newScale;
}

/**
 * Helper method to publish a clicked point on a map canvas
 */
function notifyMapPublishError(topic, detail) {
    // Surface publish failures in the UI
    const message = `Failed to publish map point to '${topic}': ${detail}`;
    if (typeof UIkit !== 'undefined') {
        UIkit.notification({
            message: `<span uk-icon='icon: warning'></span> ${message}`,
            status: 'danger',
            pos: 'top-center',
            timeout: 6000
        });
    } else {
        console.error(message);
    }
}

function clickedPoseCovariance() {
    // A click gives no uncertainty, and zeros would claim total certainty.
    // Uses the RViz '2D Pose Estimate' defaults: 0.25 on x and y, and
    // 0.06853891945200942 (about (pi/12)^2) on yaw, row-major 6x6 over
    // (x, y, z, roll, pitch, yaw)
    const covariance = new Array(36).fill(0.0);
    covariance[0] = 0.25;
    covariance[7] = 0.25;
    covariance[35] = 0.06853891945200942;
    return covariance;
}

function publishPoint(container, targetTopic, rosPoint, msgType, yaw = null) {
    // Build the schema-shaped body the /api/inputs contract expects
    // then POST it like any third-party client.
    // `yaw` (radians, in the map frame) orients a pose; without one it faces +x
    const pos = { x: rosPoint.x, y: rosPoint.y, z: rosPoint.z };
    const orientation = (yaw === null)
        ? { x: 0.0, y: 0.0, z: 0.0, w: 1.0 }
        : { x: 0.0, y: 0.0, z: Math.sin(yaw / 2), w: Math.cos(yaw / 2) };
    // Stamped messages carry the map's frame (the clicked coordinates are in
    // it); the server fills the timestamp on publish.
    const header = { frame_id: (container.mapHeader && container.mapHeader.frame_id) || '' };
    let body;
    if (msgType === 'Point') {
        body = pos;
    } else if (msgType === 'PointStamped') {
        body = { header: header, point: pos };
    } else if (msgType === 'Pose' || msgType === 'PoseStamped') {
        const pose = { position: pos, orientation: orientation };
        body = (msgType === 'Pose') ? pose : { header: header, pose: pose };
    } else if (msgType === 'PoseWithCovariance' || msgType === 'PoseWithCovarianceStamped') {
        const pose = { position: pos, orientation: orientation };
        const withCovariance = { pose: pose, covariance: clickedPoseCovariance() };
        body = (msgType === 'PoseWithCovariance')
            ? withCovariance
            : { header: header, pose: withCovariance };
    } else {
        console.warn(`Cannot publish point: unsupported type ${msgType}`);
        return;
    }

    fetch(`/api/inputs/${targetTopic}`, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
    })
        .then(async (r) => {
            if (r.ok) {
                console.log(`Published [${msgType}] to [${targetTopic}]`, body);
                return;
            }
            let detail = `HTTP ${r.status}`;
            try {
                detail = (await r.json()).error || detail;
            } catch (e) { /* keep the status text */ }
            notifyMapPublishError(targetTopic, detail);
        })
        .catch((e) => notifyMapPublishError(targetTopic, e.message || 'network error'));
};


// Pose-like targets take a heading: pressed for the position, dragged and
// released for the direction, as RViz's '2D Pose Estimate'. Points publish on
// the press
const POSE_TYPES = new Set([
    'Pose', 'PoseStamped', 'PoseWithCovariance', 'PoseWithCovarianceStamped'
]);
// A release closer than this to the press (screen pixels) is a click, not a
// drag, and publishes the pose facing +x
const POSE_DRAG_MIN_PX = 5;
const POSE_DRAG_COLOR = '#e53935';

function readPublishTarget(container, state) {
    // Standard button reads the settings dropdown LIVE so the latest selection
    // always wins. Custom buttons keep their fixed data-attribute target.
    if (state.btn && state.btn.id === `${container.topicName}-publish-btn`) {
        const form = document.getElementById(`${container.topicName}-settings-form`);
        return form ? readClickedPointTarget(form) : null;
    }
    if (state.btn && state[state.btn.id]) return state[state.btn.id];
    return null;
}

function drawPoseDragArrow(container, arrow, start, end) {
    // Drawn in map image pixels on the overlay layer, so it pans, zooms and
    // rotates with the map
    const from = transformRosToGridPixels(container, start.x, start.y);
    const to = transformRosToGridPixels(container, end.x, end.y);
    if (!from || !to) return;
    const res = container.mapInfo.resolution;
    const width = Math.max(0.05 / res, 1);
    const head = Math.max(0.3 / res, 6);
    const angle = Math.atan2(to.y - from.y, to.x - from.x);

    arrow.graphics.clear()
        .setStrokeStyle(width, 'round', 'round')
        .beginStroke(POSE_DRAG_COLOR)
        .moveTo(from.x, from.y)
        .lineTo(to.x, to.y)
        .endStroke()
        .beginFill(POSE_DRAG_COLOR)
        .drawCircle(from.x, from.y, width * 2)
        .moveTo(to.x, to.y)
        .lineTo(to.x - head * Math.cos(angle - Math.PI / 6), to.y - head * Math.sin(angle - Math.PI / 6))
        .lineTo(to.x - head * Math.cos(angle + Math.PI / 6), to.y - head * Math.sin(angle + Math.PI / 6))
        .closePath()
        .endFill();
    const reach = head + 2 * width;
    arrow.setBounds(
        Math.min(from.x, to.x) - reach, Math.min(from.y, to.y) - reach,
        Math.abs(to.x - from.x) + 2 * reach, Math.abs(to.y - from.y) + 2 * reach
    );
    redrawMap(container, arrow);
}

function setupInteractions(viewer, container, signal) {
    const canvas = viewer.scene.canvas;
    if (!canvas) return;

    let isDragging = false;
    let lastX, lastY;
    // A pose being placed: { target, start, startX, startY, arrow, state }
    let poseDrag = null;

    const rosPointAt = (event) => {
        const rect = canvas.getBoundingClientRect();
        return transformScreenToRos(container, event.clientX - rect.left, event.clientY - rect.top);
    };

    const endPoseDrag = () => {
        if (poseDrag.arrow) {
            container.overlayLayer.removeChild(poseDrag.arrow);
            redrawMap(container, poseDrag.arrow);
        }
        const state = poseDrag.state;
        poseDrag = null;
        togglePublishPoint(state.btn);
    };

    // Escape drops a pose being placed, without publishing it
    window.addEventListener('keydown', (event) => {
        if (poseDrag && event.key === 'Escape') endPoseDrag();
    }, { signal: signal });

    // --- MOUSE DOWN (No Changes needed here) ---
    canvas.addEventListener('mousedown', (event) => {
        let topicName = container.topicName;
        const state = mapInteractionState[topicName];

        // ... PUBLISH POINT LOGIC ...
        if (state && state.isPublishing && event.button === 0) {
            event.preventDefault();
            const rosPoint = rosPointAt(event);
            const target = rosPoint ? readPublishTarget(container, state) : null;
            if (rosPoint && !target) {
                notifyMapPublishError(topicName, 'no target topic selected in map settings');
            }
            if (target && POSE_TYPES.has(target.type)) {
                // The heading comes from the drag, so publish on release
                const arrow = new createjs.Shape();
                container.overlayLayer.addChild(arrow);
                poseDrag = {
                    target: target,
                    start: rosPoint,
                    startX: event.clientX,
                    startY: event.clientY,
                    arrow: arrow,
                    state: state,
                };
                return;
            }
            if (target) {
                publishPoint(container, target.topic, rosPoint, target.type);
            }
            togglePublishPoint(state.btn);
            return;
        }

        // --- PAN LOGIC ---
        if (event.button === 0 || event.button === 1) {
            isDragging = true;
            const dpr = window.devicePixelRatio || 1;
            lastX = Math.round(event.clientX * dpr);
            lastY = Math.round(event.clientY * dpr);
            canvas.style.cursor = 'grabbing';
            event.preventDefault();
        }
    });

    // --- MOUSE MOVE (No Changes needed here) ---
    window.addEventListener('mousemove', (event) => {
        if (poseDrag) {
            const end = rosPointAt(event);
            if (end) drawPoseDragArrow(container, poseDrag.arrow, poseDrag.start, end);
            return;
        }
        if (!isDragging) return;
        const dpr = window.devicePixelRatio || 1;
        const x = Math.round(event.clientX * dpr);
        const y = Math.round(event.clientY * dpr);
        panMap(container, x - lastX, y - lastY);
        lastX = x;
        lastY = y;
    }, { signal: signal });

    // --- MOUSE UP (UPDATED) ---
    window.addEventListener('mouseup', (event) => {
        if (poseDrag) {
            const { target, start, startX, startY } = poseDrag;
            const moved = Math.hypot(event.clientX - startX, event.clientY - startY);
            const end = rosPointAt(event);
            // Measured in the map frame, so a rotated or flipped view is
            // already accounted for
            const yaw = (end && moved >= POSE_DRAG_MIN_PX)
                ? Math.atan2(end.y - start.y, end.x - start.x)
                : null;
            publishPoint(container, target.topic, start, target.type, yaw);
            endPoseDrag();
            return;
        }
        if (isDragging) {
            isDragging = false;

            // Check if we are in publishing mode before resetting cursor
            let topicName = container.topicName;
            const state = mapInteractionState[topicName];

            if (state && state.isPublishing) {
                canvas.style.cursor = 'crosshair';
            } else {
                canvas.style.cursor = 'default';
            }
        }
    }, { signal: signal });

    // --- ZOOM (No Changes needed here) ---
    canvas.addEventListener('wheel', (event) => {
        const isFullscreen = container.closest('.fullscreen-overlay') !== null;
        if (!isFullscreen) return;
        event.preventDefault();
        event.stopPropagation();
        const zoomFactor = event.deltaY < 0 ? 1.1 : 0.9;
        const rect = canvas.getBoundingClientRect();
        const dpr = window.devicePixelRatio || 1;
        const mouseX = (event.clientX - rect.left) * dpr;
        const mouseY = (event.clientY - rect.top) * dpr;
        applyZoom(viewer, zoomFactor, { x: mouseX, y: mouseY });
        redrawMap(container);
    }, { passive: false });
}


/**
 * Helper to manually resize the map canvas
 */
function resizeViewer(viewer, logicalWidth, logicalHeight) {
    const canvas = viewer.scene.canvas;
    const dpr = window.devicePixelRatio || 1;

    // Set the "Physical" size (buffer size)
    const physicalWidth = Math.floor(logicalWidth * dpr);
    const physicalHeight = Math.floor(logicalHeight * dpr);

    canvas.width = physicalWidth;
    canvas.height = physicalHeight;
    viewer.width = physicalWidth;
    viewer.height = physicalHeight;

    // Force the "Logical" size via CSS (how big it looks on screen)
    canvas.style.width = `${logicalWidth}px`;
    canvas.style.height = `${logicalHeight}px`;

    // Ensure smoothing is disabled for 2D maps after resize
    const ctx = canvas.getContext("2d");
    if (ctx) ctx.imageSmoothingEnabled = false;
}

function resizeMap(container) {
    if (!container || !container.mapViewer) return;

    const viewer = container.mapViewer;
    const mapGroup = container.mapGroup;
    const mapInfo = container.mapInfo; // USE SAVED METADATA
    const MAP_ROTATION = -90;

    setTimeout(() => {
        // The card goes fullscreen, not the map in it
        const fullscreenCard = container.closest('.fullscreen-overlay');
        if (fullscreenCard) {
            // The map takes the height the window has left under its top
            // edge, less the padding of what wraps it in the card
            let below = 0;
            for (let el = container.parentElement; ; el = el.parentElement) {
                const style = getComputedStyle(el);
                below += parseFloat(style.paddingBottom) + parseFloat(style.borderBottomWidth);
                if (el === fullscreenCard) break;
            }
            const top = container.getBoundingClientRect().top
                - fullscreenCard.getBoundingClientRect().top + fullscreenCard.scrollTop;
            container.style.height = `${Math.max(fullscreenCard.clientHeight - top - below, 1)}px`;
        }

        const logicalWidth = container.clientWidth;
        const logicalHeight = container.clientHeight;
        if (logicalWidth === 0 || logicalHeight === 0) return;

        resizeViewer(viewer, logicalWidth, logicalHeight);

        // We need the map metadata to align correctly
        if (mapInfo) {
            const mapWidth = mapInfo.width;
            const mapHeight = mapInfo.height;

            // Align mapGroup Center
            mapGroup.regX = mapWidth / 2;
            mapGroup.regY = mapHeight / 2;
            mapGroup.rotation = MAP_ROTATION;
            mapGroup.x = mapWidth / 2;
            mapGroup.y = mapHeight / 2;

            // Zoom Logic (Using group bounds)
            // The group is turned a quarter about its centre, so the box
            // around it has the map's sides swapped
            const bounds = {
                x: (mapWidth - mapHeight) / 2,
                y: (mapHeight - mapWidth) / 2,
                width: mapHeight,
                height: mapWidth,
            };

            const canvasPhysWidth = viewer.width;
            const canvasPhysHeight = viewer.height;

            let zoom;
            if (fullscreenCard) {
                zoom = Math.min(canvasPhysWidth / bounds.width, canvasPhysHeight / bounds.height);
            } else {
                // Calculate height to fit aspect ratio
                const mapAspectRatio = bounds.width / bounds.height;
                const newLogicalHeight = logicalWidth / mapAspectRatio;
                container.style.height = `${newLogicalHeight}px`;
                resizeViewer(viewer, logicalWidth, newLogicalHeight);

                // Recalculate physical width after resize
                zoom = viewer.width / bounds.width;
            }

            // Apply Zoom & Pan
            viewer.scene.scaleX = zoom;
            viewer.scene.scaleY = zoom;
            viewer.scene.x = (viewer.width - (bounds.width * zoom)) / 2 - (bounds.x * zoom);
            viewer.scene.y = (viewer.height - (bounds.height * zoom)) / 2 - (bounds.y * zoom);
        }

        // Resizing the canvas cleared it
        redrawMap(container);
    }, 50);
}
