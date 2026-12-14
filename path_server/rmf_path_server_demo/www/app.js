// Copyright 2026 Open Source Robotics Foundation
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// RMF Path Server Demo Application Logic - SSE/REST Edition

// State variables
let isConnected = false;
let config = {
  default_radius: 0.49,
  use_destination_server: false,
  site_file: '',
  docks: [],
  lanes: [],
  locations: []
};
let robots = [];
let reservationConfig = null;
let selectedRobotName = null;
let interactionMode = 'normal'; // 'normal', 'add-robot', 'set-goal'
let systemMode = 'setup'; // 'setup', 'live'
let pendingGoalReset = false;
let pendingPassTrigger = false;
let pendingProcessPassTrigger = false;
let eventSource = null;
let mouseX = 0;
let mouseY = 0;
let hoveredRobotName = null;
let mapData = null;
let mapFitted = false;

// Canvas config
const canvas = document.getElementById('grid-canvas');
const ctx = canvas.getContext('2d');
// View transform: `scale` px per meter, and (centerX, centerY) the pixel
// location of world origin (0, 0). These start at a sensible default and are
// recomputed by fitViewToConfig() so a loaded reservation config fills the view.
const DEFAULT_SCALE = 25; // pixels per meter
const SNAP_M = 1; // robot placement resolution, in meters (see toGrid)
let scale = DEFAULT_SCALE;
let centerX = canvas.width / 2;
let centerY = canvas.height / 2;
const REGION_HINT_POINT = 1;
const REGION_HINT_AXIS_ALIGNED_RECTANGLE = 2;

// Color palette for robots
const robotColors = [
  '#00f0ff', // Neon Blue
  '#b026ff', // Neon Purple
  '#ff9900', // Neon Orange
  '#00ff87', // Neon Green
  '#ff005b', // Neon Pink
  '#ffea00', // Neon Yellow
];

// Initialize Server-Sent Events connection
function initSSE() {
  const statusIcon = document.querySelector('#connection-status .status-icon');
  const statusText = document.getElementById('status-text');

  statusText.textContent = 'Connecting...';
  statusIcon.className = 'fa-solid fa-circle-dot status-icon offline';

  eventSource = new EventSource('/stream');

  eventSource.onopen = () => {
    isConnected = true;
    statusText.textContent = 'Connected';
    statusIcon.className = 'fa-solid fa-circle-dot status-icon online';
    console.log('Connected to SSE stream successfully.');
    fetch('/config')
      .then(r => r.json())
      .then(data => {
        if (data && typeof data === 'object') {
          Object.assign(config, data);
        }
      })
      .catch(() => {});
    fetch('/map')
      .then(r => r.json())
      .then(data => {
        if (data && data.info && data.data) {
          mapData = data;
          fitViewToConfig();
          mapFitted = true;
        }
      })
      .catch(() => {});
    updateRobotListUI();
  };

  eventSource.onerror = (error) => {
    isConnected = false;
    statusText.textContent = 'Disconnected';
    statusIcon.className = 'fa-solid fa-circle-dot status-icon offline';
    console.error('SSE stream connection failed or lost. Retrying...');
    updateRobotListUI();
  };

  eventSource.onmessage = (event) => {
    try {
      const msg = JSON.parse(event.data);
      if (msg.type === 'reservation_config') {
        reservationConfig = msg;
        fitViewToConfig();
        console.log(`Received reservation config: ${msg.safe_sets.length} safe set(s), ${msg.parking_spots.length} parking spot(s).`);
      } else if (msg.type === 'map') {
        const mapChanged = !mapData || mapData.info.width !== msg.info.width || mapData.info.height !== msg.info.height;
        mapData = msg;
        if (mapChanged || !mapFitted) {
          fitViewToConfig();
          mapFitted = true;
        }
        console.log(`Received map: ${msg.info.width}x${msg.info.height} @ ${msg.info.resolution}m/px`);
      } else if (msg.type === 'odom') {
        const r = robots.find(robot => robot.name === msg.name);
        if (r) {
          r.current_x = msg.x;
          r.current_y = msg.y;

          // Update status based on destination progress
          const isProcessRunning = r.active_process && r.active_process.status === 1;
          if (!isProcessRunning && r.goal_x !== null && r.goal_y !== null) {
            const dist = Math.hypot(r.current_x - r.goal_x, r.current_y - r.goal_y);
            if (dist < 0.2) {
              r.status = 'Reached';
            } else if (systemMode === 'live' && (r.status === 'Pending' || r.status === 'Planning')) {
              r.status = 'Moving';
            }
          }

          if (pendingPassTrigger && msg.name === 'robot_1' && msg.y >= 1.15 && msg.y <= 1.85) {
            pendingPassTrigger = false;
            const r2 = robots.find(bot => bot.name === 'robot_2');
            if (r2) {
              r2.goal_x = 1;
              r2.goal_y = 1;
              r2.goals = [{ x: 1, y: 1 }];
              r2.status = 'Planning';
              sendGoalRequest(r2);
              showInstruction(
                `robot_1 mid-docking at (-1.0, ${msg.y.toFixed(2)}) — triggered passing goal (1, 1) for robot_2!`
              );
            }
          }
          updateRobotListUI();
        }
      } else if (msg.type === 'plan') {
        const r = robots.find(robot => robot.name === msg.name);
        if (r) {
          r.waypoints = msg.waypoints;
          r.plan_version = msg.plan_version !== undefined ? msg.plan_version : 0;
          r.plan_count = (r.plan_count || 0) + 1;
          console.log(
            `Received plan v${r.plan_version} for ${msg.name} with ${msg.waypoints.length} waypoints.`
          );
          updateRobotListUI();
        }
      } else if (msg.type === 'progress') {
        const r = robots.find(robot => robot.name === msg.name);
        if (r) {
          r.progress = msg.progress;
        }
      } else if (msg.type === 'process') {
        const r = robots.find(robot => robot.name === msg.name);
        if (r) {
          r.active_process = {
            ...(r.active_process || {}),
            plan_version: msg.plan_version,
            waypoint_id: msg.waypoint_id,
            phase: msg.phase,
            process: msg.process,
          };
          updateRobotListUI();
        }
      } else if (msg.type === 'process_progress') {
        const r = robots.find(robot => robot.name === msg.name);
        if (r) {
          const prevProcess = (r.active_process && r.active_process.process) || '';
          r.active_process = {
            plan_version: msg.plan_version,
            waypoint_id: msg.waypoint_id,
            phase: msg.phase,
            status: msg.status,
            error: msg.error,
            process: prevProcess,
          };
          const phaseLabel = msg.phase === 1 ? 'Arr' : 'Dep';
          if (msg.status === 1) {
            r.status = `Process (${phaseLabel})`;
            if (pendingProcessPassTrigger && msg.name === 'robot_1') {
              pendingProcessPassTrigger = false;
              const r2 = robots.find(bot => bot.name === 'robot_2');
              if (r2) {
                r2.goal_x = 3;
                r2.goal_y = 0;
                r2.goals = [{ x: 3, y: 0 }];
                r2.arrival_process = '';
                r2.departure_process = '';
                r2.status = 'Planning';
                sendGoalRequest(r2);
                showInstruction(
                  `robot_1 executing ${phaseLabel} process (${prevProcess || 'wait'}) at (1, 0) [replan blocked!] — dispatched robot_2 to (3, 0) around robot_1!`
                );
              }
            }
          } else if (msg.status === 2) {
            if (r.goal_x !== null && r.goal_y !== null) {
              const dist = Math.hypot(r.current_x - r.goal_x, r.current_y - r.goal_y);
              r.status = dist < 0.2 ? 'Reached' : 'Moving';
            }
          } else if (msg.status === 3) {
            r.status = 'Process Failed';
            r.errorMessage = msg.error || 'Process failed';
          }
          updateRobotListUI();
        }
      } else if (msg.type === 'active_destination') {
        const r = robots.find(robot => robot.name === msg.name);
        if (r) {
          r.active_goal_x = msg.x;
          r.active_goal_y = msg.y;
          r.goal_x = msg.x;
          r.goal_y = msg.y;
          // A destination was granted; clear any prior rejection.
          if (r.status === 'Unreachable') r.status = 'Planning';
          r.errorMessage = null;
          updateRobotListUI();
        }
      } else if (msg.type === 'destination_error') {
        const r = robots.find(robot => robot.name === msg.name);
        if (r) {
          // The destination server rejected this robot's goal (e.g. outside the
          // safe sets), so it would otherwise sit in "Planning" forever.
          r.status = 'Unreachable';
          r.errorMessage = msg.message;
          console.warn(`Destination rejected for ${msg.name}: ${msg.message}`);
          updateRobotListUI();
        }
      }
    } catch (e) {
      // Ignore keepalive or parse errors
    }
  };
}

// Coordinate mapping helpers
function toGrid(px, py) {
  const rawX = (px - centerX) / scale;
  const rawY = (centerY - py) / scale;

  // Snap to the nearest navgraph location or lane endpoint when clicking near one
  if (config) {
    let bestDist = 0.6;
    let bestPt = null;
    const consider = (x, y) => {
      const d = Math.hypot(rawX - x, rawY - y);
      if (d < bestDist) {
        bestDist = d;
        bestPt = { x, y };
      }
    };
    if (Array.isArray(config.locations)) {
      config.locations.forEach(loc => consider(loc.x, loc.y));
    }
    if (Array.isArray(config.docks)) {
      config.docks.forEach(dock => consider(dock.x, dock.y));
    }
    if (Array.isArray(config.lanes)) {
      config.lanes.forEach(lane => {
        consider(lane.x1, lane.y1);
        consider(lane.x2, lane.y2);
      });
    }
    if (bestPt) {
      return bestPt;
    }
  }

  return {
    x: Math.round(rawX / SNAP_M) * SNAP_M,
    y: Math.round(rawY / SNAP_M) * SNAP_M
  };
}

function toPixel(gx, gy) {
  return {
    x: centerX + gx * scale,
    y: centerY - gy * scale
  };
}

// Pick a nice grid spacing (1/2/5 x 10^n meters) so the visible range is
// divided into roughly `divisions` cells regardless of zoom level.
function niceGridStep(metersVisible, divisions = 12) {
  if (!(metersVisible > 0)) return 1;
  const target = metersVisible / divisions;
  const pow = Math.pow(10, Math.floor(Math.log10(target)));
  return ([1, 2, 5, 10].find(m => m * pow >= target) || 10) * pow;
}

// Collect the world-space bounding box of every safe set and parking spot.
function reservationConfigBounds() {
  if (!reservationConfig) return null;
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  const regions = [
    ...(reservationConfig.safe_sets || []),
    ...(reservationConfig.parking_spots || [])
  ];
  for (const item of regions) {
    const bounds = regionBounds(item.region);
    if (!bounds) continue;
    minX = Math.min(minX, bounds.minX);
    minY = Math.min(minY, bounds.minY);
    maxX = Math.max(maxX, bounds.maxX);
    maxY = Math.max(maxY, bounds.maxY);
  }
  return Number.isFinite(minX) ? { minX, minY, maxX, maxY } : null;
}

// Rescale and recenter the view so the loaded reservation config or map fits the
// canvas with a margin. Falls back to the default view when there is neither.
function fitViewToConfig() {
  let bounds = reservationConfigBounds();
  
  if (mapData) {
    const width = mapData.info.width;
    const height = mapData.info.height;
    const res = mapData.info.resolution;
    const originX = mapData.info.origin.position.x;
    const originY = mapData.info.origin.position.y;
    const mapBounds = {
      minX: originX,
      minY: originY,
      maxX: originX + width * res,
      maxY: originY + height * res
    };
    if (bounds) {
      bounds = {
        minX: Math.min(bounds.minX, mapBounds.minX),
        minY: Math.min(bounds.minY, mapBounds.minY),
        maxX: Math.max(bounds.maxX, mapBounds.maxX),
        maxY: Math.max(bounds.maxY, mapBounds.maxY)
      };
    } else {
      bounds = mapBounds;
    }
  }

  if (!bounds) {
    scale = DEFAULT_SCALE;
    centerX = canvas.width / 2;
    centerY = canvas.height / 2;
    return;
  }

  const margin = 1.15; // ~15% padding around the config/map
  const worldW = Math.max(bounds.maxX - bounds.minX, 1e-3);
  const worldH = Math.max(bounds.maxY - bounds.minY, 1e-3);
  const fitScale = Math.min(
    canvas.width / (worldW * margin),
    canvas.height / (worldH * margin)
  );
  // Cap zoom-in so a tiny config doesn't blow up to absurd magnification.
  scale = Math.min(fitScale, 80);

  const worldCenterX = (bounds.minX + bounds.maxX) / 2;
  const worldCenterY = (bounds.minY + bounds.maxY) / 2;
  centerX = canvas.width / 2 - worldCenterX * scale;
  centerY = canvas.height / 2 + worldCenterY * scale;
}
// Helper to show instructions
function showInstruction(text) {
  const banner = document.getElementById('instruction-banner');
  if (text) {
    banner.textContent = text;
    banner.classList.add('visible');
  } else {
    banner.classList.remove('visible');
  }
}

// Spawns a robot Simulator Node by calling HTTP REST /spawn
function sendSpawnRequest(robot) {
  let url = `/spawn?name=${robot.name}&x=${robot.start_x}&y=${robot.start_y}`;
  if (robot.min_action_scale !== undefined) {
    url += `&min_action_scale=${robot.min_action_scale}`;
  }
  if (robot.max_action_scale !== undefined) {
    url += `&max_action_scale=${robot.max_action_scale}`;
  }
  return fetch(url)
    .then(res => res.json())
    .then(data => {
      console.log('Spawn response:', data);
      if (data.radius !== undefined) {
        robot.radius = parseFloat(data.radius);
      }
      return data;
    })
    .catch(err => console.error('Spawn request failed:', err));
}

// Sends Goal Destination to the backend REST /destination
function sendGoalRequest(robot) {
  let url;
  if (config.use_destination_server) {
    const xs = (robot.goals || []).map(g => g.x).join(',');
    const ys = (robot.goals || []).map(g => g.y).join(',');
    url = `/destination?name=${robot.name}&x=${xs}&y=${ys}`;
  } else {
    url = `/destination?name=${robot.name}&x=${robot.goal_x}&y=${robot.goal_y}`;
  }
  const arrProc = robot.arrival_process !== undefined
    ? robot.arrival_process
    : (document.getElementById('input-arrival-process')?.value || '').trim();
  const depProc = robot.departure_process !== undefined
    ? robot.departure_process
    : (document.getElementById('input-departure-process')?.value || '').trim();
  if (arrProc) {
    url += `&arrival_process=${encodeURIComponent(arrProc)}`;
  }
  if (depProc) {
    url += `&departure_process=${encodeURIComponent(depProc)}`;
  }
  return fetch(url)
    .then(res => res.json())
    .then(data => {
      console.log('Goal set response:', data);
      return data;
    })
    .catch(err => console.error('Goal request failed:', err));
}

// Dynamic GUI operations
function updateRobotListUI() {
  const listDiv = document.getElementById('robot-list');
  const emptyMsg = document.getElementById('empty-list-msg');

  if (robots.length === 0) {
    emptyMsg.style.display = 'flex';
    listDiv.innerHTML = '';
    document.getElementById('btn-send').disabled = true;
    return;
  }

  emptyMsg.style.display = 'none';
  
  // Check if all robots have goals to enable Send Scenario
  const allHaveGoals = config.use_destination_server
    ? robots.every(r => r.goals && r.goals.length > 0)
    : robots.every(r => r.goal_x !== null && r.goal_y !== null);
  document.getElementById('btn-send').disabled = !allHaveGoals || systemMode === 'live' || !isConnected;

  let html = '';
  robots.forEach(r => {
    const isSelected = selectedRobotName === r.name ? 'selected' : '';
    let goalStr = 'Not Set';
    if (config.use_destination_server) {
      if (r.active_goal_x !== undefined && r.active_goal_y !== undefined) {
        goalStr = `Chosen: (${r.active_goal_x}, ${r.active_goal_y})`;
      } else if (r.goals && r.goals.length > 0) {
        goalStr = `Goals: ` + r.goals.map(g => `(${g.x}, ${g.y})`).join(', ');
      }
    } else {
      goalStr = r.goal_x !== null ? `(${r.goal_x}, ${r.goal_y})` : 'Not Set';
    }
    
    let statusClass = '';
    if (r.status && r.status.startsWith('Process (')) statusClass = 'process-running';
    else if (r.status === 'Moving') statusClass = 'moving';
    else if (r.status === 'Reached') statusClass = 'reached';
    else if (r.status === 'Unreachable' || r.status === 'Process Failed') statusClass = 'unreachable';

    let processRow = '';
    if (r.active_process && r.active_process.status) {
      const phaseName = r.active_process.phase === 1 ? 'ARRIVAL' : 'DEPARTURE';
      const spec = r.active_process.process || 'process';
      if (r.active_process.status === 1) {
        processRow = `<div class="robot-item-process"><i class="fa-solid fa-gears"></i> ${phaseName}: ${spec} [RUNNING]</div>`;
      } else if (r.active_process.status === 2) {
        processRow = `<div class="robot-item-process done"><i class="fa-solid fa-check"></i> ${phaseName}: ${spec} [DONE]</div>`;
      }
    }

    const errorRow = r.errorMessage
      ? `<div class="robot-item-error"><i class="fa-solid fa-triangle-exclamation"></i> ${r.errorMessage}</div>`
      : '';

    html += `
      <div class="robot-item ${isSelected}" data-robot-name="${r.name}">
        <div class="robot-item-top">
          <span class="robot-item-name">
            <span class="robot-dot-color" style="background-color: ${r.color}; box-shadow: 0 0 6px ${r.color}"></span>
            ${r.name}
          </span>
          <span class="robot-item-status ${statusClass}">${r.status}</span>
        </div>
        <div class="robot-item-coords">
          <span><span class="coord-label">Pos:</span> (${r.current_x.toFixed(1)}, ${r.current_y.toFixed(1)})</span>
          <span><span class="coord-label">Goal:</span> ${goalStr}</span>
          <span><span class="coord-label">Plan:</span> ${r.plan_version !== undefined ? `v${r.plan_version}` : '--'}${(r.plan_count || 0) > 1 ? ` (${r.plan_count}x)` : ''}</span>
        </div>
        ${processRow}
        ${errorRow}
      </div>
    `;
  });

  listDiv.innerHTML = html;
}

// Delegate selection because robot rows are redrawn as state changes.
document.getElementById('robot-list')?.addEventListener('pointerdown', event => {
  const item = event.target.closest('.robot-item');
  if (!item) return;
  event.preventDefault();
  selectRobot(item.dataset.robotName);
});

function selectRobot(name) {
  if (selectedRobotName === name) {
    selectedRobotName = null;
    interactionMode = 'normal';
    showInstruction(null);
    updateRobotListUI();
    return;
  }
  selectedRobotName = name;
  interactionMode = 'set-goal';
  pendingGoalReset = systemMode === 'live' && config.use_destination_server;
  const verb = systemMode === 'live' ? 'NEW Goal' : 'Goal';
  if (config.use_destination_server) {
    showInstruction(`Click the grid to add alternative goals for ${name}. Use the robot list to switch, or select ${name} again in the list to finish.`);
  } else {
    showInstruction(`Click on the grid to place the ${verb} for ${name}.`);
  }
  updateRobotListUI();
}

// Interactive canvas click/hover bindings
canvas.addEventListener('mousemove', (e) => {
  const rect = canvas.getBoundingClientRect();
  // Map display coordinates to the canvas drawing buffer.
  const sx = canvas.width / rect.width;
  const sy = canvas.height / rect.height;
  mouseX = (e.clientX - rect.left) * sx;
  mouseY = (e.clientY - rect.top) * sy;

  const gridPos = toGrid(mouseX, mouseY);
  document.getElementById('coords-display').textContent = `X: ${gridPos.x} | Y: ${gridPos.y}`;

  // Check hover over robots
  hoveredRobotName = null;
  for (const r of robots) {
    const pix = toPixel(r.current_x, r.current_y);
    const radius = Math.max(16, (r.radius || 0.49) * scale);
    const dist = Math.hypot(mouseX - pix.x, mouseY - pix.y);
    if (dist <= radius) {
      hoveredRobotName = r.name;
      break;
    }
  }

  if (hoveredRobotName) {
    canvas.style.cursor = 'pointer';
  } else if (interactionMode === 'add-robot' || interactionMode === 'set-goal') {
    canvas.style.cursor = 'crosshair';
  } else {
    canvas.style.cursor = 'default';
  }
});

canvas.addEventListener('mouseleave', () => {
  hoveredRobotName = null;
});

canvas.addEventListener('click', (e) => {
  if (!isConnected) {
    alert('Connecting/Not connected to spawner web server! Please wait.');
    return;
  }

  const rect = canvas.getBoundingClientRect();
  const sx = canvas.width / rect.width;
  const sy = canvas.height / rect.height;
  const mx = (e.clientX - rect.left) * sx;
  const my = (e.clientY - rect.top) * sy;
  const gridPos = toGrid(mx, my);

  if (interactionMode === 'add-robot') {
    // Place robot at gridPos
    const idNum = robots.length + 1;
    const name = 'robot_' + idNum;
    const color = robotColors[(idNum - 1) % robotColors.length];

    const newRobot = {
      idNum: idNum,
      name: name,
      color: color,
      start_x: gridPos.x,
      start_y: gridPos.y,
      current_x: gridPos.x,
      current_y: gridPos.y,
      goal_x: null,
      goal_y: null,
      goals: [],
      status: 'Pending',
      waypoints: [],
      progress: 0.0,
      radius: 0.49
    };

    robots.push(newRobot);
    sendSpawnRequest(newRobot);
    
    // Automatically shift to Goal setting mode for this robot
    selectRobot(name);
    
    document.getElementById('btn-add-robot').classList.remove('active');
  } 
  else if (interactionMode === 'set-goal') {
    const robot = robots.find(r => r.name === selectedRobotName);
    if (robot) {
      if (!config.use_destination_server) {
        // Goal is strictly checked to prevent overlaying on active poses or other goals
        const cellOccupied = robots.some(r => 
          (r.name !== robot.name) && 
          (
            (systemMode === 'setup' && r.start_x === gridPos.x && r.start_y === gridPos.y) || 
            (r.goal_x === gridPos.x && r.goal_y === gridPos.y)
          )
        );
        
        if (cellOccupied) {
          alert('This grid coordinate is already occupied by another active goal!');
          return;
        }
      }

      if (config.use_destination_server) {
        if (!robot.goals) {
          robot.goals = [];
        }
        // A live re-selection starts a new set of goal alternatives.
        if (pendingGoalReset) {
          robot.goals = [];
          robot.active_goal_x = undefined;
          robot.active_goal_y = undefined;
          pendingGoalReset = false;
        }
        if (robot.goals.some(g => g.x === gridPos.x && g.y === gridPos.y)) {
          alert('This goal is already added for this robot!');
          return;
        }
        robot.goals.push({x: gridPos.x, y: gridPos.y});
        robot.status = systemMode === 'live' ? 'Planning' : 'Pending';
        
        sendGoalRequest(robot);
        updateRobotListUI();
      } else {
        robot.goal_x = gridPos.x;
        robot.goal_y = gridPos.y;
        robot.status = systemMode === 'live' ? 'Planning' : 'Pending';
        
        sendGoalRequest(robot);

        selectedRobotName = null;
        interactionMode = 'normal';
        showInstruction(null);
        updateRobotListUI();
      }
    }
  } 
  else {
    // Select robot if clicked near one
    const clickedRobot = robots.find(r => {
      const pix = toPixel(r.current_x, r.current_y);
      const radius = Math.max(16, (r.radius || 0.49) * scale);
      const dist = Math.hypot(mx - pix.x, my - pix.y);
      return dist <= radius;
    });

    if (clickedRobot) {
      selectRobot(clickedRobot.name);
    }
  }
});

// Setup Button Action Listeners
document.getElementById('btn-add-robot')?.addEventListener('click', () => {
  if (systemMode === 'live') return;
  
  interactionMode = 'add-robot';
  selectedRobotName = null;
  document.getElementById('btn-add-robot').classList.add('active');
  showInstruction('Click on the grid to place the robot\'s starting position.');
  updateRobotListUI();
});

document.getElementById('btn-send')?.addEventListener('click', () => {
  if (systemMode === 'live' || robots.length === 0) return;

  systemMode = 'live';
  interactionMode = 'normal';
  showInstruction(null);
  
  document.getElementById('mode-badge').textContent = 'Live Mode';
  document.getElementById('mode-badge').classList.add('live');
  document.getElementById('btn-add-robot').disabled = true;
  document.getElementById('btn-send').disabled = true;

  // Trigger ROS 2 scenario publishing over backend HTTP API
  fetch('/send_scenario')
    .then(res => res.json())
    .then(data => {
      console.log('Scenario start response:', data);
      robots.forEach(r => r.status = 'Planning');
      updateRobotListUI();
    })
    .catch(err => console.error('Failed to start scenario:', err));
});

function resetScenarioUI() {
  robots = [];
  selectedRobotName = null;
  interactionMode = 'normal';
  systemMode = 'setup';
  pendingGoalReset = false;
  pendingPassTrigger = false;
  pendingProcessPassTrigger = false;
  showInstruction(null);
  document.getElementById('mode-badge').textContent = 'Setup Mode';
  document.getElementById('mode-badge').classList.remove('live');
  document.getElementById('btn-add-robot').disabled = false;
  document.getElementById('btn-add-robot').classList.remove('active');
  document.getElementById('btn-send').disabled = true;
  updateRobotListUI();
}

document.getElementById('btn-reset')?.addEventListener('click', () => {
  fetch('/reset')
    .then(res => res.json())
    .then(() => {
      resetScenarioUI();
    })
    .catch(err => console.error('Failed to reset scenario:', err));
});

document.getElementById('btn-preset-dock-pass')?.addEventListener('click', async () => {
  if (!isConnected) {
    alert('Not connected to backend server yet.');
    return;
  }

  await fetch('/reset').catch(() => {});
  resetScenarioUI();

  // robot_1 starts at dock_north_1 staging (-1, 1) and docks into (-1, 2) with delayed docking (2.5x - 3.0x)
  const r1 = {
    idNum: 1,
    name: 'robot_1',
    color: robotColors[0],
    start_x: -1,
    start_y: 1,
    current_x: -1,
    current_y: 1,
    goal_x: -1,
    goal_y: 2,
    goals: [{ x: -1, y: 2 }],
    status: 'Planning',
    waypoints: [],
    progress: 0.0,
    radius: 0.49,
    min_action_scale: 2.5,
    max_action_scale: 3.0
  };

  // robot_2 starts right next to robot_1 at (-2, 1), initially holding at (-2, 1)
  // Once robot_1 is mid-docking into (-1, 2), robot_2 is sent to pass to (1, 1)
  const r2 = {
    idNum: 2,
    name: 'robot_2',
    color: robotColors[1],
    start_x: -2,
    start_y: 1,
    current_x: -2,
    current_y: 1,
    goal_x: -2,
    goal_y: 1,
    goals: [{ x: -2, y: 1 }],
    status: 'Planning',
    waypoints: [],
    progress: 0.0,
    radius: 0.49
  };

  robots.push(r1, r2);
  pendingPassTrigger = true;
  systemMode = 'live';
  document.getElementById('mode-badge').textContent = 'Live Mode';
  document.getElementById('mode-badge').classList.add('live');
  document.getElementById('btn-add-robot').disabled = true;
  document.getElementById('btn-send').disabled = true;
  showInstruction(
    'Preset running: robot_1 docking into dock_north_1 (-1, 2) with delay; robot_2 will request to pass to (1, 1) mid-docking.'
  );
  updateRobotListUI();

  await sendSpawnRequest(r1);
  await sendSpawnRequest(r2);
  await sendGoalRequest(r1);
  await sendGoalRequest(r2);
  await fetch('/send_scenario');
});

document.getElementById('btn-preset-process-pass')?.addEventListener('click', async () => {
  if (!isConnected) {
    alert('Not connected to backend server yet.');
    return;
  }

  await fetch('/reset').catch(() => {});
  resetScenarioUI();

  // robot_1 moves from (-1, 0) to (1, 0) and executes arrival_process=wait:5000 & departure_process=wait:1500
  const r1 = {
    idNum: 1,
    name: 'robot_1',
    color: robotColors[0],
    start_x: -1,
    start_y: 0,
    current_x: -1,
    current_y: 0,
    goal_x: 1,
    goal_y: 0,
    goals: [{ x: 1, y: 0 }],
    arrival_process: 'wait:5000',
    departure_process: 'wait:1500',
    status: 'Planning',
    waypoints: [],
    progress: 0.0,
    radius: 0.49
  };

  // robot_2 starts at (-2, 0) holding initially; once robot_1 starts STATUS_RUNNING at (1, 0),
  // robot_2 is sent to (3, 0) so rmf_path_server routes robot_2 around robot_1 without replanning robot_1!
  const r2 = {
    idNum: 2,
    name: 'robot_2',
    color: robotColors[1],
    start_x: -2,
    start_y: 0,
    current_x: -2,
    current_y: 0,
    goal_x: -2,
    goal_y: 0,
    goals: [{ x: -2, y: 0 }],
    arrival_process: '',
    departure_process: '',
    status: 'Planning',
    waypoints: [],
    progress: 0.0,
    radius: 0.49
  };

  robots.push(r1, r2);
  pendingProcessPassTrigger = true;
  systemMode = 'live';
  document.getElementById('mode-badge').textContent = 'Live Mode';
  document.getElementById('mode-badge').classList.add('live');
  document.getElementById('btn-add-robot').disabled = true;
  document.getElementById('btn-send').disabled = true;
  showInstruction(
    'Preset running: robot_1 heading to (1, 0) with arrival_process=wait:5000 & departure_process=wait:1500; robot_2 will pass to (3, 0) while robot_1 process is RUNNING.'
  );
  updateRobotListUI();

  await sendSpawnRequest(r1);
  await sendSpawnRequest(r2);
  await sendGoalRequest(r1);
  await sendGoalRequest(r2);
  await fetch('/send_scenario');
});

async function stagePresetRobots(specs, stagingMsg, readyMsg) {
  if (!isConnected) {
    alert('Not connected to backend server yet.');
    return;
  }

  await fetch('/reset').catch(() => {});
  resetScenarioUI();

  const created = specs.map((s, idx) => ({
    idNum: s.idNum,
    name: s.name,
    color: robotColors[idx % robotColors.length],
    start_x: s.sx,
    start_y: s.sy,
    current_x: s.sx,
    current_y: s.sy,
    goal_x: s.gx,
    goal_y: s.gy,
    goals: [{ x: s.gx, y: s.gy }],
    status: 'Idle',
    waypoints: [],
    progress: 0.0,
    radius: s.radius || 0.45
  }));

  robots.push(...created);
  systemMode = 'setup';
  document.getElementById('btn-send').disabled = true;
  showInstruction(stagingMsg);
  updateRobotListUI();

  for (const r of created) {
    await sendSpawnRequest(r);
    await sendGoalRequest(r);
  }

  document.getElementById('btn-send').disabled = false;
  showInstruction(readyMsg);
  updateRobotListUI();
}

document.getElementById('btn-preset-t-junction')?.addEventListener('click', async () => {
  await stagePresetRobots(
    [
      { idNum: 1, name: 'robot_1', sx: -4, sy: 0, gx: 4, gy: 0 },
      { idNum: 2, name: 'robot_2', sx: -3, sy: 0, gx: 3, gy: 0 },
      { idNum: 3, name: 'robot_3', sx: -2, sy: 0, gx: 2, gy: 0 },
      { idNum: 4, name: 'robot_4', sx: 3, sy: 0, gx: -3, gy: 0 },
      { idNum: 5, name: 'robot_5', sx: 4, sy: 0, gx: -4, gy: 0 }
    ],
    'Staging 5 robots on the T-Junction...',
    'T-Junction 5-robot swap staged in setup mode. Click "Send Scenario" to trigger planning.'
  );
});

document.getElementById('btn-preset-office-navgraph')?.addEventListener('click', async () => {
  await stagePresetRobots(
    [
      // coe <-> lounge
      { idNum: 1, name: 'robot_1', sx: 5.3464847, sy: -4.976814, gx: 20.642145, gy: -3.9893053, radius: 0.35 },
      { idNum: 2, name: 'robot_2', sx: 20.642145, sy: -3.9893053, gx: 5.3464847, gy: -4.976814, radius: 0.35 },
      // supplies <-> hardware_2
      { idNum: 3, name: 'robot_3', sx: 6.5258384, sy: -3.2459586, gx: 20.948248, gy: -7.497347, radius: 0.35 },
      { idNum: 4, name: 'robot_4', sx: 20.948248, sy: -7.497347, gx: 6.5258384, gy: -3.2459586, radius: 0.35 }
    ],
    'Staging 4 robots on the Office NavGraph...',
    'Office 4-robot swap staged in setup mode. Click "Send Scenario" to trigger planning.'
  );
});

document.getElementById('btn-preset-freespace')?.addEventListener('click', async () => {
  await stagePresetRobots(
    [
      { idNum: 1, name: 'robot_1', sx: -7.0, sy: -5.0, gx: 7.0, gy: 5.0 },
      { idNum: 2, name: 'robot_2', sx: 7.0, sy: 5.0, gx: -7.0, gy: -5.0 },
      { idNum: 3, name: 'robot_3', sx: -7.0, sy: 5.0, gx: 7.0, gy: -5.0 },
      { idNum: 4, name: 'robot_4', sx: 7.0, sy: -5.0, gx: -7.0, gy: 5.0 }
    ],
    'Staging 4 robots on the Pillar Plaza...',
    'Pillar Plaza 4-robot diagonal swap staged in setup mode. Click "Send Scenario" to trigger planning.'
  );
});


// Helper to draw dependency arrow with optional dash animation
function drawDependencyArrow(ctx, fromX, fromY, toX, toY, isBlocking) {
  const headlen = 8; // length of head in pixels
  const dx = toX - fromX;
  const dy = toY - fromY;
  const angle = Math.atan2(dy, dx);
  
  ctx.save();
  ctx.shadowBlur = 0; // Disable shadow glow for dependency lines to keep canvas clean
  
  if (isBlocking) {
    // Neon Orange pulsing animated flow
    ctx.strokeStyle = '#ff5500';
    ctx.lineWidth = 2.0;
    ctx.setLineDash([6, 4]);
    ctx.lineDashOffset = -Date.now() / 50 % 100;
  } else {
    // Faded translucent green static dash
    ctx.strokeStyle = 'rgba(0, 255, 135, 0.25)';
    ctx.lineWidth = 1.0;
    ctx.setLineDash([4, 4]);
  }
  
  ctx.beginPath();
  ctx.moveTo(fromX, fromY);
  ctx.lineTo(toX, toY);
  ctx.stroke();
  
  // Arrow head
  ctx.fillStyle = isBlocking ? '#ff5500' : 'rgba(0, 255, 135, 0.4)';
  ctx.beginPath();
  ctx.moveTo(toX, toY);
  ctx.lineTo(toX - headlen * Math.cos(angle - Math.PI / 12), toY - headlen * Math.sin(angle - Math.PI / 12));
  ctx.lineTo(toX - headlen * Math.cos(angle + Math.PI / 12), toY - headlen * Math.sin(angle + Math.PI / 12));
  ctx.fill();
  
  ctx.restore();
}

function regionBounds(region) {
  const points = region.points || [];
  if (points.length < 2) return null;
  let minX = Infinity, minY = Infinity, maxX = -Infinity, maxY = -Infinity;
  for (let i = 0; i + 1 < points.length; i += 2) {
    minX = Math.min(minX, points[i]);
    maxX = Math.max(maxX, points[i]);
    minY = Math.min(minY, points[i + 1]);
    maxY = Math.max(maxY, points[i + 1]);
  }
  return { minX, minY, maxX, maxY };
}

function addRegionPath(region) {
  const points = region.points || [];
  if (points.length < 2) return false;

  if (region.hint === REGION_HINT_POINT) {
    const position = toPixel(points[0], points[1]);
    ctx.arc(position.x, position.y, 3, 0, 2 * Math.PI);
    return true;
  }

  if (region.hint === REGION_HINT_AXIS_ALIGNED_RECTANGLE) {
    const bounds = regionBounds(region);
    if (!bounds) return false;
    const topLeft = toPixel(bounds.minX, bounds.maxY);
    ctx.rect(
      topLeft.x,
      topLeft.y,
      (bounds.maxX - bounds.minX) * scale,
      (bounds.maxY - bounds.minY) * scale
    );
    return true;
  }

  if (points.length < 6) return false;
  const first = toPixel(points[0], points[1]);
  ctx.moveTo(first.x, first.y);
  for (let i = 2; i + 1 < points.length; i += 2) {
    const position = toPixel(points[i], points[i + 1]);
    ctx.lineTo(position.x, position.y);
  }
  ctx.closePath();
  return true;
}

function drawReservationConfig() {
  if (!reservationConfig) return;

  (reservationConfig.safe_sets || []).forEach(set => {
    const bounds = regionBounds(set.region);
    if (!bounds) return;
    const labelPosition = toPixel(bounds.minX, bounds.maxY);

    ctx.save();
    ctx.shadowBlur = 0;
    ctx.beginPath();
    if (!addRegionPath(set.region)) {
      ctx.restore();
      return;
    }
    ctx.fillStyle = 'rgba(0, 255, 135, 0.06)';
    ctx.fill();
    ctx.strokeStyle = 'rgba(0, 255, 135, 0.5)';
    ctx.lineWidth = 1.5;
    ctx.setLineDash([6, 4]);
    ctx.stroke();

    ctx.setLineDash([]);
    ctx.fillStyle = 'rgba(0, 255, 135, 0.8)';
    ctx.font = '600 11px Outfit';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'top';
    ctx.fillText(
      `safe: ${set.name}`,
      labelPosition.x + 4,
      labelPosition.y + 4
    );
    ctx.restore();
  });

  (reservationConfig.parking_spots || []).forEach(spot => {
    const bounds = regionBounds(spot.region);
    if (!bounds) return;
    const position = toPixel(
      (bounds.minX + bounds.maxX) / 2,
      (bounds.minY + bounds.maxY) / 2
    );

    ctx.save();
    ctx.shadowBlur = 0;

    ctx.beginPath();
    if (addRegionPath(spot.region)) {
      ctx.fillStyle = 'rgba(255, 153, 0, 0.10)';
      ctx.fill();
      ctx.strokeStyle = 'rgba(255, 153, 0, 0.6)';
      ctx.lineWidth = 1.5;
      ctx.stroke();
    }

    ctx.fillStyle = '#ff9900';
    ctx.font = 'bold 12px Outfit';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('P', position.x, position.y);

    ctx.fillStyle = 'rgba(255, 153, 0, 0.85)';
    ctx.font = '600 10px Outfit';
    ctx.textAlign = 'left';
    ctx.textBaseline = 'bottom';
    ctx.fillText(spot.name, position.x + 8, position.y - 4);
    ctx.restore();
  });
}

function drawDocks() {
  if (!config) return;

  if (Array.isArray(config.lanes) && config.lanes.length > 0) {
    ctx.save();
    ctx.shadowBlur = 0;
    ctx.strokeStyle = 'rgba(56, 189, 248, 0.22)';
    ctx.lineWidth = 1.5;
    config.lanes.forEach(lane => {
      if (lane.is_dock) return;
      const p1 = toPixel(lane.x1, lane.y1);
      const p2 = toPixel(lane.x2, lane.y2);
      ctx.beginPath();
      ctx.moveTo(p1.x, p1.y);
      ctx.lineTo(p2.x, p2.y);
      ctx.stroke();
    });
    ctx.restore();
  }

  if (Array.isArray(config.locations) && config.locations.length > 0) {
    const dockNames = new Set((config.docks || []).map(d => d.name));
    ctx.save();
    ctx.shadowBlur = 0;
    config.locations.forEach(loc => {
      if (dockNames.has(loc.name)) return;
      const p = toPixel(loc.x, loc.y);
      ctx.fillStyle = 'rgba(148, 163, 184, 0.75)';
      ctx.beginPath();
      ctx.arc(p.x, p.y, 3.5, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = 'rgba(203, 213, 225, 0.8)';
      ctx.font = '500 10px Outfit';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'bottom';
      ctx.fillText(loc.name, p.x, p.y - 5);
    });
    ctx.restore();
  }

  if (!Array.isArray(config.docks) || config.docks.length === 0) return;

  config.docks.forEach(dock => {
    const dockPix = toPixel(dock.x, dock.y);
    const entryPix = toPixel(dock.entry_x, dock.entry_y);

    ctx.save();
    ctx.shadowBlur = 0;

    // Draw dashed dock lane between entry staging point and dock anchor
    ctx.strokeStyle = 'rgba(0, 240, 255, 0.55)';
    ctx.lineWidth = 2.0;
    ctx.setLineDash([4, 3]);
    ctx.beginPath();
    ctx.moveTo(entryPix.x, entryPix.y);
    ctx.lineTo(dockPix.x, dockPix.y);
    ctx.stroke();
    ctx.setLineDash([]);

    // Draw dock badge
    const boxSize = Math.max(16, Math.min(26, scale * 0.45));
    ctx.fillStyle = 'rgba(0, 240, 255, 0.14)';
    ctx.strokeStyle = 'rgba(0, 240, 255, 0.8)';
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect(
      dockPix.x - boxSize / 2,
      dockPix.y - boxSize / 2,
      boxSize,
      boxSize,
      4
    );
    ctx.fill();
    ctx.stroke();

    ctx.fillStyle = '#00f0ff';
    ctx.font = 'bold 11px Outfit';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'middle';
    ctx.fillText('D', dockPix.x, dockPix.y);

    ctx.fillStyle = 'rgba(0, 240, 255, 0.88)';
    ctx.font = '600 10px Outfit';
    ctx.textAlign = 'center';
    const isNorth = dock.y >= dock.entry_y;
    ctx.textBaseline = isNorth ? 'bottom' : 'top';
    const offsetY = isNorth ? -(boxSize / 2 + 4) : (boxSize / 2 + 4);
    ctx.fillText(dock.name, dockPix.x, dockPix.y + offsetY);

    ctx.restore();
  });
}

function drawMap() {
  if (!mapData) return;

  const width = mapData.info.width;
  const height = mapData.info.height;
  const res = mapData.info.resolution;
  const originX = mapData.info.origin.position.x;
  const originY = mapData.info.origin.position.y;

  ctx.save();
  ctx.shadowBlur = 0;

  for (let y = 0; y < height; y++) {
    for (let x = 0; x < width; x++) {
      const idx = x + y * width;
      const val = mapData.data[idx];
      
      if (val === 0) {
        continue;
      }
      
      let color;
      if (val === 100) {
        color = 'rgba(255, 255, 255, 0.15)'; // Occupied
      } else if (val === -1) {
        color = 'rgba(128, 128, 128, 0.05)'; // Unknown
      } else {
        color = `rgba(255, 255, 255, ${val / 100 * 0.15})`;
      }

      // ROS OccupancyGrid defines origin as the bottom-left corner of cell (0, 0),
      // so cell (x, y) spans [originX + x * res, originX + (x + 1) * res] x
      // [originY + y * res, originY + (y + 1) * res].
      const topLeftPix = toPixel(originX + x * res, originY + (y + 1) * res);
      const cellPixelSize = res * scale;

      ctx.fillStyle = color;
      ctx.fillRect(topLeftPix.x, topLeftPix.y, cellPixelSize, cellPixelSize);
    }
  }

  ctx.restore();
}
// Rendering grid background and actors
function drawGrid() {
  ctx.clearRect(0, 0, canvas.width, canvas.height);

  // Draw map first
  drawMap();
  // 1. Draw grid, aligned to the world origin.
  const worldLeft = (0 - centerX) / scale;
  const worldRight = (canvas.width - centerX) / scale;
  const worldBottom = (centerY - canvas.height) / scale;
  const worldTop = (centerY - 0) / scale;
  // Major lines fall on a "nice" interval for orientation/labels; never finer
  // than the snap resolution so every labelled line is a placeable position.
  const majorStep = Math.max(
    niceGridStep(Math.max(worldRight - worldLeft, worldTop - worldBottom)),
    SNAP_M
  );

  const drawLines = (step, style) => {
    ctx.strokeStyle = style;
    ctx.lineWidth = 1;
    for (let gx = Math.ceil(worldLeft / step) * step; gx <= worldRight; gx += step) {
      const px = centerX + gx * scale;
      ctx.beginPath();
      ctx.moveTo(px, 0);
      ctx.lineTo(px, canvas.height);
      ctx.stroke();
    }
    for (let gy = Math.ceil(worldBottom / step) * step; gy <= worldTop; gy += step) {
      const py = centerY - gy * scale;
      ctx.beginPath();
      ctx.moveTo(0, py);
      ctx.lineTo(canvas.width, py);
      ctx.stroke();
    }
  };

  // Minor grid: one line at every robot-placement snap position, so the user
  // can see every spot a robot can be placed at.
  if (scale * SNAP_M >= 5) {
    drawLines(SNAP_M, 'rgba(255, 255, 255, 0.04)');

  }
  // Major grid: brighter lines on the nice interval.
  drawLines(majorStep, 'rgba(255, 255, 255, 0.10)');

  // 2. Draw axis lines
  ctx.strokeStyle = 'rgba(255, 255, 255, 0.12)';
  ctx.lineWidth = 1.5;
  
  // Horizontal X axis
  ctx.beginPath();
  ctx.moveTo(0, centerY);
  ctx.lineTo(canvas.width, centerY);
  ctx.stroke();

  // Vertical Y axis
  ctx.beginPath();
  ctx.moveTo(centerX, 0);
  ctx.lineTo(centerX, canvas.height);
  ctx.stroke();

  // 3. Axis ticks/labels
  ctx.fillStyle = '#475569';
  ctx.font = '10px JetBrains Mono';
  ctx.textAlign = 'center';
  ctx.textBaseline = 'top';

  const labelY = Math.min(Math.max(centerY + 6, 2), canvas.height - 12);
  for (let gx = Math.ceil(worldLeft / majorStep) * majorStep; gx <= worldRight; gx += majorStep) {
    if (Math.abs(gx) < majorStep / 2) continue; // skip the origin
    ctx.fillText(String(Math.round(gx * 1000) / 1000), centerX + gx * scale, labelY);
  }

  ctx.textAlign = 'right';
  ctx.textBaseline = 'middle';
  const labelX = Math.min(Math.max(centerX - 8, 24), canvas.width - 2);
  for (let gy = Math.ceil(worldBottom / majorStep) * majorStep; gy <= worldTop; gy += majorStep) {
    if (Math.abs(gy) < majorStep / 2) continue;
    ctx.fillText(String(Math.round(gy * 1000) / 1000), labelX, centerY - gy * scale);
  }

  // Draw the reservation config and site docks behind plans and robots.
  drawReservationConfig();
  drawDocks();

  // 4. Draw plans, actual routes, and dependencies
  robots.forEach(r => {
    if (r.waypoints && r.waypoints.length > 0) {
      // 4a. Draw actual scheduled path computed by mapf
      ctx.save();
      ctx.strokeStyle = r.color;
      ctx.lineWidth = 2.0;
      ctx.shadowColor = r.color;
      ctx.shadowBlur = 4;
      
      ctx.beginPath();
      const startPix = toPixel(r.waypoints[0].x, r.waypoints[0].y);
      ctx.moveTo(startPix.x, startPix.y);
      for (let i = 1; i < r.waypoints.length; i++) {
        const wpPix = toPixel(r.waypoints[i].x, r.waypoints[i].y);
        ctx.lineTo(wpPix.x, wpPix.y);
      }
      ctx.stroke();
      ctx.restore();

      // 4b. Draw waypoint marker dots
      r.waypoints.forEach((wp, idx) => {
        const wpPix = toPixel(wp.x, wp.y);
        ctx.save();
        ctx.fillStyle = r.color;
        ctx.beginPath();
        ctx.arc(wpPix.x, wpPix.y, 4, 0, 2 * Math.PI);
        ctx.fill();
        if (wp.arrival_process || wp.departure_process) {
          ctx.strokeStyle = '#ffea00';
          ctx.lineWidth = 1.8;
          ctx.beginPath();
          ctx.arc(wpPix.x, wpPix.y, 7, 0, 2 * Math.PI);
          ctx.stroke();
        }
        ctx.restore();

        // 4c. Draw departure dependencies for this waypoint
        if (wp.departure_blockers) {
          wp.departure_blockers.forEach(dep => {
            const dependedRobot = robots.find(bot => bot.name === dep.name);
            if (dependedRobot) {
              // Check if the dependency is active or resolved
              const isBlocking = dependedRobot.progress === undefined || dependedRobot.progress < dep.required_progress;

              // Find physical coordinate of the dependency trigger waypoint on the depended robot's path
              let depX = dependedRobot.current_x;
              let depY = dependedRobot.current_y;
              if (dependedRobot.waypoints) {
                const matchWp = dependedRobot.waypoints.find(w => Math.abs(w.progress - dep.required_progress) < 1e-2);
                if (matchWp) {
                  depX = matchWp.x;
                  depY = matchWp.y;
                }
              }

              const depPix = toPixel(depX, depY);
              drawDependencyArrow(ctx, wpPix.x, wpPix.y, depPix.x, depPix.y, isBlocking);
            }
          });
        }
      });
    } else if (config.use_destination_server) {
      // Fallback straight dotted lines to candidate or active goals
      const curPix = toPixel(r.current_x, r.current_y);
      const goals = (r.active_goal_x !== undefined && r.active_goal_y !== undefined)
        ? [{x: r.active_goal_x, y: r.active_goal_y}]
        : (r.goals || []);

      goals.forEach(g => {
        const goalPix = toPixel(g.x, g.y);
        ctx.save();
        ctx.strokeStyle = r.color;
        ctx.lineWidth = 1.5;
        ctx.setLineDash([5, 5]);
        ctx.beginPath();
        ctx.moveTo(curPix.x, curPix.y);
        ctx.lineTo(goalPix.x, goalPix.y);
        ctx.stroke();
        ctx.restore();
      });
    } else if (r.goal_x !== null) {
      // Fallback to straight dotted goal route in setup mode before plan is generated
      const curPix = toPixel(r.current_x, r.current_y);
      const goalPix = toPixel(r.goal_x, r.goal_y);

      ctx.save();
      ctx.strokeStyle = r.color;
      ctx.lineWidth = 1.5;
      ctx.setLineDash([5, 5]);
      ctx.beginPath();
      ctx.moveTo(curPix.x, curPix.y);
      ctx.lineTo(goalPix.x, goalPix.y);
      ctx.stroke();
      ctx.restore();
    }
  });

  // 4.5. Draw active dynamic target guide line if in set-goal mode
  if (interactionMode === 'set-goal' && selectedRobotName) {
    const r = robots.find(robot => robot.name === selectedRobotName);
    if (r) {
      const curPix = toPixel(r.current_x, r.current_y);
      ctx.strokeStyle = r.color;
      ctx.lineWidth = 1.5;
      ctx.setLineDash([4, 4]);
      ctx.beginPath();
      ctx.moveTo(curPix.x, curPix.y);
      ctx.lineTo(mouseX, mouseY);
      ctx.stroke();
      ctx.setLineDash([]); // Reset
    }
  }

  // 5. Draw goals
  robots.forEach(r => {
    if (config.use_destination_server) {
      const goals = r.goals || [];
      goals.forEach((g, idx) => {
        const isChosen = r.active_goal_x !== undefined && r.active_goal_y !== undefined &&
                         r.active_goal_x === g.x && r.active_goal_y === g.y;
        const hasChosenAny = r.active_goal_x !== undefined && r.active_goal_y !== undefined;
        
        const pix = toPixel(g.x, g.y);
        
        const opacity = (!hasChosenAny || isChosen) ? 'ff' : '44';
        const glowOpacity = (!hasChosenAny || isChosen) ? '33' : '0f';
        const colorWithOpacity = r.color + opacity;
        
        ctx.save();
        ctx.strokeStyle = colorWithOpacity;
        ctx.lineWidth = isChosen ? 4.0 : 2.5;
        
        // Draw goal cross marker
        ctx.beginPath();
        ctx.moveTo(pix.x - 8, pix.y - 8);
        ctx.lineTo(pix.x + 8, pix.y + 8);
        ctx.moveTo(pix.x + 8, pix.y - 8);
        ctx.lineTo(pix.x - 8, pix.y + 8);
        ctx.stroke();

        // Draw glowing halo
        ctx.strokeStyle = r.color + glowOpacity;
        ctx.lineWidth = isChosen ? 8 : 5;
        ctx.beginPath();
        ctx.arc(pix.x, pix.y, 12, 0, 2 * Math.PI);
        ctx.stroke();

        // Text label
        ctx.fillStyle = colorWithOpacity;
        ctx.font = '600 10px Outfit';
        ctx.textAlign = 'left';
        ctx.fillText(`G_${r.idNum}.${idx + 1}`, pix.x + 12, pix.y);
        ctx.restore();
      });
    } else {
      if (r.goal_x !== null) {
        const pix = toPixel(r.goal_x, r.goal_y);
        
        ctx.strokeStyle = r.color;
        ctx.lineWidth = 2.5;
        
        // Draw goal cross marker
        ctx.beginPath();
        ctx.moveTo(pix.x - 8, pix.y - 8);
        ctx.lineTo(pix.x + 8, pix.y + 8);
        ctx.moveTo(pix.x + 8, pix.y - 8);
        ctx.lineTo(pix.x - 8, pix.y + 8);
        ctx.stroke();

        // Draw glowing halo
        ctx.strokeStyle = r.color + '33';
        ctx.lineWidth = 5;
        ctx.beginPath();
        ctx.arc(pix.x, pix.y, 12, 0, 2 * Math.PI);
        ctx.stroke();

        // Text label
        ctx.fillStyle = r.color;
        ctx.font = '600 10px Outfit';
        ctx.textAlign = 'left';
        ctx.fillText(`G_${r.idNum}`, pix.x + 12, pix.y);
      }
    }
  });

  // 6. Draw robots
  robots.forEach(r => {
    const pix = toPixel(r.current_x, r.current_y);

    // Set glowing neon effect
    ctx.shadowColor = r.color;
    ctx.shadowBlur = 10;

    // Draw pulsing active selection ring
    if (r.name === selectedRobotName) {
      ctx.strokeStyle = r.color;
      ctx.lineWidth = 2;
      ctx.beginPath();
      const ringRadius = 13 + 2 * Math.sin(Date.now() / 150);
      ctx.arc(pix.x, pix.y, ringRadius, 0, 2 * Math.PI);
      ctx.stroke();
    }

    // Draw planning footprint circle (radius 0.49m)
    ctx.save();
    ctx.shadowBlur = 0; // Reset shadow for the footprint
    ctx.fillStyle = r.color + '33'; // Semi-transparent fill
    ctx.strokeStyle = r.color + 'bb'; // Bright outline
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    const footprintRadius = (r.radius || 0.49) * scale;
    ctx.arc(pix.x, pix.y, footprintRadius, 0, 2 * Math.PI);
    ctx.fill();
    ctx.stroke();
    ctx.restore();

    // Draw rounded square
    ctx.fillStyle = r.color;
    const size = 16;
    ctx.beginPath();
    ctx.roundRect(pix.x - size / 2, pix.y - size / 2, size, size, 4);
    ctx.fill();

    // Draw thin white inner dot
    ctx.shadowBlur = 0; // Reset shadow
    ctx.fillStyle = '#ffffff';
    ctx.beginPath();
    ctx.arc(pix.x, pix.y, 2.5, 0, 2 * Math.PI);
    ctx.fill();

    // Text label
    ctx.fillStyle = '#ffffff';
    ctx.font = 'bold 11px Outfit';
    ctx.textAlign = 'center';
    ctx.textBaseline = 'bottom';
    ctx.fillText(`R_${r.idNum}`, pix.x, pix.y - 12);

    // Draw live process execution halo + floating badge if STATUS_RUNNING
    if (r.active_process && r.active_process.status === 1) {
      ctx.save();
      ctx.strokeStyle = '#ffea00';
      ctx.lineWidth = 2.5;
      ctx.setLineDash([5, 3]);
      ctx.lineDashOffset = -Date.now() / 40 % 100;
      ctx.beginPath();
      ctx.arc(pix.x, pix.y, footprintRadius + 5, 0, 2 * Math.PI);
      ctx.stroke();
      ctx.setLineDash([]);

      const phaseStr = r.active_process.phase === 1 ? 'ARR' : 'DEP';
      const procLabel = `⚡ ${phaseStr}: ${r.active_process.process || 'process'}`;
      ctx.font = '600 10px JetBrains Mono';
      const tw = ctx.measureText(procLabel).width;
      const bw = tw + 12;
      const bh = 18;
      const bx = pix.x - bw / 2;
      const by = pix.y + footprintRadius + 6;

      ctx.fillStyle = 'rgba(15, 23, 42, 0.92)';
      ctx.strokeStyle = '#ffea00';
      ctx.lineWidth = 1.2;
      ctx.beginPath();
      ctx.roundRect(bx, by, bw, bh, 4);
      ctx.fill();
      ctx.stroke();

      ctx.fillStyle = '#ffea00';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(procLabel, pix.x, by + bh / 2);
      ctx.restore();
    }
  });

  // 7. Draw hover tooltip when hovering over a robot
  if (hoveredRobotName) {
    const r = robots.find(robot => robot.name === hoveredRobotName);
    if (r) {
      const pix = toPixel(r.current_x, r.current_y);
      const footprintRadius = (r.radius || 0.49) * scale;
      const tooltipText = 'Click to set a different goal';

      ctx.save();
      ctx.font = '500 11px Outfit';
      const textMetrics = ctx.measureText(tooltipText);
      const textWidth = textMetrics.width;
      const paddingX = 10;
      const boxWidth = textWidth + paddingX * 2;
      const boxHeight = 24;

      // Position tooltip above the robot
      let boxX = pix.x - boxWidth / 2;
      let boxY = pix.y - footprintRadius - boxHeight - 12;

      // Ensure tooltip stays within canvas bounds
      if (boxY < 8) {
        boxY = pix.y + footprintRadius + 12;
      }
      boxX = Math.max(8, Math.min(canvas.width - boxWidth - 8, boxX));

      // Draw glassmorphic background box with robot color glow
      ctx.shadowBlur = 8;
      ctx.shadowColor = r.color;
      ctx.fillStyle = 'rgba(15, 23, 42, 0.92)';
      ctx.strokeStyle = r.color;
      ctx.lineWidth = 1.2;

      ctx.beginPath();
      ctx.roundRect(boxX, boxY, boxWidth, boxHeight, 6);
      ctx.fill();
      ctx.stroke();

      // Draw text
      ctx.shadowBlur = 0;
      ctx.fillStyle = '#ffffff';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(tooltipText, boxX + boxWidth / 2, boxY + boxHeight / 2);

      ctx.restore();
    }
  }
}

let lastCanvasDisplaySize = -1;
function resizeCanvasDisplay() {
  const container = canvas.parentElement;
  const style = getComputedStyle(container);
  const padX = parseFloat(style.paddingLeft) + parseFloat(style.paddingRight);
  const padY = parseFloat(style.paddingTop) + parseFloat(style.paddingBottom);
  const availW = container.clientWidth - padX;
  const availH = container.clientHeight - padY;
  const size = Math.max(0, Math.floor(Math.min(availW, availH)));
  if (size !== lastCanvasDisplaySize) {
    lastCanvasDisplaySize = size;
    canvas.style.width = size + 'px';
    canvas.style.height = size + 'px';
  }
}

window.addEventListener('resize', resizeCanvasDisplay);

// Periodic loop for canvas redraw
function animationLoop() {
  resizeCanvasDisplay();
  drawGrid();
  requestAnimationFrame(animationLoop);
}

function fetchConfig() {
  fetch('/config')
    .then(res => res.json())
    .then(data => {
      config = { ...config, ...data };
      console.log('Loaded config:', config);
      updateRobotListUI();
    })
    .catch(err => console.error('Failed to load config:', err));
}

function fetchReservationConfig() {
  fetch('/reservation_config')
    .then(res => res.json())
    .then(data => {
      if (data && data.safe_sets) {
        reservationConfig = data;
        fitViewToConfig();
        console.log('Loaded reservation config:', reservationConfig);
      }
    })
    .catch(err => console.error('Failed to load reservation config:', err));
}

function fetchMap() {
  fetch('/map')
    .then(res => res.json())
    .then(data => {
      if (data && data.info) {
        mapData = data;
        fitViewToConfig();
        console.log('Loaded map:', mapData);
      }
    })
    .catch(err => console.error('Failed to load map:', err));
}
// Boot application
resizeCanvasDisplay();
fetchConfig();
fetchReservationConfig();
fetchMap();
initSSE();
animationLoop();
