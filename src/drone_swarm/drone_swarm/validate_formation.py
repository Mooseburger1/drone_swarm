"""Formation validation experiments for the closed-loop drone swarm.

Runs a fixed, repeatable experiment against the running closed-loop swarm
(swarm_full.launch.py) and records, from the simulator's ground-truth /tf
poses, the three inter-drone separations d_12, d_13 and d_23, the formation
centroid, and the formation heading (direction from the centroid to the lead
drone, drone_1). Every phase lasts a fixed time, because the formation keeps
a small residual oscillation and never settles exactly.

Both experiments start the same way: the default goal (centroid (0, 0, 1) m,
heading 0 deg) is commanded and /swarm_reset is called, so the drones start
at rest from the model's scattered initial positions (t = 0 is the reset)
and converge to hover. Then:

  experiment:=translation_gust (default)
    2. A new 3D goal is published (default centroid (3, 2, 2) m, heading 0).
    3. /swarm_disturb applies a velocity impulse to drone_1 (wind gust).

  experiment:=rotation
    2+. At the same hover position, the formation heading is stepped through
        heading_steps_deg (default 60, 120, 180 deg), one step per phase.
        Each drone flies straight toward its rotated slot, so separations
        shrink during a turn; the plots mark the safety-barrier distance.

Outputs, written to <output_dir>/<timestamp>_<experiment>/:
  data.csv                time [s], d_12, d_13, d_23 [m], centroid x, y, z
                          [m], formation heading [deg]
  separation_full.png     whole run: separations, 2 m target, +/- tolerance
                          band (the RViz2 "green" band), event markers
  separation_<event>.png  close-up after each event (translation_gust only)
  heading.png             formation heading vs. commanded (rotation only)
  summary.txt             per-phase settling, steady-state and peak metrics

Usage (inside the container, with swarm_full.launch.py already running):
  ros2 run drone_swarm validate_formation
  ros2 run drone_swarm validate_formation --ros-args -p experiment:=rotation
Optional parameters: phase_duration_s (12.0), goal_xyz ([3.0, 2.0, 2.0]),
heading_steps_deg ([60.0, 120.0, 180.0]), output_dir (/ros2_ws/results).
"""


from __future__ import annotations


import csv
import dataclasses
import datetime
import itertools
import math
import os
import time


import matplotlib

matplotlib.use('Agg')  # Render to files; no display needed.
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
import rclpy  # noqa: E402
from rclpy.node import Node  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from std_srvs.srv import Trigger  # noqa: E402
from tf2_msgs.msg import TFMessage  # noqa: E402


from drone_swarm import constants  # noqa: E402


EXPERIMENTS = ('translation_gust', 'rotation')
# Drone pairs (i, j) whose separation d_ij is recorded, in plotting order.
DRONE_PAIRS: tuple[tuple[str, str], ...] = tuple(
    itertools.combinations(constants.DRONE_NAMES, 2)
)
LEAD_DRONE = constants.DRONE_NAMES[0]
# Length of the window used to measure steady-state error [s].
STEADY_STATE_WINDOW_S = 3.0
# Time shown before an event in the close-up plots [s].
CLOSE_UP_LEAD_S = 1.0
# Heading is considered settled within this error [deg].
HEADING_TOLERANCE_DEG = 2.0


@dataclasses.dataclass
class Phase:
  """One fixed-length segment of the experiment, started by an event."""

  label: str        # Shown in plots and the summary.
  start_s: float    # Event time, seconds since reset.
  goal_xyz: tuple[float, float, float]
  heading_deg: float
  file_tag: str     # Used for close-up plot file names.




def pair_label(pair: tuple[str, str]) -> str:
  """Returns a short label such as 'd_12' for the pair ('drone_1', 'drone_2')."""
  return 'd_' + ''.join(name.split('_')[-1] for name in pair)




def wrap_deg(angle_deg: np.ndarray | float) -> np.ndarray | float:
  """Wraps angles to (-180, 180] degrees."""
  return -((-np.asarray(angle_deg) + 180.0) % 360.0 - 180.0)




def settling_time_s(times_s: np.ndarray, outside: np.ndarray) -> float | None:
  """Time from the first sample until `outside` stays False to the end.

  Args:
    times_s: (N,) sample times of one phase, in seconds.
    outside: (N,) True where the quantity is outside its tolerance.

  Returns:
    Settling time in seconds after times_s[0], or None if still outside at
    the end of the phase.
  """
  if not np.any(outside):
    return 0.0
  last_outside = int(np.flatnonzero(outside)[-1])
  if last_outside + 1 >= len(times_s):
    return None
  return float(times_s[last_outside + 1] - times_s[0])




class FormationValidator(Node):
  """Runs a validation experiment and logs separations and heading."""

  def __init__(self):
    super().__init__('validate_formation')
    self.declare_parameter('experiment', 'translation_gust')
    self.declare_parameter('phase_duration_s', 12.0)
    self.declare_parameter('goal_xyz', [3.0, 2.0, 2.0])
    self.declare_parameter('heading_steps_deg', [60.0, 120.0, 180.0])
    self.declare_parameter('output_dir', '/ros2_ws/results')

    self._positions_m: dict[str, np.ndarray] = {}
    self._recording = False
    self._t0_s: float | None = None
    self._samples: list[tuple[float, ...]] = []

    self._goal_pub = self.create_publisher(
        PoseStamped, constants.GOAL_POSE_TOPIC, 10
    )
    self.create_subscription(TFMessage, '/tf', self._on_tf, 100)
    self._reset_client = self.create_client(Trigger, '/swarm_reset')
    self._disturb_client = self.create_client(Trigger, '/swarm_disturb')

  # ---------------------------------------------------------------- logging

  def _on_tf(self, msg: TFMessage) -> None:
    """Stores each drone's world position; logs one sample per sim step.

    The simulator publishes all drones in one TFMessage per step, so every
    logged sample uses positions from the same simulation instant.
    """
    stamp_s = None
    for transform in msg.transforms:
      if transform.header.frame_id != constants.WORLD_FRAME:
        continue
      drone_name = transform.child_frame_id.split('/')[0]
      if drone_name not in constants.DRONE_NAMES:
        continue
      trans = transform.transform.translation
      self._positions_m[drone_name] = np.array([trans.x, trans.y, trans.z])
      stamp = transform.header.stamp
      stamp_s = stamp.sec + 1e-9 * stamp.nanosec

    if (
        not self._recording
        or stamp_s is None
        or self._t0_s is None
        or len(self._positions_m) < len(constants.DRONE_NAMES)
    ):
      return
    distances_m = [
        float(np.linalg.norm(self._positions_m[j] - self._positions_m[i]))
        for i, j in DRONE_PAIRS
    ]
    centroid_m = np.mean(list(self._positions_m.values()), axis=0)
    # Formation heading: direction from the centroid to the lead drone, which
    # sits on the formation frame's +x axis (slot offset (2/sqrt(3), 0, 0)).
    lead_m = self._positions_m[LEAD_DRONE] - centroid_m
    heading_deg = math.degrees(math.atan2(lead_m[1], lead_m[0]))
    self._samples.append(
        (stamp_s - self._t0_s, *distances_m, *centroid_m, heading_deg))

  # ------------------------------------------------------- ROS interaction

  def _now_s(self) -> float:
    return self.get_clock().now().nanoseconds * 1e-9

  def _spin_for(self, duration_s: float) -> None:
    """Processes callbacks (recording /tf) for duration_s of wall time."""
    end_s = time.monotonic() + duration_s
    while time.monotonic() < end_s:
      rclpy.spin_once(self, timeout_sec=0.05)

  def _check_controller_running(self) -> None:
    """Fails early if the formation controller node is not running."""
    deadline = time.monotonic() + 5.0  # Node discovery can take a few s.
    while 'swarm_controller' not in self.get_node_names():
      if time.monotonic() > deadline:
        raise RuntimeError(
            'swarm_controller is not running. Start the closed-loop demo '
            'with: ros2 launch drone_swarm swarm_full.launch.py'
        )
      self._spin_for(0.2)
    # The controller's /goal_pose subscription must be connected before the
    # first goal is sent, or that goal is silently lost and the swarm keeps
    # the previous run's goal.
    while self._goal_pub.get_subscription_count() == 0:
      if time.monotonic() > deadline + 5.0:
        raise RuntimeError('swarm_controller is not subscribed to '
                           f'{constants.GOAL_POSE_TOPIC}.')
      self._spin_for(0.2)

  def _call_trigger(self, client, name: str) -> float:
    """Calls a Trigger service; returns the ROS time (s) of the request.

    The request time is used (not the response time) because the simulator
    applies the event before its reply arrives, so samples logged between
    the two already show the event.
    """
    if not client.wait_for_service(timeout_sec=10.0):
      raise RuntimeError(
          f'{name} is not available. Is swarm_full.launch.py running?'
      )
    request_time_s = self._now_s()
    future = client.call_async(Trigger.Request())
    rclpy.spin_until_future_complete(self, future, timeout_sec=10.0)
    if future.result() is None or not future.result().success:
      raise RuntimeError(f'{name} call failed.')
    self.get_logger().info(f'{name}: {future.result().message}')
    return request_time_s

  def _publish_goal(self, goal_xyz, heading_deg: float,
                    repeats: int = 1) -> float:
    """Publishes a goal centroid and heading; returns the publish time."""
    goal = PoseStamped()
    goal.header.frame_id = constants.WORLD_FRAME
    goal.header.stamp = self.get_clock().now().to_msg()
    (goal.pose.position.x, goal.pose.position.y,
     goal.pose.position.z) = (float(v) for v in goal_xyz)
    half_yaw = math.radians(heading_deg) / 2.0  # Yaw-only quaternion.
    goal.pose.orientation.z = math.sin(half_yaw)
    goal.pose.orientation.w = math.cos(half_yaw)
    publish_time_s = self._now_s()
    for _ in range(repeats):  # Repeat if the subscriber may still be joining.
      self._goal_pub.publish(goal)
      self._spin_for(0.1)
    return publish_time_s

  # ------------------------------------------------------------ experiment

  def run(self) -> str:
    """Runs the selected experiment; returns the output directory."""
    experiment = str(self.get_parameter('experiment').value)
    if experiment not in EXPERIMENTS:
      raise ValueError(f'experiment must be one of {EXPERIMENTS}')
    phase_s = float(self.get_parameter('phase_duration_s').value)
    hover_xyz = tuple(float(v) for v in constants.DEFAULT_GOAL_XYZ)

    self._check_controller_running()
    self._publish_goal(hover_xyz, 0.0, repeats=5)

    # Phase 1 (both experiments): scattered start -> hover.
    self._t0_s = self._call_trigger(self._reset_client, '/swarm_reset')
    self._recording = True
    phases = [Phase('Reset', 0.0, hover_xyz, 0.0, 'reset')]
    self.get_logger().info(f'Phase 1: converging to hover ({phase_s:.0f} s)')
    self._spin_for(phase_s)

    if experiment == 'translation_gust':
      goal_xyz = tuple(float(v) for v in self.get_parameter('goal_xyz').value)
      t = self._publish_goal(goal_xyz, 0.0) - self._t0_s
      phases.append(Phase(f'New 3D goal {goal_xyz}', t, goal_xyz, 0.0, 'goal'))
      self.get_logger().info(f'Phase 2: new goal {goal_xyz} ({phase_s:.0f} s)')
      self._spin_for(phase_s)

      t = self._call_trigger(self._disturb_client, '/swarm_disturb')
      phases.append(Phase('Gust on drone 1', t - self._t0_s, goal_xyz, 0.0,
                          'gust'))
      self.get_logger().info(f'Phase 3: gust recovery ({phase_s:.0f} s)')
      self._spin_for(phase_s)
    else:
      steps = [float(v) for v in self.get_parameter('heading_steps_deg').value]
      for k, heading_deg in enumerate(steps, start=2):
        t = self._publish_goal(hover_xyz, heading_deg) - self._t0_s
        phases.append(Phase(f'Heading {heading_deg:.0f} deg', t, hover_xyz,
                            heading_deg, f'heading_{heading_deg:.0f}'))
        self.get_logger().info(
            f'Phase {k}: heading {heading_deg:.0f} deg ({phase_s:.0f} s)')
        self._spin_for(phase_s)
    self._recording = False

    if not self._samples:
      raise RuntimeError('No /tf data was recorded from the simulator.')
    return self._write_outputs(experiment, np.array(self._samples), phases)

  # --------------------------------------------------------------- outputs

  def _write_outputs(self, experiment: str, data: np.ndarray,
                     phases: list[Phase]) -> str:
    """Writes the CSV, plots and the metrics summary."""
    out_dir = os.path.join(
        str(self.get_parameter('output_dir').value),
        datetime.datetime.now().strftime('%Y%m%d_%H%M%S') + '_' + experiment,
    )
    os.makedirs(out_dir, exist_ok=True)

    n_pairs = len(DRONE_PAIRS)
    times_s = data[:, 0]
    distances_m = data[:, 1:1 + n_pairs]
    centroids_m = data[:, 1 + n_pairs:4 + n_pairs]
    heading_deg = data[:, 4 + n_pairs]
    labels = [pair_label(pair) for pair in DRONE_PAIRS]
    rotation = experiment == 'rotation'

    with open(os.path.join(out_dir, 'data.csv'), 'w', newline='') as f:
      writer = csv.writer(f)
      writer.writerow(['time_s'] + [f'{label}_m' for label in labels]
                      + ['centroid_x_m', 'centroid_y_m', 'centroid_z_m',
                         'heading_deg'])
      for row in data:
        writer.writerow([f'{row[0]:.3f}'] + [f'{v:.4f}' for v in row[1:]])

    events = phases[1:]  # Phase 1 starts at the reset, t = 0.
    _plot_separations(
        times_s, distances_m, labels, events,
        os.path.join(out_dir, 'separation_full.png'),
        title=('Inter-drone separation: hover and heading steps' if rotation
               else 'Inter-drone separation: hover, 3D goal change, and gust'),
        show_barrier=rotation,
    )
    if rotation:
      _plot_heading(times_s, heading_deg, phases,
                    os.path.join(out_dir, 'heading.png'))
    else:
      for k, phase in enumerate(events, start=1):
        end_s = phases[k + 1].start_s if k + 1 < len(phases) else times_s[-1]
        window = ((times_s >= phase.start_s - CLOSE_UP_LEAD_S)
                  & (times_s <= end_s))
        _plot_separations(
            times_s[window], distances_m[window], labels, [phase],
            os.path.join(out_dir, f'separation_{phase.file_tag}.png'),
            title=f'Inter-drone separation: response to {phase.label}',
        )

    summary = _summarize(experiment, times_s, distances_m, centroids_m,
                         heading_deg, labels, phases)
    with open(os.path.join(out_dir, 'summary.txt'), 'w') as f:
      f.write(summary)
    self.get_logger().info('\n' + summary)
    return out_dir




def _mark_events(ax, events: list[Phase]) -> None:
  """Draws a vertical line for each event, cycling line styles."""
  for event, style in zip(events, itertools.cycle((':', '-.', (0, (5, 2))))):
    ax.axvline(event.start_s, color='gray', linestyle=style, linewidth=1.2,
               label=event.label)


def _plot_separations(
    times_s: np.ndarray,
    distances_m: np.ndarray,
    labels: list[str],
    events: list[Phase],
    path: str,
    title: str,
    show_barrier: bool = False,
) -> None:
  """Plots d_ij(t) with the 2 m target, tolerance band and event markers."""
  target = constants.TARGET_SEPARATION_M
  tol = constants.EQUILIBRIUM_TOLERANCE_M

  fig, ax = plt.subplots(figsize=(8, 4.5), dpi=150)
  ax.axhspan(target - tol, target + tol, color='tab:green', alpha=0.12,
             label=f'±{tol:.2f} m tolerance')
  ax.axhline(target, color='black', linestyle='--', linewidth=1.2,
             label=f'Target d* = {target:.1f} m')
  if show_barrier:
    ax.axhline(constants.SAFETY_ACTIVATION_M, color='tab:red', linestyle=':',
               linewidth=1.2,
               label=f'Barrier activates ({constants.SAFETY_ACTIVATION_M} m)')
  for k, label in enumerate(labels):
    ax.plot(times_s, distances_m[:, k], linewidth=1.6,
            label=label.replace('d_', 'd$_{') + '}$')
  _mark_events(ax, events)
  ax.set_xlabel('Time since reset (s)')
  ax.set_ylabel('Separation (m)')
  ax.set_title(title)
  ax.set_xlim(times_s[0], times_s[-1])
  ax.grid(True, alpha=0.3)
  ax.legend(loc='best', fontsize=8)
  fig.tight_layout()
  fig.savefig(path)
  plt.close(fig)


def _plot_heading(times_s: np.ndarray, heading_deg: np.ndarray,
                  phases: list[Phase], path: str) -> None:
  """Plots the measured formation heading against the commanded heading."""
  commanded = np.zeros_like(times_s)
  for phase in phases:
    commanded[times_s >= phase.start_s] = phase.heading_deg
  # Unwrap the measurement so a 180 deg command does not jump to -180.
  measured = np.degrees(np.unwrap(np.radians(heading_deg)))
  measured += 360.0 * np.round((commanded[-1] - measured[-1]) / 360.0)

  fig, ax = plt.subplots(figsize=(8, 4.5), dpi=150)
  ax.step(times_s, commanded, where='post', color='black', linestyle='--',
          linewidth=1.2, label='Commanded heading ψ$_g$')
  ax.plot(times_s, measured, color='tab:purple', linewidth=1.6,
          label='Measured formation heading')
  _mark_events(ax, phases[1:])
  ax.set_xlabel('Time since reset (s)')
  ax.set_ylabel('Heading (deg)')
  ax.set_title('Formation heading (centroid → drone 1) vs. command')
  ax.set_xlim(times_s[0], times_s[-1])
  ax.grid(True, alpha=0.3)
  ax.legend(loc='best', fontsize=8)
  fig.tight_layout()
  fig.savefig(path)
  plt.close(fig)




def _summarize(
    experiment: str,
    times_s: np.ndarray,
    distances_m: np.ndarray,
    centroids_m: np.ndarray,
    heading_deg: np.ndarray,
    labels: list[str],
    phases: list[Phase],
) -> str:
  """Computes per-phase settling, steady-state and peak metrics as text."""
  target = constants.TARGET_SEPARATION_M
  tol = constants.EQUILIBRIUM_TOLERANCE_M
  errors_m = distances_m - target
  rotation = experiment == 'rotation'

  def fmt_time(value: float | None) -> str:
    return 'did not settle' if value is None else f'{value:.2f} s'

  lines = [
      f'Formation validation summary ({experiment})',
      f'Target separation d* = {target:.2f} m, tolerance = ±{tol:.2f} m',
      f'Samples: {len(times_s)}, duration {times_s[-1]:.1f} s',
      '   Initial separations: ' + ', '.join(
          f'{label} = {distances_m[0, k]:.3f} m'
          for k, label in enumerate(labels)),
  ]
  for k, phase in enumerate(phases):
    end_s = phases[k + 1].start_s if k + 1 < len(phases) else np.inf
    in_phase = (times_s >= phase.start_s) & (times_s < end_s)
    t, err = times_s[in_phase], errors_m[in_phase]
    lines += ['', f'{k + 1}. {phase.label} at t = {phase.start_s:.2f} s '
              f'(goal {phase.goal_xyz} m, heading {phase.heading_deg:.0f} deg)']

    if k > 0:  # Peak response to the event (phase 1 starts far from 2 m).
      for j, label in enumerate(labels):
        peak = int(np.argmax(np.abs(err[:, j])))
        lines.append(
            f'   {label}: peak error {err[peak, j] * 1000:+.0f} mm at '
            f'{t[peak] - phase.start_s:.2f} s after event; range '
            f'{distances_m[in_phase, j].min():.3f}-'
            f'{distances_m[in_phase, j].max():.3f} m')
    closest = float(distances_m[in_phase].min())
    lines.append(
        f'   Closest approach: {closest:.3f} m '
        + ('(safety barrier active)' if closest < constants.SAFETY_ACTIVATION_M
           else f'(barrier not reached, activates at '
                f'{constants.SAFETY_ACTIVATION_M} m)'))
    lines.append('   Separation settling time (all links within tolerance): '
                 + fmt_time(settling_time_s(
                     t, np.any(np.abs(err) > tol, axis=1))))
    if rotation and k > 0:
      head_err = wrap_deg(heading_deg[in_phase] - phase.heading_deg)
      lines.append(
          f'   Heading settling time (within ±{HEADING_TOLERANCE_DEG:.0f} '
          'deg): ' + fmt_time(settling_time_s(
              t, np.abs(head_err) > HEADING_TOLERANCE_DEG)))

    window = in_phase & (times_s >= t[-1] - STEADY_STATE_WINDOW_S)
    lines.append(f'   Steady state, last {STEADY_STATE_WINDOW_S:.0f} s of '
                 'phase (mean error, max |error|):')
    for j, label in enumerate(labels):
      lines.append(f'     {label}: {np.mean(errors_m[window, j]) * 1000:+.1f}'
                   f' mm, {np.max(np.abs(errors_m[window, j])) * 1000:.1f} mm')
    centroid = np.mean(centroids_m[window], axis=0)
    lines.append(f'   Centroid (mean): ({centroid[0]:.3f}, {centroid[1]:.3f}, '
                 f'{centroid[2]:.3f}) m')
    if rotation:
      head_err = wrap_deg(heading_deg[window] - phase.heading_deg)
      lines.append(f'   Heading error (mean): {np.mean(head_err):+.2f} deg')
  return '\n'.join(lines) + '\n'




def main(args=None) -> None:
  """Entry point for `ros2 run drone_swarm validate_formation`."""
  rclpy.init(args=args)
  node = FormationValidator()
  try:
    out_dir = node.run()
    node.get_logger().info(f'Results written to {out_dir}')
  finally:
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
  main()
