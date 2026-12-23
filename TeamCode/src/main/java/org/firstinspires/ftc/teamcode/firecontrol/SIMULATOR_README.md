# BIOBUZZ Pollen Simulator Guide

This guide explains the browser simulator in [BioBuzzPollenSimulator.html](BioBuzzPollenSimulator.html): its inputs, shot search, HIVE geometry, result checks, and CSV export. The simulator is a physics and lookup-table design tool. It does not command the robot.

## Open and run it

Open `BioBuzzPollenSimulator.html` in a desktop browser. Enter or confirm the visible robot and physics inputs, then choose **Run simulation**. The page searches each requested distance across the hood-angle range. It reports progress while searching and while checking the trajectories.

When it finishes, the page shows:

- The number of reachable distances and the farthest reachable distance.
- A distance-versus-RPM chart.
- A side view of the trajectory, tilted HIVE opening, and cell depth for the selected row.
- The generated lookup rows and a validation summary.
- A **Download CSV** button.

Click a table row to display that shot's trajectory and clearances. An unreachable row has no RPM or angle to plot.

## Inputs shown in the page

All distances used for the lookup range are in inches. Physics dimensions are in SI units unless the field says otherwise.

| Input | Default | What it changes |
| --- | ---: | --- |
| Flywheel diameter | 0.072 m | Wheel surface speed used to calculate pollen exit speed. |
| Ball exit height | 0.317 m | Height of the pollen center at launch. |
| Slip factor | 0.45 | Exit speed divided by flywheel surface speed. Tune from measured shots. |
| Lowest hood angle | 60° | Lowest angle tested by the search. |
| Highest hood angle | 85° | Highest angle tested. The page caps this at 85° to keep the shot moving forward. |
| Angle step | 1° | Angle search spacing. Smaller steps take longer and sample more angles. |
| Drag coefficient | 0.50 | Air-drag estimate for the perforated pollen. |
| Magnus coefficient | 0.20 | Topspin lift coefficient. |
| Air density | 1.225 kg/m³ | Air density used by the force model. |
| RPM search min / max | 850 / 6000 RPM | Bounds for the RPM search at each distance. |
| Distance start / end / step | 20 / 110 / 2 in | Range and spacing of lookup rows. These defaults produce 46 distances. |
| Simulation time step | 0.0001 s | RK4 integration step. Smaller steps improve numerical resolution and increase runtime. |
| RPM search iterations | 20 | Binary-search precision. More iterations refine the threshold and increase runtime. |
| Flight time limit | 5 s | Stops a trajectory search after this duration. |

The game constants and HIVE orientation inputs are stored as hidden fields in the HTML. They are not editable in the page. To change those values, update the corresponding defaults in `BioBuzzPollenSimulator.html`, then rerun the simulation. Current built-in geometry includes pollen mass 0.02495 kg, diameter 0.07112 m, HIVE center height 1.51257 m, opening width 0.508 m, opening length 0.3556 m, cell depth 0.3048 m, and inclination 30° from vertical. The pivot height is 1.11633 m and cell spacing is 0.47752 m.

The hidden orientation defaults place the launcher at (−1, 0) and the HIVE target at (0, 0), in the simulator's field coordinate frame. The lean bearing is 0°. The opening’s upper edge therefore leans forward for this default shot direction. The simulator resolves the lean relative to the launcher-to-HIVE direction; update the hidden launcher, target, or bearing values if the modeled approach changes.

## How a shot is calculated

### Launch speed and flight

The launch speed estimate is:

`exit speed = slip factor × RPM × π × flywheel diameter ÷ 60`

The simulator splits that speed into horizontal and vertical components using the hood angle. It integrates the trajectory with a fourth-order Runge–Kutta (RK4) step. Each step applies gravity, drag, and topspin Magnus force.

For topspin, the lift acceleration acts toward the downward side of the path. The model uses:

`k = 0.5 × air density × ball area ÷ ball mass`

`aₓ = −k × v × (Cᴅ × vₓ − Cₘ × v_z)`

`a_z = −9.81 − k × v × (Cₘ × vₓ + Cᴅ × v_z)`

Here, `v = √(vₓ² + v_z²)`, `Cᴅ` is the drag coefficient, and `Cₘ` is the Magnus coefficient. Magnus lift is included once in these acceleration components.

### Find the lowest feasible RPM

At each distance and tested hood angle, the simulator:

1. Tries the minimum RPM.
2. If that shot does not clear the opening, checks the maximum RPM.
3. If the maximum is feasible, binary-searches between the bounds for the lowest feasible RPM.
4. Finds the upper end of the contiguous feasible RPM band for the tolerance estimate.
5. Compares the result across hood angles and keeps the shot with the lowest RPM.

Feasibility requires a descending crossing of the tilted opening plane, complete ball clearance at the front and back of the cell, and clearance from the opening edges. When RPMs are tied within 0.01, the search prefers the shot with more combined top/bottom clearance.

This search assumes the tested RPMs form a useful monotonic boundary for binary search. Treat the output as a candidate solution and check it against the validation summary and real shots.

## HIVE geometry and clearance

The opening is modeled as a rectangular plane inclined 30° from vertical. Its orientation is resolved relative to the shot direction using the hidden launcher position, HIVE target position, and lean bearing. The simulator projects the ball center into the opening's coordinates:

- The opening-length coordinate measures clearance toward the bottom and top edges.
- The opening-width coordinate measures clearance toward the left and right edges.
- The plane-normal coordinate tracks passage through the cell depth.

The pollen radius is subtracted from the available opening width and length. The trajectory is checked through the entire 12-inch cell depth, not only at the opening face. The shot must cross the opening plane while descending and remain inside the radius-adjusted boundaries through the cell.

The side-view diagram draws the trajectory, front opening, cell depth, pivot marker, and the ball at the opening-plane crossing. The details below it report the plane-crossing location and remaining bottom, top, left, and right clearance. Clearances are for the ball after accounting for its radius; a negative value means the ball overlaps an edge.

## Reading validation results

After the search, the status line reports:

- Reachable and unreachable rows.
- A second trajectory pass using half the configured time step for each reachable row.
- Midpoint checks between adjacent reachable table rows, using the average RPM and hood angle.
- The largest adjacent RPM change and any changes over 15%.
- The difference between the normal-step and half-step opening intersection points.

The midpoint check tests linear interpolation; it does not adjust the table. If midpoint shots fail, do not assume the entries between the rows are safe. Add closer distance samples or validate and tune those distances on the robot. Large RPM jumps also deserve a closer look.

An unreachable distance means no tested angle and RPM between the configured bounds produced a valid passage. It may be outside the robot's physical range, or the input geometry/physics may need calibration. Increase the maximum RPM only if the robot can safely reach it. Do not raise the angle limit beyond the forward-shot cap just to force a result.

## Exporting and using the CSV

Click **Download CSV** after the run. The CSV contains:

`distance_in, flywheel_rpm, hood_angle_deg, rpm_low_pct, rpm_high_pct, reachable`

Each lookup row has one record. Unreachable rows have blank RPM, angle, and tolerance fields with `reachable=false`. For reachable rows, `rpm_low_pct` is currently 0 because the selected RPM is the lowest feasible point. `rpm_high_pct` is the percentage from that selected RPM to the upper edge of the contiguous feasible band at the selected hood angle.

To transfer a table into robot code, inspect all unreachable rows and the validation summary first. Check exact rows and distances between rows. Convert hood angle to the measured hood-servo mapping separately; the CSV exports angle, not servo position. The firecontrol main guide covers the current robot lookup integration and hardware tuning steps.

## Model limits

- The simulator uses a fixed launch height while searching hood angles; the exit-height input does not automatically change with angle.
- It models a stationary launcher. Robot velocity, turret motion, feed latency, and Shoot-On-The-Move lead are not included.
- Slip, drag, Magnus coefficient, and the idealized pollen geometry require measured calibration.
- The rectangular opening and cell depth are simplified geometry. Confirm tilt direction and dimensions against the current official field drawing and physical HIVE.
- Simulator feasibility is not a guarantee of match success. Verify against real pollen, actual RPM, battery voltage, servo linkage, and field measurements.
