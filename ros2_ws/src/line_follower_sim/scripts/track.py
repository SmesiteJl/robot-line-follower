from math import atan2, cos, hypot, pi, sin


STEP = 0.025
END_STEPS = 16
SECTIONS = {
    "straight": [(80, 0.0)],
    "bend": [(80, 0.40)],
    "wave": [(25, 0.32), (50, -0.32), (25, 0.32)],
}


def centerline(shape: str) -> list[tuple[float, float]]:
    x, y = 0.0, 0.0
    points = [(x, y)]
    end = (END_STEPS, 0.0)
    for count, angle in [end, *SECTIONS[shape], end]:
        for i in range(count):
            yaw = angle * sin(pi * (i + 0.5) / count)
            x += STEP * cos(yaw)
            y += STEP * sin(yaw)
            points.append((x, y))
    return points


def _segments(points, gap):
    for (x, y), (u, v) in zip(points, points[1:]):
        if not gap or u <= gap[0] or x >= gap[1]:
            yield (x, y), (u, v)
            continue
        slope = (v - y) / (u - x)
        if x < gap[0]:
            yield (x, y), (gap[0], y + slope * (gap[0] - x))
        if u > gap[1]:
            yield (gap[1], y + slope * (gap[1] - x)), (u, v)


def _stripe(name, x, y, z, length, width, yaw):
    return f'''<visual name="{name}">
      <pose>{x:.7f} {y:.7f} {z} 0 0 {yaw:.7f}</pose>
      <cast_shadows>false</cast_shadows>
      <geometry><box><size>{length:.7f} {width} 0.001</size></box></geometry>
      <material>
        <ambient>0 0 0 1</ambient>
        <diffuse>0 0 0 1</diffuse>
        <specular>0 0 0 1</specular>
      </material>
    </visual>'''


def world(case: dict) -> str:
    points = centerline(case["shape"])
    finish_x, finish_y = points[-1]
    path = [(-0.3, 0.0)]
    if case["shape"] != "straight":
        path.extend(points[END_STEPS:len(points) - END_STEPS])
    path.append(points[-1])

    stripes = []
    for i, ((x, y), (u, v)) in enumerate(_segments(path, case.get("gap"))):
        yaw = atan2(v - y, u - x)
        length = hypot(u - x, v - y) + (0.002 if y != v else 0.0)
        z = 0.0005 if i % 2 == 0 else 0.0009
        stripes.append(_stripe(f"line_{i}", (x + u) / 2, (y + v) / 2,
                               z, length, case["width"], yaw))
    stripes.append(_stripe("finish", finish_x, finish_y, 0.0015, 0.12, 0.40, 0))
    markings = "\n".join(stripes)

    return f'''<sdf version="1.9"><world name="track">
  <physics name="dart" type="dart">
    <max_step_size>0.002</max_step_size>
    <real_time_factor>1</real_time_factor>
  </physics>
  <plugin filename="gz-sim-physics-system" name="gz::sim::systems::Physics">
    <engine><filename>gz-physics-dartsim-plugin</filename></engine>
  </plugin>
  <plugin filename="gz-sim-user-commands-system" name="gz::sim::systems::UserCommands"/>
  <plugin filename="gz-sim-scene-broadcaster-system" name="gz::sim::systems::SceneBroadcaster"/>
  <plugin filename="gz-sim-sensors-system" name="gz::sim::systems::Sensors">
    <render_engine>ogre2</render_engine>
  </plugin>
  <scene>
    <ambient>0.8 0.8 0.8 1</ambient>
    <background>1 1 1 1</background>
    <shadows>false</shadows>
  </scene>
  <light name="sun" type="directional">
    <cast_shadows>false</cast_shadows>
    <diffuse>0.6 0.6 0.6 1</diffuse>
    <specular>0 0 0 1</specular>
    <direction>0.3 0.1 -1</direction>
  </light>
  <model name="road">
    <static>true</static>
    <link name="ground">
      <collision name="floor">
        <pose>1.5 0 -0.05 0 0 0</pose>
        <geometry><box><size>6 4 0.1</size></box></geometry>
      </collision>
      <visual name="floor">
        <pose>1.5 0 -0.05 0 0 0</pose>
        <cast_shadows>false</cast_shadows>
        <geometry><box><size>6 4 0.1</size></box></geometry>
        <material>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
          <specular>0 0 0 1</specular>
          <emissive>0.5 0.5 0.5 1</emissive>
        </material>
      </visual>
      {markings}
    </link>
  </model>
</world></sdf>'''
