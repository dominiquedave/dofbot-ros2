# usage (inside sim container): place X Y [YAW]  -- teleport the cube (metres, rad)
gz service -s /world/dofbot_table/set_pose --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 2000 \
  --req "name: \"red_cube\", position: {x: $1, y: $2, z: 0.0151}, orientation: {z: $(python3 -c "import math;print(math.sin(${3:-0}/2))"), w: $(python3 -c "import math;print(math.cos(${3:-0}/2))")}" >/dev/null
