#!/bin/bash
# Build fixes applied to the copies of the repo packages inside the image.
set -e
# 1) my_moveit_context / tacbot include headers of moveit_ros_planning
#    (constraint_sampler_manager_loader, planning_scene_monitor) without
#    declaring it; with a source-built MoveIt the include dir is not found.
for p in my_moveit_context tacbot; do
  sed -i '0,/moveit_core/s//moveit_core\n    moveit_ros_planning/' /ws/src/$p/CMakeLists.txt
  sed -i '0,/<depend>moveit_core<\/depend>/s//<depend>moveit_core<\/depend>\n  <depend>moveit_ros_planning<\/depend>/' /ws/src/$p/package.xml
done
grep -n moveit_ros_planning /ws/src/my_moveit_context/CMakeLists.txt /ws/src/tacbot/CMakeLists.txt
