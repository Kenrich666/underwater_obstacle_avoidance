# Resource provenance

This package contains configuration and assets extracted from the local
EROAS-derived simulation environment, not complete external dependency packages.

- `urdf/rexrov2_template.xacro`, `rexrov2_base.xacro`, and
  `rexrov2_sensors.xacro` derive from UUV Simulator Authors' RexROV2 descriptions
  with the sonar integration present in AIRLabIISc/EROAS. Original Apache-2.0
  notices are preserved. External RexROV2 mesh and actuator files remain in the
  official dependency.
- `urdf/camera_snippets.xacro` derives from the UUV Simulator camera description
  with the existing 1920x1080 default. Its Apache-2.0 notice is preserved.
- `urdf/sonar_blueview_p900.xacro` derives from the official NPS multibeam sonar
  package (Apache-2.0), with the configuration distributed by EROAS. External
  sonar meshes and compiled C++/CUDA plugins remain official dependencies.
- `scripts/template_pid_controller.py` adapts the official UUV PID entry point
  under Apache-2.0; control mathematics are provided by the external package.
- The six `models/uoa_cube_soft_*` directories contain the exact model
  configuration, collision/visual geometry and meshes from EROAS
  `uuv_simulator/uuv_gazebo_worlds/models/obstacles/CubeSoft_*`. Only model names
  were changed to avoid collisions. EROAS commit:
  `eef3e66297886bfb4ec32516bdab077d1a94d052`.
- `worlds/obstacle_course.world` preserves the current hybrid_sonar_planner
  layout with 14 static obstacles; the model URIs now refer to this package.

Sources:

- https://github.com/AIRLabIISc/EROAS
- https://github.com/uuvsimulator/rexrov2
- https://github.com/Field-Robotics-Lab/uuv_simulator
- https://github.com/Field-Robotics-Lab/nps_uw_multibeam_sonar

The Apache-2.0 license text is included in `licenses/Apache-2.0.txt`. The package's
MIT metadata does not relicense third-party content. EROAS does not provide an
independent license statement for these obstacle meshes; confirm their upstream
terms before redistribution outside your research environment.
