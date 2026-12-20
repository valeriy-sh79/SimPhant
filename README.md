# SimPhant

SimPhant® is an engineering-focused multibody dynamics (MBD) simulation environment for building, visualizing, and solving mechanical systems. It combines CAD-based geometry, rigid-body physics, constraints, forces, springs, contacts, gears, and motion definitions in a desktop application with an interactive 3D viewport.

![SimPhant demo](./icons/Demo_Video_GIF.gif)

## Quick Links

- Source repository: [SimPhant](https://github.com/valeriy-sh79/SimPhant)
- Windows releases: [GitHub Releases](https://github.com/valeriy-sh79/SimPhant/releases)
- Documentation website: [SimPhant Docs](https://valeriy-sh79.github.io/simphant-docs/)
- Documentation source: [simphant-docs](https://github.com/valeriy-sh79/simphant-docs)
- Bug reports and feature requests: [Issue tracker](https://github.com/valeriy-sh79/SimPhant/issues)
- Project page with the latest updates: [SimPhant LinkedIn](https://www.linkedin.com/company/simphant)

## Getting Started

For most users, the fastest way to start with SimPhant is:

1. Download the latest Windows package from [GitHub Releases](https://github.com/valeriy-sh79/SimPhant/releases).
2. Launch `SimPhant.exe`.
3. Open one of the bundled models from the [Examples](./Examples/) folder to explore how real mechanisms are modeled and simulated.

If you want to inspect the implementation, modify the solver, or contribute code, use the Python source edition instead.

### Video instructions (YouTube) covering installation, working with SimPhant tools and Documentation

- [User Guide (Video)](https://youtu.be/UmAx7vWeA8s)
- [Руководство пользователя (Видео)](https://youtu.be/YOSsoQnl2pM?si=IbnJsYosDNky-SW4)

## Features

- Interactive 3D visualization powered by PyVista and PyVistaQt
- Rigid-body creation from CAD meshes and parametric primitives (Box, Sphere, Cylinder / Tube, Prism, Torus, Truncated Cone, Link) plus static infinite Plane colliders
- Integrated CAD Boolean operations: Unite, Cut Out, and Intersect
- Import of URDF models for robotic system simulations
- Robotics & Inverse Kinematics Workbench providing a complete kinematic and inverse-dynamics workflow for articulated mechanisms
- ZMP (Zero Moment Point) and CoG dynamic analysis for the robotic system stability 
- Compliant Joint Proportional-Derivative (PD) Servo: a realistic torque/force-driven actuator mode for Robotic Joints Motion
- Mass, center-of-gravity, inertia tensor, and principal-axis calculations
- Reference frames and body positioning tools
- Joints including fixed, spherical, revolute, cylindrical, prismatic, and planar joints
- Forces, torques, actuators, and electric motors
- Compression springs, torsion springs, and bushings
- Non-linear spring-damper support
- Collision and contact handling with friction options
- Analytical high-speed collision processing for parametric primitives
- Spur/helical, internal, and bevel gear constraints
- Kinematic motion functions for supported joints
- Spline curves imported from CSV/data files to drive forces, torques, and joint motions
- Multiple numerical solver and integration methods
- Simulation playback, telemetry, CSV export, and video export
- Project save/load support using `.mbd` files
- In-application logging and traceback output for desktop and packaged builds

## License

SimPhant is free and open-source software distributed under the GNU General Public License v3.0 (GPLv3). See [LICENSE.txt](./LICENSE.txt) for the full license text.

## Project Status

SimPhant is under active development. APIs, user-interface details, simulation features, and project-file formats may change between releases.

The source code is publicly available so users and contributors can inspect, use, modify, and share the software under the terms of the project license.

Follow SimPhant's LinkedIn page for release announcements, new solver features, modeling tutorials, and benchmark demonstrations:

- Public page: [LinkedIn](https://www.linkedin.com/company/simphant)

## Choose Your Edition

SimPhant is available in two forms:

1. **Windows executable edition** for users who want to launch SimPhant directly without installing Python or managing Python packages.
2. **Python source edition** for users who have Python installed and want to run, inspect, or develop the project from source.

Both editions provide the same core application and simulation features. Each edition also includes an [Examples](./Examples/) folder with ready-to-run `.mbd` reference models. The Windows executable edition is the recommended option for users who only want to run SimPhant.

## Windows Executable Edition

The Windows executable edition is intended for users who do not want to install Python. It is distributed as a packaged application containing the runtime, required dependencies, and bundled example models.

### Requirements

- Windows 10 or newer, 64-bit
- Graphics hardware and drivers capable of running the Qt/PyVista OpenGL viewport
- A downloaded SimPhant release package
- No separate Python installation required

### Installation

1. Download the latest Windows package from [GitHub Releases](https://github.com/valeriy-sh79/SimPhant/releases).
2. Extract the release `.zip` into a writable folder on your PC.
3. Open the extracted package. It includes `SimPhant.exe` and an [Examples](./Examples/) folder with sample `.mbd` models covering classical physical and engineering mechanisms.
4. Run `SimPhant.exe`.
5. If Windows SmartScreen shows a warning, confirm that the package came from the official SimPhant release page before choosing **More info** -> **Run anyway**.

### Launching SimPhant

The packaged build launches the same application as the Python source edition. Application logs and telemetry CSV exports are saved in the current project folder or in a user-defined working directory, if one is set. The bundled [Examples](./Examples/) models are immediately available after installation and can be used to explore reference mechanisms and learn how they are built in SimPhant.

### Recommended First Steps

1. Start SimPhant.
2. Open one of the bundled `.mbd` files from the [Examples](./Examples/) folder.
3. Run the model and inspect the scene, project tree, and telemetry workflow.
4. Use the public documentation site for guided explanations of the main modeling and simulation features.

### Executable Releases

All public Windows packages are published on the [SimPhant Releases page](https://github.com/valeriy-sh79/SimPhant/releases). Each release should provide the source snapshot and a downloadable Windows archive containing `SimPhant.exe`.

## Python Source Edition

### Requirements

- Python 3.11 or newer: Runs the SimPhant source code and supports the current NumPy and SciPy dependency versions.
- PySide6: Provides the desktop user interface and Qt application framework.
- PyVista and PyVistaQt: Provide 3D mesh visualization and the Qt-integrated rendering viewport.
- PyQtGraph: Provides high-speed interactive plotting for telemetry, spline editing, and the robotics workbench.
- NumPy: Provides array, vector, and matrix operations used throughout the simulation engine.
- SciPy: Provides scientific algorithms, rotations, spatial queries, numerical utilities, and integration support.
- Numba: Accelerates mathematical, kinematic, and analytical contact kernels using just-in-time compilation.
- Trimesh: Provides CAD mesh processing, geometry operations, and solid-mesh calculations.
- Manifold3D (`manifold3d`): Provides fast, exact 3D solid boolean operations and mesh-region contact geometry.
- Rtree (`rtree`): Provides spatial indexing used by Trimesh for ray and triangle queries.
- PyCollada (`pycollada`): Enables Trimesh to load COLLADA (`.dae`) visual meshes commonly used in ROS/URDF robot packages.
- ImageIO and ImageIO-FFmpeg (`imageio`, `imageio-ffmpeg`): Provide WebM and MP4 animation video export.
- PyInstaller (`pyinstaller`, optional): Packages SimPhant into a standalone Windows executable.

### Installation

1. Clone the repository:

   ```bash
   git clone https://github.com/valeriy-sh79/SimPhant.git
   cd SimPhant
   ```

2. Create and activate a virtual environment:

   ```powershell
   py -3.11 -m venv .venv
   .\.venv\Scripts\Activate.ps1
   ```

3. Install the required packages:

   ```bash
   python -m pip install --upgrade pip
   pip install -r requirements.txt
   ```

4. The repository includes an [Examples](./Examples/) folder with ready-to-run `.mbd` models that can be opened immediately as learning and reference examples.
5. Keep the `icons` folder, [main_window.ui](./main_window.ui), and [ui_main_window.py](./ui_main_window.py) next to the Python modules when running from source.

### Running From Source

Start the desktop application from the repository root:

```bash
python main.py
```

When launched from source, SimPhant saves application logs and telemetry CSV exports in the current project folder or in a user-defined working directory, if one is set.

If you change the Qt Designer form, regenerate [ui_main_window.py](./ui_main_window.py) from [main_window.ui](./main_window.ui) before launching the application again:

```bash
pyside6-uic main_window.ui -o ui_main_window.py
```

## Usage

For full usage guidance, see the [SimPhant documentation website](https://valeriy-sh79.github.io/simphant-docs/). The guides cover importing CAD and URDF models, creating primitives and boolean solids, defining reference frames and constraints, configuring solver settings, running simulations, reviewing telemetry, and exporting results. The bundled [Examples](./Examples/) directory provides reference models that users can open immediately after installation.

Suggested starting examples include:

- `Double_Pendulum.mbd`
- `Newtons_Cradle.mbd`
- `Wheel_Suspension_Kinematic.mbd`
- `Helical_Gear_Pair.mbd`
- `Universal_Cardan_Joint_Aligned.mbd`
- `Robotic_Arm_abb_irb1600_PGS3.mbd`

## Project Files

SimPhant project states are stored as `.mbd` files. The public [Examples](./Examples/) folder contains ready-to-run reference models for classical physical and engineering mechanisms, so users can inspect how they are built in SimPhant immediately after installation. Private development save files and historical internal versions are maintained locally by the maintainer and are intentionally excluded from this public repository.

## Development

The main application controller is located in `main.py`. Supporting modules contain the rigid-body model, mathematical kernels, solver, integrators, parametric primitive generators, URDF importer, robotics and inverse-kinematics workbench, spline engine, forces, joints, springs, contacts, gears, project management, and telemetry functionality.

The Qt Designer source is `main_window.ui`. Regenerate `ui_main_window.py` from `main_window.ui` with `pyside6-uic main_window.ui -o ui_main_window.py` whenever the interface changes.

Run the automated test suite (contact geometry, analytical primitive collisions, parametric rebuilds, and solver regressions) from the repository root:

```bash
python -m unittest discover -s tests -p "test_*.py" -v
```

These tests cover mesh-refinement invariance, separate regions, crossing edges, picometer-scale overlaps, annular and torus contacts, analytical primitive and infinite-plane collisions, parametric primitive rebuilds and `.mbd` round-trips, force/moment balance, damping, bounded trial recovery, and a tightly integrated ball-impact check of peak force, impulse, energy, and deferred telemetry. Complete saved models such as Newton's Cradle (3 s) and the tilted torus (0.5 s) are also solved and postprocessed. Tests read the example archives without modifying them.

## Documentation

User documentation is maintained in a separate Docusaurus repository:

- Public website: [SimPhant Docs](https://valeriy-sh79.github.io/simphant-docs/)
- Docs source repository: [simphant-docs](https://github.com/valeriy-sh79/simphant-docs)

The documentation site contains the user guide, feature notes, and multilingual documentation content for English, Russian, and Ukrainian users.

## Discussions

Feel free to join Discussions as a place to connect with other members of our community, ask questions and share ideas!

[SimPhant Discussions](https://github.com/valeriy-sh79/SimPhant/discussions)

## Contributing

Contributions are welcome through GitHub pull requests.

1. Fork the [SimPhant repository](https://github.com/valeriy-sh79/SimPhant).
2. Create a feature or fix branch from `develop`.
3. Test your changes locally before submitting.
4. Open a pull request back to `develop` and describe the motivation, scope, and validation results.

Documentation fixes can be submitted through the [simphant-docs repository](https://github.com/valeriy-sh79/simphant-docs) in the same way.

## Support

Please use the [SimPhant issue tracker](https://github.com/valeriy-sh79/SimPhant/issues) for bug reports, installation problems, and feature requests. When reporting a problem, include the SimPhant version, operating system, reproduction steps, and any traceback or screenshots that help explain the issue.

- Author: [Valeriy Shapovalov](https://www.linkedin.com/in/valeriy-shapovalov-9762a098/)

